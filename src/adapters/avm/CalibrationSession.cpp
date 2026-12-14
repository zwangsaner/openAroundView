#include "CalibrationSession.h"

#include <cerrno>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <locale>
#include <sstream>
#include <stdexcept>

#include "RigCalibration.h"

namespace avm {
namespace {
std::string serialize(const Rig& rig)
{
    cv::FileStorage out("", cv::FileStorage::WRITE | cv::FileStorage::MEMORY | cv::FileStorage::FORMAT_JSON);
    out << "cameras"
        << "{";
    const char* keys[] = {"FRONT", "RIGHT", "BACK", "LEFT"};
    for (int i = 0; i < 4; ++i) {
        const auto& l = rig[i];
        const auto& k = l.unified ? static_cast<const CameraCalibration&>(l.mei)
                                  : static_cast<const CameraCalibration&>(l.equidistant);
        out << keys[i] << "{"
            << "model" << (l.unified ? "MEI" : "EQUIDISTANT") << "imageSize"
            << "[:" << l.size.width << l.size.height << "]"
            << "intrinsics"
            << "[:" << k.fx << k.fy << k.cx << k.cy << "]"
            << "distortion"
            << "[:" << k.distortion1 << k.distortion2 << k.distortion3 << k.distortion4 << "]";
        if (l.unified)
            out << "xi" << k.xi;
        if (!l.groundBottom.empty())
            out << "groundBottom" << l.groundBottom;
        out << "cameraWorld"
            << "[:" << l.origin[0] << l.origin[1] << l.origin[2] << "]"
            << "worldFromOptical"
            << "[";
        const auto& r = l.opticalToWorld;
        for (int row = 0; row < 3; ++row)
            out << "[:" << r(row, 0) << r(row, 1) << r(row, 2) << "]";
        out << "]"
            << "}";
    }
    out << "}";
    const auto data = out.releaseAndGetString();
    readRig(data, true);
    return data;
}

// Never overwrite input files or candidates from other capture sessions.
std::string save(const std::string& path, unsigned& version, const std::string& data)
{
    const size_t suffix = path.size() >= 5 && path.substr(path.size() - 5) == ".json" ? path.size() - 5 : path.size();
    for (;;) {
        std::string file = path;
        if (++version > 1)
            file.insert(suffix, "." + std::to_string(version));
        FILE* stream = std::fopen(file.c_str(), "wbx");
        if (!stream) {
            if (errno == EEXIST && version < 100000)
                continue;
            throw std::runtime_error("Cannot create calibration output " + file);
        }
        const auto written = std::fwrite(data.data(), 1, data.size(), stream);
        if (std::fclose(stream) || written != data.size())
            throw std::runtime_error("Calibration output incomplete: " + file);
        return file;
    }
}

const char* statusName(CalibrationStatus status)
{
    switch (status) {
        case CalibrationStatus::Insufficient:
            return "insufficient";
        case CalibrationStatus::Monitoring:
            return "monitoring";
        case CalibrationStatus::MotionRequired:
            return "motion_required";
        case CalibrationStatus::Repeated:
            return "repeated";
        case CalibrationStatus::Collecting:
            return "collecting";
        case CalibrationStatus::Validating:
            return "validating";
        case CalibrationStatus::Rejected:
            return "rejected";
        case CalibrationStatus::Accepted:
            return "accepted";
        case CalibrationStatus::RolledBack:
            return "rolled_back";
        case CalibrationStatus::Verified:
            return "verified";
        default:
            return "skipped";
    }
}
} // namespace

void CalibrationOptions::validate(bool dynamicProjection) const
{
    if (mode != "off" && mode != "monitor" && mode != "candidate" && mode != "auto")
        throw std::invalid_argument("Unknown --online-calibration mode");
    if (!dynamicProjection && mode == "auto")
        throw std::invalid_argument("Fixed GPU surfaces require monitor or candidate mode");
    if (mode == "candidate" && output.empty())
        throw std::invalid_argument("Candidate mode requires --calibration-output");
    if (!output.empty() && (mode == "off" || mode == "monitor"))
        throw std::invalid_argument("--calibration-output needs candidate or auto mode");
    if ((!reference.empty() || !referenceOutput.empty()) && (mode == "off" || mode == "monitor"))
        throw std::invalid_argument("Visual references need candidate or auto mode");
    if (!referenceOutput.empty() && (!reference.empty() || referenceOutput == output))
        throw std::invalid_argument("Use a separate reference capture and destination");
}

CalibrationSession::CalibrationSession(
    const CoreConfig& analysis,
    const CalibrationOptions& options,
    bool dynamicProjection,
    const Rig* native
)
    : m_options(options),
      m_native(native ? *native : analysis.cameras),
      m_maxAge(analysis.maxSignalAgeSeconds)
{
    options.validate(dynamicProjection);
    if (options.mode != "off")
        m_engine.reset(new OnlineCalibration(analysis.cameras, analysis.vehicle, options.mode != "monitor"));
    if (!options.reference.empty()) {
        std::ifstream in(options.reference, std::ios::binary | std::ios::ate);
        const std::streamoff length = in.tellg();
        if (length <= 0 || length > 4 * 1024 * 1024)
            throw std::invalid_argument("Cannot read scene reference");
        std::string bytes(static_cast<size_t>(length), '\0');
        if (!in.seekg(0).read(&bytes[0], length))
            throw std::invalid_argument("Incomplete scene reference");
        m_engine->loadVisualReference(bytes);
    }
}

void CalibrationSession::reset()
{
    m_rolledBack = false;
    if (m_engine) {
        m_engine->reset();
        for (int i = 0; i < 4; ++i) {
            m_native[i].opticalToWorld = m_engine->rig()[i].opticalToWorld;
            m_native[i].heading = m_engine->rig()[i].heading;
        }
    }
    m_event.clear();
}

bool CalibrationSession::observe(const ImageSet& images, const VehicleSignals& signals, ProjectionState projection)
{
    m_event.clear();
    m_rolledBack = false;
    if (!m_engine)
        return false;
    const auto r = m_engine->observe(images, signals.at(images.exposureSeconds, m_maxAge), projection);
    if (r.status == CalibrationStatus::Skipped)
        return false;
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << std::fixed << std::setprecision(4) << "{\"mode\":\"" << m_options.mode << "\",\"status\":\""
        << statusName(r.status) << "\"";
    if (!r.reason.empty())
        out << ",\"reason\":\"" << r.reason << "\"";
    if (r.informationSize)
        out << ",\"informationRank\":" << r.informationRank << ",\"informationSize\":" << r.informationSize
            << ",\"informationRatio\":" << std::setprecision(8) << r.informationRatio << std::setprecision(4);
    if (r.replacedSeams)
        out << ",\"replacedSeams\":" << r.replacedSeams;
    if (r.planeGroups)
        out << ",\"planeGroups\":" << r.planeGroups << ",\"roadSlope\":[" << r.roadSlope[0] << ',' << r.roadSlope[1] << ']';
    if (r.selectiveYaw)
        out << ",\"model\":\"ground_yaw\"";
    if (r.markingYaw) {
        out << ",\"visibleCameras\":" << r.visibleCameras << ",\"pairedSeams\":" << r.pairedSeams
            << ",\"fitCoverage\":" << r.fitCoverage << ",\"checkCoverage\":" << r.checkCoverage;
        if (r.learnedReference)
            out << ",\"learnedReference\":true";
        if (r.sceneCamera >= 0)
            out << ",\"sceneCamera\":\"" << sideName(r.sceneCamera) << "\",\"sceneMatched\":" << std::boolalpha
                << (r.sceneIndex >= 0);
        if (r.sceneIndex >= 0)
            out << ",\"sceneIndex\":" << r.sceneIndex << ",\"sceneDeltaDeg\":" << r.sceneDeltaDeg
                << ",\"sceneCorrelation\":" << r.sceneCorrelation;
        out << ",\"model\":\""
            << (r.sceneYaw      ? "scene_yaw"
                : r.adjacentYaw ? "adjacent_yaw"
                                : "marking_yaw")
            << "\",\"lineMedianMm\":" << r.lineMedianMm << ",\"lineP95Mm\":" << r.lineP95Mm << ",\"bearingDeg\":[";
        const auto angles = [&](const std::array<double, 4>& values) {
            for (int i = 0; i < 4; ++i) {
                out << (i ? "," : "");
                if (r.visibleCameras & (1u << i))
                    out << values[i];
                else
                    out << "null";
            }
        };
        angles(r.bearingDeg);
        out << "],\"tiltDeg\":[";
        angles(r.tiltDeg);
        if (r.visibleCameras != 15) {
            out << "],\"parallelBearingDeg\":[";
            angles(r.parallelBearingDeg);
        }
        out << "]";
    }
    if (r.yawCamera >= 0)
        out << ",\"yawCamera\":\"" << sideName(r.yawCamera) << "\",\"yawDeltaDeg\":" << r.yawDeltaDeg;
    out << ",\"time\":" << images.exposureSeconds << ",\"fitFrames\":" << r.fitFrames
        << ",\"checkFrames\":" << r.checkFrames << ",\"groupSamples\":" << r.groupSamples << ",\"seams\":[";
    for (int i = 0; i < 4; ++i) {
        const auto& s = r.seams[i];
        out << (i ? "," : "") << "{\"pair\":\"" << sideName(i) << "-" << sideName((i + 1) % 4)
            << "\",\"frameMatches\":" << s.frameMatches << ",\"frameEdges\":" << s.frameEdges << std::boolalpha
            << ",\"frameObservable\":" << s.frameObservable << ",\"matches\":" << s.matches
            << ",\"edgeMatches\":" << s.edgeMatches << ",\"observable\":" << s.observable << ",\"drift\":" << s.drift;
        if (s.observable || (r.selectiveYaw && s.matches))
            out << ",\"medianMm\":" << s.medianMm << ",\"p95Mm\":" << s.p95Mm
                << ",\"nominalMedianMm\":" << s.nominalMedianMm << ",\"nominalP95Mm\":" << s.nominalP95Mm;
        out << "}";
    }
    out << "],\"correctionDeg\":[";
    for (int i = 0; i < 4; ++i)
        out << (i ? "," : "") << r.correctionDeg[i];
    out << "]}";
    m_event = out.str();
    std::cerr << "AVM calibration " << m_event << '\n';
    if (r.learnedReference && !m_options.referenceOutput.empty() && !m_referenceVersion) {
        const auto path = save(m_options.referenceOutput, m_referenceVersion, m_engine->visualReference());
        std::cerr << "AVM calibration visual reference saved " << path << '\n';
    }
    if (!r.changed())
        return false;
    m_rolledBack = r.status == CalibrationStatus::RolledBack;
    for (int i = 0; i < 4; ++i) {
        m_native[i].opticalToWorld = m_engine->rig()[i].opticalToWorld;
        m_native[i].heading = m_engine->rig()[i].heading;
    }
    if (!m_options.output.empty()) {
        const auto path = save(m_options.output, m_version, serialize(m_native));
        std::cerr << "AVM calibration " << statusName(r.status) << " saved " << path << '\n';
    }
    return m_options.mode == "auto";
}
} // namespace avm
