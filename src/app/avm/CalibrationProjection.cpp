#include "CalibrationProjection.h"

#include <chrono>
#include <iostream>

namespace avm {
namespace {
std::unique_ptr<Panorama> buildProjection(const Rig &rig, const VehicleGeometry &vehicle, unsigned interval,
                                          View view, TerrainDetail detail, std::array<cv::Size, 4> sizes) {
    std::unique_ptr<Panorama> maps(new Panorama(rig, vehicle, interval));
    if (detail == TerrainDetail::NearVehicle)
        maps->prepareNear(sizes);
    if (view.mode == Mode::Orbit || view.mode == Mode::SplitOrbit)
        maps->prepareSurface();
    else if (view.mode == Mode::Single || view.mode == Mode::Split || view.mode == Mode::Wide)
        maps->prepareSingle(view.side, view.mode == Mode::Wide, {}, {PanelWidth, PanelHeight});
    return maps;
}
} // namespace

void CalibrationProjection::prepare(const CalibrationCandidate *candidate, View view) {
    if (!candidate || candidate->revision == m_revision || m_job == Job::Building)
        return;
    m_revision = candidate->revision;
    m_ready.reset();
    m_job = Job::Building;
    try {
        // Copy all arguments into the task. Device plans are created in poll().
        m_build = std::async(std::launch::async, buildProjection, candidate->rig, m_vehicle, m_interval,
                             m_backend ? View(Mode::Bird) : view, m_detail, m_sizes);
    } catch (const std::exception &e) {
        m_job = Job::Failed;
        std::cerr << "AVM projection preparation failed: " << e.what() << '\n';
    }
}

void CalibrationProjection::waitForReplay(std::chrono::steady_clock::time_point deadline) const {
    // Only poll() may consume the result, check the revision and bind device plans.
    if (m_job == Job::Building)
        m_build.wait_until(deadline);
}

ProjectionState CalibrationProjection::poll(const CalibrationCandidate *candidate) {
    const bool current = candidate && m_revision == candidate->revision;
    if (m_job == Job::Building && m_build.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        try {
            auto maps = m_build.get();
            m_job = Job::Idle;
            if (current) {
                if (m_backend)
                    maps->attachBackend(m_backend);
                m_ready = std::move(maps);
                m_job = Job::Ready;
            }
        } catch (const std::exception &e) {
            m_job = Job::Failed;
            std::cerr << "AVM projection preparation failed: " << e.what() << '\n';
        }
    }
    if (!candidate)
        return ProjectionState::Ready;
    if (!current)
        return ProjectionState::Pending;
    if (m_job == Job::Failed)
        return ProjectionState::Failed;
    return m_job == Job::Ready ? ProjectionState::Ready : ProjectionState::Pending;
}

void CalibrationProjection::observe(CalibrationSession &session, Processor &processor, const ImageSet &images,
                                    const VehicleSignals &signals) {
    if (m_detail == TerrainDetail::NearVehicle) {
        const bool nv12 = images.isNv12();
        for (int i = 0; i < 4; ++i)
            m_sizes[i] = nv12 ? images.nv12[i].y.size() : images.bgr[i].size();
    }
    const auto state = poll(session.pending());
    if (session.observe(images, signals, state)) {
        if (session.rolledBack()) {
            reset(processor);
        } else {
            processor.exchangeProjection(m_ready);
            if (!m_survey)
                m_survey = std::move(m_ready);
        }
    }
    if (!session.pending() && m_job != Job::Building) {
        m_ready.reset();
        m_job = Job::Idle;
    }
}

void CalibrationProjection::reset(Processor &processor) {
    // Do not destroy a running async future on the frame thread. poll() will
    // retire it without publishing its result, even after a replay rewind.
    if (m_survey) {
        processor.exchangeProjection(m_survey);
        m_survey.reset();
    }
    m_ready.reset();
    m_revision = 0;
    if (m_job != Job::Building)
        m_job = Job::Idle;
}
} // namespace avm
