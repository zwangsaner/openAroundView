#include "adapters/avm/RigCalibration.h"
#include "adapters/avm/VehicleConfig.h"
#include "rendering/avm/Scene.h"
using namespace osv;
#include <QCryptographicHash>
#include <QFile>
#include <QImage>
#include <cstring>
#include <fstream>
#include <iostream>
#include <stdexcept>

#include "rendering/mesh/VehicleMesh.h"

namespace {
QByteArray read(const QString& path)
{
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly))
        throw std::runtime_error("Cannot read " + path.toStdString());
    return file.readAll();
}
} // namespace

int main(int argc, char** argv)
try {
    if (argc != 3 && argc != 6)
        throw std::runtime_error(
            "usage: pack_cockpit scene.bin paint.filamat [surface.bin.z calibration.json vehicle.json]"
        );
    const QString root = "demos/cockpit/captures/tokyo-street/";
    const auto surface = qUncompress(read(argc == 6 ? argv[3] : "demos/cockpit/surface_maps/tokyo-street.bin.z"));
    const auto calibration = read(argc == 6 ? QString(argv[4]) : root + "calibration.json");
    const bool metric = surface.startsWith("OSVBOWL3");
    if (surface.size() < 72 || (!metric && !surface.startsWith("OSVBOWL2"))
        || surface.mid(40, 32) != QCryptographicHash::hash(calibration, QCryptographicHash::Sha256))
        throw std::runtime_error("Demo surface and calibration do not match");
    uint32_t h[6];
    std::memcpy(h, surface.constData() + 8, sizeof h);
    const size_t vertexBytes = size_t(h[2]) * 20, indexBytes = size_t(h[3]) * 4;
    const size_t lookupSize = size_t(h[0]) * h[1] * 4 * 4;
    if (h[4] < 2 || h[5] < 3 || h[2] != (uint64_t(h[5]) + 1) * h[4] || h[0] > 16384 || h[1] > 16384 || !h[0] || !h[1]
        || 72 + vertexBytes + indexBytes + lookupSize * 2 > size_t(surface.size()))
        throw std::runtime_error("Invalid OSVBOWL2 geometry");
    const auto profile = argc == 6 ? avm::readVehicleConfig(argv[5]) : avm::VehicleConfig{};
    if (argc == 6) {
        profile.verifyOverride(profile.surface, argv[3]);
        profile.verifyOverride(profile.calibration, argv[4]);
    }
    const auto& geometry = profile.core.vehicle;
    const auto model = read(
        profile.rendering.model.empty() ? QString("resources/cockpit/models/" OSV_COCKPIT_MODEL "/model.glb")
                                        : QString::fromStdString(profile.rendering.model)
    );
    auto mesh = cockpit::decodeVehicleMesh(model, geometry, profile.rendering.nativeGeometry);
    // Solid-color models need no image, but the shared GLES sampler must be complete.
    if (mesh.baseColor.isNull()) {
        mesh.baseColor = QImage(1, 1, QImage::Format_RGBA8888);
        mesh.baseColor.fill(Qt::white);
    }
    static_assert(cockpit::VehicleMesh::FloatsPerVertex == 12, "Update the GLES vehicle layout");
    SceneHeader header{};
    const auto base = 72 + vertexBytes + indexBytes + lookupSize * 2;
    const auto* extra = surface.constData() + base;
    if (metric) {
        if (!profile.rendering.nativeGeometry || base + 84 > size_t(surface.size())
            || QByteArray(extra + 20, 32) != QCryptographicHash::hash(model, QCryptographicHash::Sha256)
            || QByteArray(extra + 52, 32) != surface.mid(40, 32))
            throw std::runtime_error("Near-ground asset mismatch");
        std::memcpy(&header.nearWidth, extra, 4);
        std::memcpy(&header.nearHeight, extra + 4, 4);
        std::memcpy(&header.slices, extra + 8, 4);
        std::memcpy(&header.margin, extra + 12, 4);
        std::memcpy(&header.steeringLimit, extra + 16, 4);
        if (!header.nearWidth || !header.nearHeight || header.nearWidth > 8192 || header.nearHeight > 8192
            || header.slices < 3 || header.slices > 91 || !(header.margin > 0) || !(header.steeringLimit > 0)
            || base + 84 + size_t(header.nearWidth) * header.nearHeight * (16 + 4 * header.slices)
                   != size_t(surface.size()))
            throw std::runtime_error("Invalid near-ground data");
    } else if (base != size_t(surface.size()))
        throw std::runtime_error("Unexpected surface data");
    const auto rig = avm::readRig(calibration.toStdString(), true);
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 3; ++j)
            header.origins[i][j] = rig[i].origin[j];
    header.external = argc == 6;
    header.mapWidth = h[0];
    header.mapHeight = h[1];
    header.bowlVertices = h[2] + 1;
    header.exteriorIndices = h[3];
    header.totalIndices = h[3] + 3 * h[5];
    header.carVertices = mesh.vertices.size() / 12;
    header.carIndices = mesh.indices.size();
    header.paintWidth = mesh.baseColor.width();
    header.paintHeight = mesh.baseColor.height();
    header.maskWidth = mesh.chassisDepth.cols;
    header.maskHeight = mesh.chassisDepth.rows;
    std::memcpy(header.transition, surface.constData() + 32, sizeof header.transition);
    std::memcpy(header.halfSize, surface.constData() + 72, sizeof header.halfSize);
    if (std::abs(header.halfSize[0] - geometry.halfLength()) > .001
        || std::abs(header.halfSize[1] - geometry.halfWidth()) > .001 || mesh.baseColor.isNull()
        || !mesh.chassisDepth.isContinuous())
        throw std::runtime_error("Unexpected vehicle dimensions or textures");
    for (int i = 0; i < 4; ++i) {
        const auto& center = mesh.wheelCenters[i];
        if (center.isNull()) {
            // Rigid models have no separate wheels. Use the calibrated axles
            // and outer body edge for the close-up instead of the car origin.
            header.hubs[i][0] = i < 2 ? geometry.frontAxleX() : geometry.rearAxleX();
            header.hubs[i][1] = (i % 2 ? -1.f : 1.f) * geometry.halfWidth();
            header.hubs[i][2] = geometry.wheelRadiusM;
        } else {
            for (int j = 0; j < 3; ++j)
                header.hubs[i][j] = center[j];
        }
    }
    const QSize size = QImage(root + "position-A/fisheye-front.jpg").size();
    header.imageWidth = size.width();
    header.imageHeight = size.height();

    std::ofstream out;
    out.exceptions(std::ios::badbit | std::ios::failbit);
    out.open(argv[1], std::ios::binary);
    auto write = [&](const void* ptr, size_t n) { out.write(static_cast<const char*>(ptr), n); };
    write(&header, sizeof header);
    // Keep the same UV seam and fill triangle fan as the desktop renderer.
    const char* vertices = surface.constData() + 72;
    write(vertices, vertexBytes);
    const float center[5] = {0, 0, 0, 0, 1};
    write(center, sizeof center);
    write(vertices + vertexBytes, indexBytes);
    for (uint32_t i = 0; i < h[5]; ++i) {
        const uint32_t triangle[] = {h[2], i + 1, i};
        write(triangle, sizeof triangle);
    }
    write(mesh.vertices.data(), mesh.vertices.size() * sizeof(float));
    write(mesh.indices.data(), mesh.indices.size() * sizeof(uint32_t));
    // Normalized RGBA16 is optional on GLES. Convert once for filterable RGBA16F.
    cv::Mat lookup(1, int(lookupSize), CV_16U, const_cast<char*>(vertices + vertexBytes + indexBytes));
    cv::Mat half;
    lookup.convertTo(half, CV_16F, 1.0 / 65535.0);
    write(half.data, lookupSize * 2);
    write(mesh.baseColor.constBits(), mesh.baseColor.sizeInBytes());
    write(mesh.chassisDepth.data, mesh.chassisDepth.total());
    for (const char* position : {"A", "B"}) {
        for (const char* camera : {"front", "right", "back", "left"}) {
            const QImage image(root + "position-" + position + "/fisheye-" + camera + ".jpg");
            if (image.isNull() || image.size() != size)
                throw std::runtime_error("Missing or mismatched fisheye capture");
            const auto rgb = image.convertToFormat(QImage::Format_RGB888);
            for (int y = 0; y < rgb.height(); ++y)
                write(rgb.constScanLine(y), rgb.width() * 3);
        }
    }
    auto block = [&](const QByteArray& bytes) {
        const uint32_t n = bytes.size();
        write(&n, sizeof n);
        write(bytes.constData(), n);
    };
    for (const char* shader : {"bowl.vert", "bowl.frag", "vehicle.vert", "vehicle.frag", "camera.vert"})
        block(read(QString("resources/cockpit/shaders/") + shader));
    for (const char* shader : {"panel.frag", "lines.vert", "lines.frag"})
        block(read(QString("src/rendering/avm/") + shader));
    block(calibration);
    block(read(argv[2]));
    avm::CameraViews cameras(rig);
    for (int i = 0; i < 8; ++i) {
        const auto uv = cameras.textureMap(i % 4, i >= 4, {Assets::panelWidth, Assets::panelHeight});
        uv.convertTo(half, CV_16F);
        write(half.data, half.total() * half.elemSize());
    }
    if (metric) {
        const size_t pixels = size_t(header.nearWidth) * header.nearHeight;
        cv::Mat uv(1, int(pixels * 8), CV_16U, const_cast<char*>(extra + 84));
        uv.convertTo(half, CV_16F, 1. / 65535.);
        write(half.data, pixels * 16);
        write(extra + 84 + pixels * 16, pixels * header.slices * 4);
    }
    for (auto file : {"resources/cockpit/dawn.png", "resources/cockpit/dusk.png"}) {
        const auto plate = QImage(file)
                               .scaled(Assets::studioWidth, Assets::studioHeight, Qt::IgnoreAspectRatio,
                                       Qt::SmoothTransformation)
                               .convertToFormat(QImage::Format_RGB888);
        if (plate.isNull() || plate.bytesPerLine() != Assets::studioWidth * 3)
            throw std::runtime_error(std::string("Invalid studio plate: ") + file);
        write(plate.constBits(), plate.bytesPerLine() * plate.height());
    }
    out.close();
    return 0;
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
}
