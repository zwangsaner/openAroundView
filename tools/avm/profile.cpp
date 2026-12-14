#include <iostream>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <stdexcept>

#include "adapters/avm/RigCalibration.h"
#include "adapters/avm/VehicleConfig.h"
#include "avm/SurroundProjector.h"

int main(int argc, char** argv)
{
    try {
        const std::string mode = argc > 1 ? argv[1] : "";
        if (argc == 3 && mode == "--manifest") {
            std::cout << avm::vehicleManifest(argv[2]);
            return 0;
        }
        const bool check = mode == "--check" && argc == 3;
        if (!check && (mode != "--stitch" || argc < 4))
            throw std::invalid_argument("Usage: osv-avm-profile --check|--manifest VEHICLE.json\n"
                                        "       osv-avm-profile --stitch VEHICLE.json OUTPUT.png IMAGE...");
        const auto profile = avm::readVehicleConfig(argv[2]);
        const auto& config = profile.core;
        const auto& v = config.vehicle;
        // Check declared files even when the profile does not pin a manifest.
        if (check && profile.manifest.empty())
            avm::vehicleManifest(argv[2]);
        avm::CameraRing ring;
        if (!profile.calibration.empty())
            ring = avm::readCameraRing(profile.calibration);
        if (check) {
            if (ring.cameras.size() == 4) {
                avm::Panorama maps(ring.asRig(), v, config.balanceIntervalFrames, {}, config.projectionCacheDirectory);
                maps.prepareNear();
                if (!cv::countNonZero(maps.coverage()))
                    throw std::runtime_error("No ground coverage");
            } else if (!ring.cameras.empty()) {
                avm::SurroundProjector maps(ring.cameras, v);
                if (!maps.hasCoverage())
                    throw std::runtime_error("No ground coverage");
            }
        } else {
            if (ring.cameras.empty() || size_t(argc - 4) != ring.cameras.size())
                throw std::invalid_argument("Expected files.calibration and one image per camera in cameraOrder");
            std::vector<cv::Mat> images;
            std::vector<cv::Size> sizes;
            for (int i = 4; i < argc; ++i) {
                images.push_back(cv::imread(argv[i], cv::IMREAD_COLOR | cv::IMREAD_IGNORE_ORIENTATION));
                if (images.back().empty())
                    throw std::runtime_error(std::string("Cannot read camera image: ") + argv[i]);
                sizes.push_back(images.back().size());
            }
            cv::Mat bird, coverage, output;
            avm::SurroundProjector(ring.cameras, v, sizes).render(images, bird, coverage);
            cv::cvtColor(bird, output, cv::COLOR_BGR2BGRA);
            cv::insertChannel(coverage, output, 3);
            const std::string path = argv[3];
            if (path.size() < 4 || path.substr(path.size() - 4) != ".png" || !cv::imwrite(path, output))
                throw std::runtime_error("Expected writable .png output");
            std::cout << "covered_pixels=" << cv::countNonZero(coverage) << " ";
        }
        std::cout << "grid=" << v.grid.width << "x" << v.grid.height << " ppm=" << v.grid.pixelsPerMetre
                  << " sonar=" << config.parking.sonar.size() << " cameras=" << ring.cameras.size();
        for (const auto& name : ring.names)
            std::cout << " " << name;
        std::cout << '\n';
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
