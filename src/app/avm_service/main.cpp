#include <algorithm>
#include <iostream>
#include <stdexcept>

#include "Session.h"
#include "app/AvmBackend.h"

using namespace avm;

int main(int argc, char** argv)
{
    try {
        std::string address = "127.0.0.1:7447";
        bool once = false, softwareCodec = false;
        unsigned width = 0;
        CaptureOptions capture;
        bool boardOptions = false;
        for (int i = 1; i < argc; ++i) {
            const std::string arg = argv[i];
            if (arg == "--help") {
                std::cout
                    << "avm_service [--listen IPv4:port] [--once] [--processing-width PIXELS] [--software-codec]\n"
                       "  Board NV12 source: --input DEVICE (four times) --calibration FILE | --replay DIR\n"
                       "  HIL: --sensor-listen IPv4:port --calibration FILE [--fps N] [--relay-avc]\n"
                       "  [--prior-terrain] (sample previous terrain at current pose)\n"
                       "  [--online-calibration monitor|candidate] [--calibration-output new.json]\n"
                       "  [--capture-memory auto|userptr|mmap] [--input-format nv12] [--fps N] [--bitrate-kbps N] [--vehicle-config FILE]\n"
                       "  [--can IFACE --can-map FILE | --telemetry CSV] [--frames N] [--repeat N] [--unpaced] [--replay-cache-mib N]\n";
                return 0;
            }
            if (arg == "--listen" && i + 1 < argc)
                address = argv[++i];
            else if (arg == "--software-codec")
                softwareCodec = true;
            else if (arg == "--processing-width" && i + 1 < argc) {
                std::string number = argv[++i];
                size_t parsed;
                const auto value = std::stoul(number, &parsed);
                if (parsed != number.size() || value == 1 || value > 8192)
                    throw std::invalid_argument("Invalid processing width");
                width = value;
            } else if (arg == "--once")
                once = true;
            else {
                boardOptions = true;
                if (arg == "--relay-avc" || arg == "--prior-terrain") {
                    if (arg == "--relay-avc")
                        capture.relayAvc = true;
                    else
                        capture.priorTerrain = true;
                    continue;
                }
                if (arg == "--unpaced") {
                    capture.unpaced = true;
                    continue;
                }
                if (i + 1 >= argc)
                    throw std::invalid_argument("Missing value for " + arg);
                const std::string value = argv[++i];
                if (value.empty())
                    throw std::invalid_argument("Empty value for " + arg);
                if (arg == "--input")
                    capture.inputs.push_back(value);
                else if (arg == "--sensor-listen")
                    capture.sensors = value;
                else if (arg == "--capture-memory")
                    capture.memory = value;
                else if (arg == "--replay")
                    capture.replay = value;
                else if (arg == "--calibration")
                    capture.calibration = value;
                else if (arg == "--online-calibration")
                    capture.online.mode = value;
                else if (arg == "--calibration-output")
                    capture.online.output = value;
                else if (arg == "--vehicle-config")
                    capture.profile = value;
                else if (arg == "--telemetry")
                    capture.telemetry = value;
                else if (arg == "--can")
                    capture.can = value;
                else if (arg == "--can-map")
                    capture.canMap = value;
                else if (arg == "--input-format") {
                    if (value != "nv12")
                        throw std::invalid_argument("Board capture requires NV12");
                } else if (arg == "--fps" || arg == "--bitrate-kbps" || arg == "--repeat" || arg == "--frames"
                           || arg == "--replay-cache-mib") {
                    const auto n = std::stoul(value);
                    if (value.find_first_not_of("0123456789") != std::string::npos || !n || n > 100000000)
                        throw std::invalid_argument("Invalid value for " + arg);
                    if (arg == "--fps")
                        capture.fps = n;
                    else if (arg == "--bitrate-kbps")
                        capture.kbps = n;
                    else if (arg == "--replay-cache-mib")
                        capture.replayCacheMiB = n;
                    else if (arg == "--frames")
                        capture.frames = n;
                    else
                        capture.repeats = n;
                } else
                    throw std::invalid_argument("Invalid argument " + arg);
            }
        }
        if (boardOptions)
            capture.validate();
        cv::setNumThreads(std::min(4, std::max(1, cv::getNumberOfCPUs())));
        auto listener = wire::Channel::listenOn(address);
        std::unique_ptr<wire::Channel> sensors;
        if (!capture.sensors.empty()) {
            sensors = wire::Channel::listenOn(capture.sensors);
            std::cout << "Sensor input on " << capture.sensors.substr(0, capture.sensors.rfind(':') + 1)
                      << sensors->port() << std::endl;
        }
        std::cout << "Listening on " << address.substr(0, address.rfind(':') + 1) << listener->port() << std::endl;
        do {
            auto connection = listener->acceptClient();
            try {
                if (capture.enabled())
                    streamBoard(*connection, width, softwareCodec, capture, sensors.get());
                else
                    serve(*connection, width, softwareCodec);
            } catch (const std::exception& e) {
                const std::string error = std::string(e.what()).substr(0, 1024);
                try {
                    connection->send(wire::Kind::Error, wire::Bytes(error.begin(), error.end()));
                } catch (const std::exception&) {
                    // The peer may have closed before the error reply.
                }
                std::cerr << "AVM session ended: " << error << std::endl;
                if (once)
                    return 1;
            }
        } while (!once);
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        return 1;
    }
}
