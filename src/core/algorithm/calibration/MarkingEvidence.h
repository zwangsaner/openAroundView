#pragma once

#include "MarkingCalibration.h"
#include "avm/OnlineCalibration.h"

namespace avm {
namespace calibrated_markings {
using calibration::MarkingObservation;
using Bearings = std::array<double, 4>;
constexpr double maxSpreadDeg = .20;
constexpr double maxTiltDeg = .40, maxMedianTiltDeg = .25;

double spread(const Bearings& values, const MarkingObservation& o);
bool yawObservable(const std::vector<MarkingObservation>& observations, size_t begin, CalibrationReport& report);
bool supportsYaw(const MarkingObservation& o, int camera, double delta);
bool explainedByPitch(const MarkingObservation& observation, int camera, double delta);
bool pairedNeighbours(const MarkingObservation& o, int camera);
double neighbourDelta(const MarkingObservation& o, int camera);
bool ambiguousPair(const Rig& rig, int camera, double delta);
bool supportsNeighbours(const MarkingObservation& o, int camera, double delta);
bool sceneSupport(const std::vector<MarkingObservation>& window, int camera, double delta);
} // namespace calibrated_markings
} // namespace avm
