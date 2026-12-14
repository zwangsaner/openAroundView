#include "Archive.h"

namespace avm {
namespace wire {
using detail::Archive;
using detail::require;

namespace detail {
template <typename T>
void sample(Archive& a, SignalSample<T>& s)
{
    a(s.valid);
    if (s.valid)
        a(s.seconds, s.value);
}

void transferSignals(Archive& a, VehicleSignals& s)
{
    a(s.gear.valid);
    if (s.gear.valid) {
        char gear = char(s.gear.value);
        a(s.gear.seconds, gear);
        require(std::string("?PRND").find(gear) != std::string::npos, "Invalid AVM gear");
        s.gear.value = Gear(gear);
    }
    sample(a, s.speedKmh);
    sample(a, s.frontWheelDeg);
    a(s.indicator.valid);
    if (s.indicator.valid) {
        a(s.indicator.seconds);
        a.choice(s.indicator.value, Indicator::Hazard);
    }
    sample(a, s.avmButton);
    a.count(s.sonarM, 128);
    for (auto& range : s.sonarM)
        sample(a, range);
    for (auto& range : s.blindM)
        sample(a, range);
}
} // namespace detail

using detail::transferSignals;

static void sensorFields(Archive& a, SensorGroup& group)
{
    a(group.frameId, group.exposureSeconds, group.sourceUs, group.h264);
    require(
        group.frameId > 0 && group.frameId < INT64_MAX && group.exposureSeconds >= 0 && group.sourceUs > 0
            && group.sourceUs < INT64_MAX / 4,
        "Invalid sensor frame timestamp"
    );
    transferSignals(a, group.telemetry);
    // Old sensor streams without a generation counter start at epoch zero.
    if (a.reading() ? a.hasMore() : group.epoch != 0)
        a(group.epoch);
}

Bytes encodeSensor(SensorGroup group)
{
    Archive a;
    sensorFields(a, group);
    return std::move(a.output);
}

SensorGroup decodeSensor(const Bytes& bytes)
{
    Archive a(bytes);
    SensorGroup group;
    sensorFields(a, group);
    a.finish();
    return group;
}
} // namespace wire
} // namespace avm
