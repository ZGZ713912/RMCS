#pragma once

#include <cstdint>

namespace rmcs_core::hardware {

class WheelLegLatencyGate {
public:
    bool update(
        bool configured, bool trace_ok, bool requested, std::uint64_t now, std::uint64_t heartbeat,
        std::uint64_t deadline, int axis, int side, bool wheels) {
        const bool scope = axis >= 0 && axis < 6
                        && (axis >= 4 ? wheels && side == -1 : !wheels && side == axis / 2);
        const bool valid = configured && trace_ok && requested && scope && heartbeat > 0
                        && now >= heartbeat && now - heartbeat <= 10'000'000 && deadline > now
                        && deadline - now <= 120'000'000'000;
        if (deadline_ && (!valid || deadline != deadline_))
            stopped_ = true;
        if (!valid || stopped_)
            return false;
        deadline_ = deadline;
        return true;
    }

private:
    std::uint64_t deadline_ = 0;
    bool stopped_ = false;
};

} // namespace rmcs_core::hardware
