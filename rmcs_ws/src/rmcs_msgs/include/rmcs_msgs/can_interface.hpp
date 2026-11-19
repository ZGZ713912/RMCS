#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>

namespace rmcs_msgs {

struct CanFrame {
    uint32_t id = 0;
    std::array<std::byte, 8> data{};
    uint8_t size = 0;
    bool extended = false;
    bool remote = false;
};

// Functions are valid only while the publishing hardware component exists.
// read() copies an owned frame; write() reports local admission, not bus delivery.
struct CanInterface {
    std::function<bool(CanFrame&)> read;
    std::function<bool(const CanFrame&)> write;
};

} // namespace rmcs_msgs
