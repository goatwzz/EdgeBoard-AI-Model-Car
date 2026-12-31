#pragma once
#include <array>
#include <cstdint>
#include <cstring>
#include <limits>

namespace robotaxi {
// The controller expects a 12-byte frame. The competition sender also
// transmits one padding byte outside the checksum; keep it deterministic.
using ControlFrame = std::array<std::uint8_t, 13>;

inline ControlFrame controlFrame(float speed, float steering) {
    static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559,
                  "Robotaxi serial protocol requires binary32");
    ControlFrame out{0x42, 0x01, 12};
    auto putFloat = [&](int offset, float value) {
        std::uint32_t bits;
        std::memcpy(&bits, &value, sizeof(bits));
        for (int i = 0; i < 4; ++i)
            out[offset + i] = static_cast<std::uint8_t>(bits >> (8 * i));
    };
    putFloat(3, speed);
    putFloat(7, steering);
    for (int i = 0; i < 11; ++i)
        out[11] += out[i];
    return out;
}
}  // namespace robotaxi
