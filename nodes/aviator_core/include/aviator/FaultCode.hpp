#pragma once
#include <cstdint>

namespace aviator {
// Only assigned business codes belong here. Unmapped retains the legacy internal
// diagnostic until an agreed business code exists; the RS422 gateway emits 8212.
enum class FaultCode : std::uint16_t {
    none = 0,
    emergency_brake = 6302,
    unmapped = 28673,
};
}
