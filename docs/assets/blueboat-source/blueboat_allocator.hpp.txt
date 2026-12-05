#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <optional>

namespace ros2_control_blue_reach_5 {
struct SurfaceAllocation {
    std::array<double, 2> requested{}, limited{}, delivered{}, thrust_fraction{};
    std::array<double, 6> wrench{};
};

// Signed newtons, ordered port then starboard. The surface profile has two +x thrusters.
inline std::optional<SurfaceAllocation> allocate_surface_thrust(
    double fx, double mz, const std::array<double, 2>& y,
    const std::array<double, 2>& power, double exponent)
{
    constexpr double limit = 10.0;
    const double separation = y[1] - y[0];
    if (!std::isfinite(fx) || !std::isfinite(mz) || !std::isfinite(separation)
        || std::abs(separation) < 1e-9 || !std::isfinite(exponent) || exponent <= 0
        || (power[0] < 1 && power[1] < 1)) return std::nullopt;
    SurfaceAllocation result;
    result.requested[0] = (mz + y[1] * fx) / separation;
    result.requested[1] = fx - result.requested[0];
    for (size_t i = 0; i < 2; ++i) {
        if (!std::isfinite(result.requested[i]) || !std::isfinite(power[i])
            || power[i] < 0 || power[i] > 1) return std::nullopt;
        result.limited[i] = std::clamp(result.requested[i], -limit, limit);
        result.thrust_fraction[i] = std::pow(power[i], exponent);
        result.delivered[i] = result.limited[i] * result.thrust_fraction[i];
    }
    result.wrench[0] = result.delivered[0] + result.delivered[1];
    result.wrench[5] = -y[0] * result.delivered[0] - y[1] * result.delivered[1];
    if (!std::isfinite(result.wrench[5])) return std::nullopt;
    return result;
}
}  // namespace ros2_control_blue_reach_5
