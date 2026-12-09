#pragma once

#include <cstdint>
#include <limits>

namespace hakoniwa::robot_runtime::runtime {

// State outputs are published on the simulation clock's grid: at k * period
// (k = 1, 2, ...), counted from time 0, not from the first step. Every publisher
// with the same period then stamps the same times, whatever its step size, so a
// consumer (e.g. a camera) can take the states of several publishers at one time.
// If the step does not divide the period, the output goes out at the first step
// at or after the grid time (its stamp is that step's time).
inline std::uint64_t first_grid_publish_time(std::uint64_t period_usec) noexcept
{
    return period_usec;
}

inline std::uint64_t next_grid_publish_time(
    std::uint64_t published_usec, std::uint64_t period_usec) noexcept
{
    const std::uint64_t grid = published_usec / period_usec;
    if (grid >= std::numeric_limits<std::uint64_t>::max() / period_usec - 1) {
        return std::numeric_limits<std::uint64_t>::max();
    }
    return (grid + 1) * period_usec;
}

} // namespace hakoniwa::robot_runtime::runtime
