#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include "ros2_control_blue_reach_5/blueboat_allocator.hpp"

PYBIND11_MODULE(_blueboat_surface, m) {
    m.def("allocate", [](double fx, double mz, const std::array<double, 2>& offsets,
                         const std::array<double, 2>& power, double exponent) {
        const auto result = ros2_control_blue_reach_5::allocate_surface_thrust(fx, mz, offsets, power, exponent);
        if (!result) throw pybind11::value_error("Invalid BlueBoat allocation or single-motor fault");
        return pybind11::make_tuple(result->requested, result->limited, result->delivered,
                                    result->thrust_fraction, result->wrench);
    });
}
