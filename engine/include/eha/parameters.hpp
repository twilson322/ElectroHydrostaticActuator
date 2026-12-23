// Everything about the actuator that a study can change. Pressures are absolute, in Pa. Rod
// quantities are in meters and newtons at the cylinder, with the rod in the middle of its stroke at
// zero.
#pragma once
#include <cmath>

namespace eha {

constexpr double kPi = 3.14159265358979323846;
constexpr double degrees(double radians) {
  return radians * 180 / kPi;
}
constexpr double radians(double degrees) {
  return degrees * kPi / 180;
}
constexpr double rpm(double speed) {
  return speed * 30 / kPi;
}
constexpr double kAtmosphere = 1.0e5;

struct Parameters {
  // Oil
  double oil_bulk = 1.5e9;
  double entrained_air = 0.005;  // volume share at atmospheric pressure
  double oil_density = 850;
  double oil_temperature = 40;  // °C

  // Cylinder, with equal areas on both sides
  double area = 2e-3;
  double half_stroke = 0.05;
  double dead_volume = 3e-5;  // of each chamber with the rod at that end
  double piston_mass = 3;
  double seal_friction = 200;
  double rod_damping = 1000;
  double piston_leak = 2e-13;  // m³/(s·Pa) at 40 °C, like the other leaks

  // Pump and motor
  double displacement = 1.5e-6;  // m³ per turn
  double pump_leak = 1e-13;
  double case_leak = 2e-14;
  double pump_drag = 0.1;             // N·m
  double pump_viscous_drag = 1.5e-4;  // N·m·s at 40 °C
  double pump_pressure_drag = 0.03;   // share of the pressure torque
  double rotor_inertia = 2e-4;
  double torque_constant = 0.25;
  double resistance = 0.2;
  double inductance = 5e-4;
  double max_voltage = 311;
  double max_current = 60;
  double max_speed = 1047;  // rad/s

  // Valves and reservoir
  double boost = 1.5e6;
  double gas_volume = 4e-5;
  double reservoir_volume = 8e-5;
  double check_gain = 1.25e-9;
  double relief_pressure = 21e6;
  double relief_gain = 2.5e-10;
  double bypass_area = 2.9e-6;  // effective, including the discharge coefficient
  double bypass_delay = 0.005;
  double bypass_travel = 0.01;  // s

  // Control surface
  double surface_inertia = 2;
  double surface_damping = 4;
  double horn = 0.1;
  double rod_length = 0.4;  // from its anchor to the horn at zero angle
  double mount_stiffness = 5e7;
  double mount_damping = 4e3;
  double hinge_coefficient = -0.5;  // 1/rad
  double dynamic_pressure = 10000;
  double surface_area = 0.5;
  double chord = 0.3;

  // Sensors, one standard deviation or a fixed offset
  double position_noise = 1e-5;
  double pressure_noise = 2e4;
  double speed_noise = 0.5;
  double current_noise = 0.05;

  // Control
  double position_gain = 75;  // 1/s
  double speed_bandwidth = 2 * kPi * 120;
  double current_bandwidth = 2 * kPi * 1000;
  double pressure_feedback = 1.5e-5;  // (rad/s)/Pa
  double pressure_corner = 2 * kPi * 20;
  double equalizing_gain = 4e-10;  // m/(s·Pa)
  double equalizing_limit = 4e-4;
  bool equalize = true;

  // Monitor
  bool monitor = true;
  double current_limit_error = 12;   // A
  double speed_limit_error = 300;    // rad/s
  double flow_limit_error = 1.0e-3;  // m
  double sensor_limit_error = 5e-4;  // m
  double persistence = 0.008;        // s
  double lowest_reservoir = 0.5;     // share of the boost pressure

  double pumpRate() const { return displacement / (2 * kPi); }  // m³ per radian
  double stall() const { return area * relief_pressure; }
  double topRodSpeed() const { return max_speed * pumpRate() / area; }
  double aerodynamicStiffness() const {
    return -hinge_coefficient * dynamic_pressure * surface_area * chord;
  }
};

}  // namespace eha
