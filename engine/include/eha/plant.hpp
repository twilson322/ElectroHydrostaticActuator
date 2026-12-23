// The physics: two electro-hydrostatic lanes on one hinged surface. Each lane is a motor, a pump, a
// cylinder with two chambers, a reservoir and its valves.
#pragma once
#include <array>

#include "eha/linkage.hpp"

namespace eha {

constexpr int kLanes = 2;

struct LaneState {
  double current, speed, pressure_a, pressure_b, position, velocity, reservoir;
  double difference() const { return pressure_a - pressure_b; }
};
struct PlantState {
  std::array<LaneState, kLanes> lane;
  double angle, rate;
};

// What a fault or a valve changes about a lane.
struct LaneCondition {
  double voltage = 0;
  double bypass = 0;        // 0 closed, 1 open
  double extra_leak = 0;    // across the piston, m³/(s·Pa)
  double outside_leak = 0;  // from chamber A to the outside, m³/(s·Pa)
  bool open_circuit = false;
  bool seized = false;
  bool installed = true;
};

class Plant {
 public:
  explicit Plant(const Parameters& parameters);

  void advance(double seconds);
  double rodForce(int lane) const;
  double hingeMoment() const {
    return -parameters_.aerodynamicStiffness() * state.angle + external_moment;
  }
  double chamberVolume(int lane, bool chamber_a) const;
  // Oil in a lane, as its volume at atmospheric pressure.
  double oilContent(int lane) const;
  void setOilTemperature(double celsius);
  void setAngle(double angle);

  PlantState state;
  std::array<LaneCondition, kLanes> condition;
  double external_moment = 0;
  double held_speed = 0;  // rotor speed when the rotors are held, for testing the oil alone
  bool hold_rotors = false;
  std::array<double, kLanes> electrical_energy{}, copper_loss{}, rod_work{};

 private:
  struct Pressures {
    double a, b, reservoir;
  };

  // Each fills in its own part of how a lane changes.
  void motorSlope(const LaneState& lane, const LaneCondition& now, LaneState& change) const;
  void oilSlope(const LaneState& lane, const LaneCondition& now, LaneState& change) const;
  void pistonSlope(const LaneState& lane, double rod_force, LaneState& change) const;
  PlantState slope(const PlantState& now) const;
  Pressures pressures(const LaneState& lane) const;  // kept above vacuum
  double linkForce(const LaneState& lane, const Linkage& link, double rate) const;

  Parameters parameters_;
  double leak_scale_ = 1, drag_scale_ = 1;
};

}  // namespace eha
