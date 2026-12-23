// One lane's computer: position, speed and current loops, equalizing with the other lane, and the
// monitor that takes the lane out when something in it stops adding up. It only sees sensor
// readings.
#pragma once
#include <array>

#include "eha/parameters.hpp"

namespace eha {

enum class Finding { none, drive, speed, flow, reservoir, by_hand };

struct LaneReadings {
  std::array<double, 2> position;
  double speed, current, pressure_a, pressure_b, reservoir;
};
// What the lanes tell each other, one period late.
struct Broadcast {
  double position = 0, difference = 0;
  bool healthy = false;
};

class LaneController {
 public:
  explicit LaneController(const Parameters& parameters) : parameters_(parameters) {}

  void slowPeriod(const LaneReadings& now, double target, double target_rate,
                  const Broadcast& other, double seconds);
  void speedPeriod(const LaneReadings& now, double seconds);
  double currentPeriod(const LaneReadings& now, double seconds);

  void trip(Finding finding) {
    if (healthy()) {
      finding_ = finding;
    }
  }
  void setEqualizing(bool on) { parameters_.equalize = on; }
  bool healthy() const { return finding_ == Finding::none; }
  Finding finding() const { return finding_; }
  // Sensors in use: both, or the one that is left after a disagreement.
  int lostSensor() const { return lost_sensor_; }
  double trim() const { return trim_; }
  double wantedCurrent() const { return wanted_current_; }
  Broadcast broadcast() const { return {position_, slow_difference_, healthy()}; }

 private:
  void chooseSensor(const LaneReadings& now, const Broadcast& other, double seconds);
  void watch(const LaneReadings& now, double seconds);

  Parameters parameters_;
  Finding finding_ = Finding::none;
  int lost_sensor_ = -1;
  double position_ = 0, target_rate_ = 0, trim_ = 0, slow_difference_ = 0;
  double wanted_speed_ = 0, speed_sum_ = 0, wanted_current_ = 0, current_sum_ = 0,
         slow_pressure_ = 0;
  bool started_ = false;
  double sensors_apart_ = 0;
  std::array<double, 2> flow_error_{}, last_position_{};
  double current_error_ = 0, expected_speed_ = 0;
  std::array<double, 4> wrong_for_{};
};

}  // namespace eha
