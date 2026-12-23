#include "eha/lane_controller.hpp"

#include <algorithm>

namespace eha {
namespace {
double follow(double value, double target, double seconds, double time_constant) {
  return value + (target - value) * (1 - std::exp(-seconds / time_constant));
}
constexpr double kFlowMemory = 0.25, kResidualFilter = 0.004, kSpeedCorrection = 100;
}  // namespace

void LaneController::chooseSensor(const LaneReadings& now, const Broadcast& other, double seconds) {
  if (lost_sensor_ < 0) {
    const bool apart =
        std::fabs(now.position[0] - now.position[1]) > parameters_.sensor_limit_error;
    sensors_apart_ = apart ? sensors_apart_ + seconds : 0;
    if (sensors_apart_ > parameters_.persistence) {
      // The pumped oil shows which sensor changed quickly. A slow drift shows against the other
      // lane, which equalizing has brought back to the same place by then.
      const auto wrongness = [&](int i) {
        return std::fabs(flow_error_[i]) +
               (other.healthy ? std::fabs(now.position[i] - other.position) : 0);
      };
      lost_sensor_ = wrongness(0) > wrongness(1) ? 0 : 1;
    }
  }
  position_ =
      lost_sensor_ < 0 ? 0.5 * (now.position[0] + now.position[1]) : now.position[1 - lost_sensor_];
}

void LaneController::watch(const LaneReadings& now, double seconds) {
  const double pumped =
      (parameters_.pumpRate() * now.speed -
       (parameters_.pump_leak + parameters_.piston_leak) * (now.pressure_a - now.pressure_b)) /
      parameters_.area;
  for (int i = 0; i < 2; ++i) {
    flow_error_[i] += pumped * seconds - (now.position[i] - last_position_[i]);
    flow_error_[i] *= std::exp(-seconds / kFlowMemory);
    last_position_[i] = now.position[i];
  }
  current_error_ = follow(current_error_, wanted_current_ - now.current, seconds, kResidualFilter);
  // The speed the motor should have by its current and the pressure it works against, corrected
  // slowly.
  const double torque = parameters_.torque_constant * now.current -
                        parameters_.pumpRate() * (now.pressure_a - now.pressure_b) -
                        parameters_.pump_viscous_drag * now.speed;
  expected_speed_ += seconds * (torque / parameters_.rotor_inertia +
                                kSpeedCorrection * (now.speed - expected_speed_));
  const double flow =
      lost_sensor_ < 0 ? 0.5 * (flow_error_[0] + flow_error_[1]) : flow_error_[1 - lost_sensor_];
  const bool sensors_agree = lost_sensor_ >= 0 || sensors_apart_ == 0;

  const std::array<bool, 4> wrong{
      std::fabs(current_error_) > parameters_.current_limit_error,
      std::fabs(expected_speed_ - now.speed) > parameters_.speed_limit_error,
      sensors_agree && std::fabs(flow) > parameters_.flow_limit_error,
      now.reservoir < parameters_.lowest_reservoir * parameters_.boost};
  constexpr std::array<Finding, 4> findings{Finding::drive, Finding::speed, Finding::flow,
                                            Finding::reservoir};
  for (size_t i = 0; i < wrong.size(); ++i) {
    wrong_for_[i] = wrong[i] ? wrong_for_[i] + seconds : 0;
    if (wrong_for_[i] > parameters_.persistence && parameters_.monitor) {
      trip(findings[i]);
    }
  }
}

void LaneController::slowPeriod(const LaneReadings& now, double target, double target_rate,
                                const Broadcast& other, double seconds) {
  if (!started_) {
    last_position_ = now.position;
  }
  chooseSensor(now, other, seconds);
  if (!started_) {
    slow_pressure_ = now.pressure_a - now.pressure_b;
  }
  started_ = true;
  watch(now, seconds);

  // Both lanes trim their position until they push equally hard.
  slow_difference_ = follow(slow_difference_, now.pressure_a - now.pressure_b, seconds, 0.02);
  if (parameters_.equalize && other.healthy && healthy()) {
    trim_ = std::clamp(
        trim_ - parameters_.equalizing_gain * 0.5 * (slow_difference_ - other.difference) * seconds,
        -parameters_.equalizing_limit, parameters_.equalizing_limit);
  } else {
    trim_ = follow(trim_, 0, seconds, 0.2);
  }

  const double rod_speed = target_rate + parameters_.position_gain * (target + trim_ - position_);
  target_rate_ = std::clamp(rod_speed * parameters_.area / parameters_.pumpRate(),
                            -parameters_.max_speed, parameters_.max_speed);
}

void LaneController::speedPeriod(const LaneReadings& now, double seconds) {
  const double difference = now.pressure_a - now.pressure_b;
  slow_pressure_ = follow(slow_pressure_, difference, seconds, 1 / parameters_.pressure_corner);
  wanted_speed_ =
      std::clamp(target_rate_ - parameters_.pressure_feedback * (difference - slow_pressure_),
                 -parameters_.max_speed, parameters_.max_speed);

  const double gain =
      parameters_.rotor_inertia * parameters_.speed_bandwidth / parameters_.torque_constant;
  const double error = wanted_speed_ - now.speed;
  const double asked = gain * error + speed_sum_;
  wanted_current_ = std::clamp(asked, -parameters_.max_current, parameters_.max_current);
  if (asked == wanted_current_ || (asked > 0) != (error > 0)) {
    speed_sum_ += gain * parameters_.speed_bandwidth / 5 * error * seconds;
  }
}

double LaneController::currentPeriod(const LaneReadings& now, double seconds) {
  if (!healthy()) {
    return 0;
  }
  const double error = wanted_current_ - now.current;
  const double asked = parameters_.torque_constant * now.speed +
                       parameters_.inductance * parameters_.current_bandwidth * error +
                       current_sum_;
  const double voltage = std::clamp(asked, -parameters_.max_voltage, parameters_.max_voltage);
  if (asked == voltage) {
    current_sum_ += parameters_.resistance * parameters_.current_bandwidth * error * seconds;
  }
  return voltage;
}

}  // namespace eha
