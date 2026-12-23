#include "eha/actuator.hpp"

#include <algorithm>

namespace eha {
namespace {
constexpr int kSpeedEvery = 4, kSlowEvery = 20, kSubsteps = 2;
constexpr double kNever = -1, kTargetFilter = 0.004, kGustTime = 0.15;
constexpr double kSealLeak = 2.5e-11, kOutsideLeak = 4e-12, kSensorJump = 4e-3, kSensorDrift = 4e-3;
}  // namespace

const char* name(Fault fault) {
  constexpr const char* names[] = {"none",         "drive loss",     "runaway",
                                   "seized pump",  "seal leak",      "oil loss",
                                   "stuck sensor", "jumping sensor", "drifting sensor"};
  return names[int(fault)];
}
const char* name(Finding finding) {
  constexpr const char* names[] = {"none", "drive", "speed", "flow", "reservoir", "by hand"};
  return names[int(finding)];
}

Actuator::Actuator(const Parameters& parameters, unsigned seed)
    : plant(parameters),
      parameters_(parameters),
      controllers_{LaneController(parameters), LaneController(parameters)},
      random_(seed) {
  trip_time_.fill(kNever);
}

void Actuator::startWithout(int lane) {
  bypass(lane);
  trip_time_[lane] = -1e3;
  plant.condition[lane].bypass = 1;
}

LaneReadings Actuator::read(int lane) {
  const LaneState& lane_state = plant.state.lane[lane];
  const auto noisy = [&](double value, double deviation) {
    return value + deviation * normal_(random_);
  };
  LaneReadings out{{},
                   noisy(lane_state.speed, parameters_.speed_noise),
                   noisy(lane_state.current, parameters_.current_noise),
                   noisy(lane_state.pressure_a + pressure_offset_[lane], parameters_.pressure_noise),
                   noisy(lane_state.pressure_b, parameters_.pressure_noise),
                   noisy(lane_state.reservoir, parameters_.pressure_noise)};
  for (int i = 0; i < 2; ++i) {
    out.position[i] = noisy(lane_state.position + offsets_[lane][i], parameters_.position_noise);
  }
  const auto [fault, since] = faults_[lane];
  if (fault == Fault::stuck_sensor) {
    out.position[0] = frozen_[lane];
  } else {
    frozen_[lane] = out.position[0];
  }
  if (fault == Fault::jumping_sensor) {
    out.position[0] += kSensorJump;
  }
  if (fault == Fault::drifting_sensor) {
    out.position[0] += kSensorDrift * (time_ - since);
  }
  return out;
}

void Actuator::applyFault(int lane) {
  LaneCondition& now = plant.condition[lane];
  const Fault fault = faults_[lane].fault;
  now.seized = fault == Fault::seized_pump;
  now.extra_leak = wear_[lane] + (fault == Fault::seal_leak ? kSealLeak : 0);
  now.outside_leak = fault == Fault::oil_loss ? kOutsideLeak : 0;
  now.open_circuit = fault == Fault::drive_loss || !controllers_[lane].healthy();
  if (fault == Fault::runaway) {
    now.voltage = std::clamp(parameters_.torque_constant * plant.state.lane[lane].speed +
                                 1.5 * (parameters_.max_current - plant.state.lane[lane].current),
                             -parameters_.max_voltage, parameters_.max_voltage);
  }
}

void Actuator::moveBypass(int lane) {
  if (controllers_[lane].healthy()) {
    return;
  }
  if (trip_time_[lane] == kNever) {
    trip_time_[lane] = time_;
  }
  plant.condition[lane].bypass = std::clamp(
      (time_ - trip_time_[lane] - parameters_.bypass_delay) / parameters_.bypass_travel, 0.0, 1.0);
}

void Actuator::step() {
  std::array<LaneReadings, kLanes> readings;
  if (periods_ % kSlowEvery == 0) {
    const double seconds = kSlowEvery * kPeriod;
    const double last = smooth_target_;
    smooth_target_ += (commanded_ - smooth_target_) * (1 - std::exp(-seconds / kTargetFilter));
    const double target = linkage(parameters_, smooth_target_).extension;
    const double rate = (target - linkage(parameters_, last).extension) / seconds;
    gust_ += -gust_ * seconds / kGustTime +
             turbulence_ * std::sqrt(2 * seconds / kGustTime) * normal_(random_);
    plant.external_moment = load + gust_;
    std::array<Broadcast, kLanes> sent;
    for (int k = 0; k < kLanes; ++k) {
      controllers_[k].slowPeriod(read(k), target, rate, messages_[1 - k], seconds);
      sent[k] = controllers_[k].broadcast();
      if (!plant.condition[k].installed) {
        sent[k].healthy = false;
      }
    }
    messages_ = sent;
  }
  for (int k = 0; k < kLanes; ++k) {
    readings[k] = read(k);
    if (periods_ % kSpeedEvery == 0) {
      controllers_[k].speedPeriod(readings[k], kSpeedEvery * kPeriod);
    }
    plant.condition[k].voltage = controllers_[k].currentPeriod(readings[k], kPeriod);
    applyFault(k);
    moveBypass(k);
  }
  for (int i = 0; i < kSubsteps; ++i) {
    plant.advance(kPeriod / kSubsteps);
  }
  for (int k = 0; k < kLanes; ++k) {
    if (plant.condition[k].installed) {
      lowest_chamber_ = std::min(
          {lowest_chamber_, plant.state.lane[k].pressure_a, plant.state.lane[k].pressure_b});
    }
  }
  ++periods_;
  time_ = periods_ * kPeriod;
}

}  // namespace eha
