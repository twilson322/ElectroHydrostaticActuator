#include "eha/plant.hpp"

#include <algorithm>

#include "eha/fluid.hpp"

namespace eha {
namespace {
constexpr int kStates = sizeof(PlantState) / sizeof(double);
constexpr double kStopStiffness = 2e8, kStopDamping = 2e4;

static_assert(sizeof(PlantState) == kStates * sizeof(double), "PlantState must hold doubles only");
double* values(PlantState& state) {
  return reinterpret_cast<double*>(&state);
}
const double* values(const PlantState& state) {
  return reinterpret_cast<const double*>(&state);
}

// The state after following a constant slope for a while.
PlantState ahead(const PlantState& start, const PlantState& slope, double seconds) {
  PlantState end;
  for (int i = 0; i < kStates; ++i) {
    values(end)[i] = values(start)[i] + seconds * values(slope)[i];
  }
  return end;
}

// Turbulent flow through an opening, smoothed where the pressure difference changes sign.
double orifice(double area, double difference, double density) {
  constexpr double kLaminar = 2e4;
  return area * difference * std::sqrt(2 / density) /
         std::pow(difference * difference + kLaminar * kLaminar, 0.25);
}
}  // namespace

Plant::Plant(const Parameters& parameters) : parameters_(parameters) {
  for (LaneState& lane : state.lane) {
    lane = {0, 0, parameters.boost, parameters.boost, 0, 0, parameters.boost};
  }
  state.angle = state.rate = 0;
  setOilTemperature(parameters.oil_temperature);
}

void Plant::setOilTemperature(double celsius) {
  const double viscosity = relativeViscosity(celsius);
  leak_scale_ = 1 / viscosity;
  drag_scale_ = std::sqrt(viscosity);  // thick oil warms and thins where it is sheared
}

void Plant::setAngle(double angle) {
  state.angle = angle;
  for (LaneState& lane : state.lane) {
    lane.position = linkage(parameters_, angle).extension;
  }
}

double Plant::linkForce(const LaneState& lane, const Linkage& link, double rate) const {
  return parameters_.mount_stiffness * (lane.position - link.extension) +
         parameters_.mount_damping * (lane.velocity - link.leverage * rate);
}
double Plant::rodForce(int lane) const {
  return condition[lane].installed
             ? linkForce(state.lane[lane], linkage(parameters_, state.angle), state.rate)
             : 0;
}
double Plant::chamberVolume(int lane, bool chamber_a) const {
  const Parameters& parameters = parameters_;
  return parameters.dead_volume +
         parameters.area *
             (parameters.half_stroke + (chamber_a ? 1 : -1) * state.lane[lane].position);
}
double Plant::oilContent(int lane) const {
  const Parameters& parameters = parameters_;
  const LaneState& now = state.lane[lane];
  const double gas = parameters.gas_volume * parameters.boost / now.reservoir;
  const double reservoir_oil = parameters.reservoir_volume + parameters.gas_volume - gas;
  return chamberVolume(lane, true) / mixture(parameters, now.pressure_a).swelling +
         chamberVolume(lane, false) / mixture(parameters, now.pressure_b).swelling +
         reservoir_oil / mixture(parameters, now.reservoir).swelling;
}

Plant::Pressures Plant::pressures(const LaneState& lane) const {
  return {std::max(lane.pressure_a, kLowestPressure), std::max(lane.pressure_b, kLowestPressure),
          std::max(lane.reservoir, kLowestPressure)};
}

PlantState Plant::slope(const PlantState& now) const {
  const Linkage link = linkage(parameters_, now.angle);
  double moment = -parameters_.aerodynamicStiffness() * now.angle + external_moment -
                  parameters_.surface_damping * now.rate;
  PlantState change;
  for (int k = 0; k < kLanes; ++k) {
    if (!condition[k].installed) {
      change.lane[k] = {};
      continue;
    }
    const double rod_force = linkForce(now.lane[k], link, now.rate);
    motorSlope(now.lane[k], condition[k], change.lane[k]);
    oilSlope(now.lane[k], condition[k], change.lane[k]);
    pistonSlope(now.lane[k], rod_force, change.lane[k]);
    moment += rod_force * link.leverage;
  }
  change.angle = now.rate;
  change.rate = moment / parameters_.surface_inertia;
  return change;
}

void Plant::motorSlope(const LaneState& lane, const LaneCondition& now, LaneState& change) const {
  const Parameters& p = parameters_;
  constexpr double kSeizedDecay = 2000;  // 1/s
  constexpr double kOpenCircuitDecay = 4000;
  const double difference = pressures(lane).a - pressures(lane).b;
  const double drag = (p.pump_drag + p.pump_pressure_drag * p.pumpRate() * std::fabs(difference)) *
                          std::tanh(lane.speed / 2) +
                      p.pump_viscous_drag * drag_scale_ * lane.speed;
  const double torque = p.torque_constant * lane.current - p.pumpRate() * difference - drag;

  if (hold_rotors) {
    change.speed = 0;
  } else if (now.seized) {
    change.speed = -kSeizedDecay * lane.speed;
  } else {
    change.speed = torque / p.rotor_inertia;
  }

  if (now.open_circuit) {
    change.current = -kOpenCircuitDecay * lane.current;
  } else {
    const double back_emf = p.torque_constant * lane.speed;
    change.current = (now.voltage - p.resistance * lane.current - back_emf) / p.inductance;
  }
}

void Plant::oilSlope(const LaneState& lane, const LaneCondition& now, LaneState& change) const {
  const Parameters& p = parameters_;
  const auto [a, b, reservoir] = pressures(lane);
  const double difference = a - b;

  const double pumped = p.pumpRate() * lane.speed;
  const double relieved = p.relief_gain * (std::max(0.0, difference - p.relief_pressure) -
                                           std::max(0.0, -difference - p.relief_pressure));
  const double leaked = ((p.pump_leak + p.piston_leak) * leak_scale_ + now.extra_leak) * difference;
  const double bypassed = now.bypass * orifice(p.bypass_area, difference, p.oil_density);
  const double from_b_to_a = pumped - leaked - relieved - bypassed;
  const auto refill = [&, reservoir = reservoir](double chamber) {
    return p.check_gain * std::max(0.0, reservoir - chamber) +
           p.case_leak * leak_scale_ * (reservoir - chamber);
  };
  const double refill_a = refill(a);
  const double refill_b = refill(b);
  const double spilled = now.outside_leak * std::max(0.0, a - kAtmosphere);

  // Oil keeps its mass, not its volume, on the way from one pressure to another.
  const Mixture oil_a = mixture(p, a);
  const Mixture oil_b = mixture(p, b);
  const Mixture oil_reservoir = mixture(p, reservoir);
  const auto arriving = [](double flow, const Mixture& from, const Mixture& to) {
    return flow > 0 ? flow * to.swelling / from.swelling : flow;
  };
  const double piston_sweep = p.area * lane.velocity;
  const double volume_a = p.dead_volume + p.area * (p.half_stroke + lane.position);
  const double volume_b = p.dead_volume + p.area * (p.half_stroke - lane.position);
  change.pressure_a = oil_a.bulk_modulus / volume_a *
                      (arriving(from_b_to_a, oil_b, oil_a) +
                       arriving(refill_a, oil_reservoir, oil_a) - spilled - piston_sweep);
  change.pressure_b = oil_b.bulk_modulus / volume_b *
                      (arriving(-from_b_to_a, oil_a, oil_b) +
                       arriving(refill_b, oil_reservoir, oil_b) + piston_sweep);

  const double gas = p.gas_volume * p.boost / reservoir;
  const double stored = std::max(p.reservoir_volume + p.gas_volume - gas, 0.0);
  change.reservoir =
      (arriving(-refill_a, oil_a, oil_reservoir) + arriving(-refill_b, oil_b, oil_reservoir)) /
      (gas / reservoir + stored / oil_reservoir.bulk_modulus);
}

void Plant::pistonSlope(const LaneState& lane, double rod_force, LaneState& change) const {
  const Parameters& p = parameters_;
  const double past_end = std::fabs(lane.position) - p.half_stroke;
  double end_stop = 0;
  if (past_end > 0) {
    end_stop =
        std::copysign(kStopStiffness * past_end, lane.position) + kStopDamping * lane.velocity;
  }
  const double friction =
      p.seal_friction * std::tanh(lane.velocity / 0.005) + p.rod_damping * lane.velocity;
  const double difference = pressures(lane).a - pressures(lane).b;
  change.position = lane.velocity;
  change.velocity = (p.area * difference - friction - end_stop - rod_force) / p.piston_mass;
}

void Plant::advance(double seconds) {
  if (hold_rotors) {
    for (LaneState& lane : state.lane) {
      lane.speed = held_speed;
    }
  }
  for (int k = 0; k < kLanes; ++k) {
    const LaneState& lane = state.lane[k];
    if (!condition[k].open_circuit) {
      electrical_energy[k] += seconds * condition[k].voltage * lane.current;
    }
    copper_loss[k] += seconds * parameters_.resistance * lane.current * lane.current;
    rod_work[k] += seconds * rodForce(k) * linkage(parameters_, state.angle).leverage * state.rate;
  }
  // Runge-Kutta of fourth order.
  const PlantState first = slope(state);
  const PlantState second = slope(ahead(state, first, seconds / 2));
  const PlantState third = slope(ahead(state, second, seconds / 2));
  const PlantState fourth = slope(ahead(state, third, seconds));
  for (int i = 0; i < kStates; ++i) {
    values(state)[i] +=
        seconds / 6 *
        (values(first)[i] + 2 * values(second)[i] + 2 * values(third)[i] + values(fourth)[i]);
  }
  for (LaneState& lane : state.lane) {
    for (double* pressure : {&lane.pressure_a, &lane.pressure_b, &lane.reservoir}) {
      *pressure = std::max(*pressure, kLowestPressure);
    }
  }
}

}  // namespace eha
