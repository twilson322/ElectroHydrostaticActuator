#include "eha/measure.hpp"

#include <algorithm>
#include <complex>

#include "eha/fluid.hpp"

namespace eha {
namespace {
// Drives something with a sine and returns the surface angle's part at that frequency.
template <typename Drive>
std::complex<double> driven(Actuator& actuator, double frequency, const Drive& drive) {
  const double settle = std::max(1.0, 2 / frequency);
  const double cycles = std::max(4.0, std::ceil(1.0 * frequency));
  const long samples = std::lround(cycles / frequency / Actuator::kPeriod);
  const long skipped = std::lround(settle / Actuator::kPeriod);
  std::complex<double> sum = 0;
  for (long i = -skipped; i < samples; ++i) {
    const double phase = 2 * kPi * frequency * double(i) * Actuator::kPeriod;
    drive(std::sin(phase));
    actuator.step();
    if (i >= 0) {
      sum += actuator.plant.state.angle * std::polar(1.0, -phase);
    }
  }
  return sum * std::complex<double>(0, 2.0 / double(samples));
}
}  // namespace

Response followSine(Actuator& actuator, double amplitude, double frequency) {
  const double middle = actuator.commanded();
  const auto out = driven(actuator, frequency,
                          [&](double wave) { actuator.command(middle + amplitude * wave); }) /
                   amplitude;
  actuator.command(middle);
  return {std::abs(out), std::arg(out)};
}

double stiffnessAt(Actuator& actuator, double moment, double frequency) {
  const double steady = actuator.load;
  const auto out =
      driven(actuator, frequency, [&](double wave) { actuator.load = steady + moment * wave; });
  actuator.load = steady;
  return moment / std::abs(out);
}

OilColumn oilColumn(Parameters parameters, double position, double rod_load) {
  parameters.seal_friction = parameters.rod_damping = parameters.surface_damping = 0;
  parameters.mount_damping =
      0.2 * std::sqrt(parameters.mount_stiffness *
                      parameters.piston_mass);  // only quiets the piston rattling on its mount
  parameters.dynamic_pressure = 0;
  Plant plant(parameters);
  plant.hold_rotors = true;
  plant.condition[1].installed = false;
  plant.setAngle(angleAt(parameters, position));
  LaneState& lane = plant.state.lane[0];
  const double difference = rod_load / parameters.area;
  lane.pressure_a += std::max(0.0, difference);
  lane.pressure_b += std::max(0.0, -difference);
  lane.position += rod_load / parameters.mount_stiffness;
  const double leverage = linkage(parameters, plant.state.angle).leverage;
  plant.external_moment = -rod_load * leverage;

  const double oil =
      parameters.area * parameters.area *
      (mixture(parameters, lane.pressure_a).bulk_modulus / plant.chamberVolume(0, true) +
       mixture(parameters, lane.pressure_b).bulk_modulus / plant.chamberVolume(0, false));
  const double surface = parameters.surface_inertia / (leverage * leverage);
  const double mount = parameters.mount_stiffness;
  const double sum = (oil + mount) / parameters.piston_mass + mount / surface;
  const double product = oil * mount / (parameters.piston_mass * surface);
  const double computed = std::sqrt((sum - std::sqrt(sum * sum - 4 * product)) / 2) / (2 * kPi);

  constexpr double kStep = 2e-6;
  plant.state.rate = 2e-3 / leverage;
  double last = plant.state.rate;
  double first_crossing = 0;
  double crossing = 0;
  int crossings = 0;
  for (long i = 1; crossings < 13 && i < 1000000; ++i) {
    plant.advance(kStep);
    const double rate = plant.state.rate;
    if (last > 0 && rate <= 0) {
      crossing = kStep * (double(i) - rate / (rate - last));
      if (!crossings++) {
        first_crossing = crossing;
      }
    }
    last = rate;
  }
  return {(crossings - 1) / (crossing - first_crossing), computed};
}

}  // namespace eha
