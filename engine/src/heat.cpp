#include "eha/heat.hpp"

#include <algorithm>

namespace eha {
namespace {
constexpr double kWindingCapacity = 250, kBodyCapacity = 3500;  // J/K
constexpr double kWindingToBody = 5, kBodyToAir = 6;            // W/K
constexpr double kCopperRise = 0.0039, kReference = 40;         // resistance per K, at 40 °C
constexpr double kTableFrom = -50, kTableTo = 130, kTableStep = 30, kSlowStep = 0.5;
}  // namespace

Losses measureLosses(Parameters parameters, const Duty& duty, double oil_temperature,
                     double seconds) {
  parameters.oil_temperature = oil_temperature;
  parameters.dynamic_pressure = duty.dynamic_pressure;
  Actuator actuator(parameters, 7);
  if (duty.lanes == 1) {
    actuator.startWithout(1);
  }
  actuator.load = duty.load;
  actuator.setTurbulence(duty.turbulence);
  const auto move = [&](double time) {
    const double until = actuator.time() + time;
    while (actuator.time() < until) {
      actuator.command(duty.amplitude * std::sin(2 * kPi * duty.frequency * actuator.time()));
      actuator.run(0.001);
    }
  };
  move(2);
  const double electrical = actuator.plant.electrical_energy[0];
  const double copper = actuator.plant.copper_loss[0];
  const double work = actuator.plant.rod_work[0];
  move(seconds);
  const double lost_copper = actuator.plant.copper_loss[0] - copper;
  return {lost_copper / seconds, (actuator.plant.electrical_energy[0] - electrical -
                                  (actuator.plant.rod_work[0] - work) - lost_copper) /
                                     seconds};
}

std::vector<HeatPoint> followHeat(const Parameters& parameters, const std::vector<Duty>& flight,
                                  HeatState now, double sample_every) {
  std::vector<HeatPoint> out;
  double time = 0;
  double next_sample = 0;
  for (const Duty& duty : flight) {
    std::vector<Losses> table;
    for (double celsius = kTableFrom; celsius <= kTableTo; celsius += kTableStep) {
      table.push_back(measureLosses(parameters, duty, celsius));
    }
    for (const double end = time + duty.seconds; time < end; time += kSlowStep) {
      const double place =
          std::clamp((now.oil - kTableFrom) / kTableStep, 0.0, double(table.size()) - 1.001);
      const size_t i = size_t(place);
      const double share = place - double(i);
      const double copper = (table[i].copper + share * (table[i + 1].copper - table[i].copper)) *
                            (1 + kCopperRise * (now.winding - kReference));
      const double other = table[i].oil + share * (table[i + 1].oil - table[i].oil);
      if (time >= next_sample) {
        out.push_back({time, now.winding, now.oil, duty.ambient, copper, other});
        next_sample += sample_every;
      }
      const double inward = kWindingToBody * (now.winding - now.oil);
      now.winding += kSlowStep * (copper - inward) / kWindingCapacity;
      now.oil +=
          kSlowStep * (other + inward - kBodyToAir * (now.oil - duty.ambient)) / kBodyCapacity;
    }
  }
  return out;
}

}  // namespace eha
