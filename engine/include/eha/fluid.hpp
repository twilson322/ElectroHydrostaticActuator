// The oil: how it compresses with some air in it, and how its viscosity follows temperature.
#pragma once
#include "eha/parameters.hpp"

namespace eha {

constexpr double kLowestPressure = 2e3;

// Oil with a little air in it at one pressure. swelling is its volume relative to the oil alone at
// atmospheric pressure.
struct Mixture {
  double swelling, bulk_modulus;
};
inline Mixture mixture(const Parameters& parameters, double pressure) {
  const double compression =
      (pressure - kAtmosphere) /
      parameters.oil_bulk;  // below 0.03, so three terms of exp(-x) are plenty
  const double oil = 1 - compression * (1 - compression / 2 * (1 - compression / 3));
  const double air = parameters.entrained_air * kAtmosphere / pressure;
  return {oil + air, (oil + air) / (oil / parameters.oil_bulk + air / pressure)};
}

// Kinematic viscosity in cSt from Walther's law, through 14 cSt at 40 °C and 3.45 cSt at 100 °C.
double viscosity(double celsius);
inline double relativeViscosity(double celsius) {
  return viscosity(celsius) / viscosity(40);
}

}  // namespace eha
