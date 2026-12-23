#include "eha/fluid.hpp"

namespace eha {

double viscosity(double celsius) {
  const auto twice_log = [](double value) { return std::log10(std::log10(value + 0.7)); };
  const auto log_kelvin = [](double celsius) { return std::log10(celsius + 273.15); };
  static const double slope =
      (twice_log(14.0) - twice_log(3.45)) / (log_kelvin(100) - log_kelvin(40));
  static const double level = twice_log(14.0) + slope * log_kelvin(40);
  return std::pow(10, std::pow(10, level - slope * log_kelvin(celsius))) - 0.7;
}

}  // namespace eha
