// Heat over minutes and hours. A lane's losses are measured with the full simulation for a few
// seconds at several oil temperatures, and a slow model of the winding and the oil then runs on
// those.
#pragma once
#include <vector>

#include "eha/actuator.hpp"

namespace eha {

// What the surface is doing during a part of a flight.
struct Duty {
  double seconds;
  double ambient;  // °C
  double dynamic_pressure;
  double load, turbulence;      // N·m
  double amplitude, frequency;  // of the commanded motion, in radians and Hz
  int lanes = 2;
};

struct Losses {
  double copper, oil;  // W per lane, copper at the reference winding temperature
};
Losses measureLosses(Parameters parameters, const Duty& duty, double oil_temperature,
                     double seconds = 12);

struct HeatState {
  double winding, oil;
};
struct HeatPoint {
  double time, winding, oil, ambient, copper, other;
};
constexpr double kWindingLimit = 155;  // °C, insulation class F
std::vector<HeatPoint> followHeat(const Parameters& parameters, const std::vector<Duty>& flight,
                                  HeatState start, double sample_every);

}  // namespace eha
