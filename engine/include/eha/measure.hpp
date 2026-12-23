// Measurements that the studies, the tests and the project page share.
#pragma once
#include "eha/actuator.hpp"

namespace eha {

struct Response {
  double gain, phase;  // of a sine at one frequency, phase in radians
};
// Surface angle over commanded angle.
Response followSine(Actuator& actuator, double amplitude, double frequency);
// Outside moment over surface angle, in N·m/rad.
double stiffnessAt(Actuator& actuator, double moment, double frequency);

struct OilColumn {
  double simulated, computed;  // Hz
};
// The surface bouncing on the oil of one lane while its pump stands still, at a rod position and a
// rod load.
OilColumn oilColumn(Parameters parameters, double position, double rod_load);

}  // namespace eha
