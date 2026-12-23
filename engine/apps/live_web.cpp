// The simulation behind the project page, compiled to WebAssembly by tools/build_web.sh. Each
// actuator on the page has its own slot.
#include <memory>

#include "eha/actuator.hpp"

using namespace eha;

namespace {
constexpr int kSlots = 4, kValues = 40;
std::unique_ptr<Actuator> slots[kSlots];
float state[kValues];
}  // namespace

extern "C" {

void live_create(int slot, int seed, int monitor, int equalize) {
  Parameters parameters;
  parameters.monitor = monitor;
  parameters.equalize = equalize;
  slots[slot] = std::make_unique<Actuator>(parameters, unsigned(seed));
}
void live_command(int slot, double degrees) {
  slots[slot]->command(radians(degrees));
}
void live_load(int slot, double moment, double turbulence) {
  slots[slot]->load = moment;
  slots[slot]->setTurbulence(turbulence);
}
void live_break(int slot, int lane, int fault) {
  slots[slot]->inject(lane, Fault(fault));
}
void live_bypass(int slot, int lane) {
  slots[slot]->bypass(lane);
}
void live_offset(int slot, int lane, double millimeters) {
  slots[slot]->setSensorOffset(lane, millimeters / 1000, millimeters / 1000);
}
void live_equalize(int slot, int on) {
  slots[slot]->setEqualizing(on);
}
void live_step(int slot, int milliseconds) {
  slots[slot]->run(0.001 * milliseconds);
}

// Time, surface angle and command in degrees, then for each lane: rod position in mm, rod force in
// kN, both chamber pressures in MPa, motor speed in rpm, motor current, bypass opening, what its
// monitor found, trip time, trim in mm.
const float* live_state(int slot) {
  const Actuator& actuator = *slots[slot];
  float* out = state;
  const auto put = [&](double value) { *out++ = float(value); };
  put(actuator.time());
  put(degrees(actuator.plant.state.angle));
  put(degrees(actuator.commanded()));
  for (int k = 0; k < kLanes; ++k) {
    const LaneState& lane = actuator.plant.state.lane[k];
    put(1000 * lane.position);
    put(actuator.plant.rodForce(k) / 1000);
    put(lane.pressure_a / 1e6);
    put(lane.pressure_b / 1e6);
    put(rpm(lane.speed));
    put(lane.current);
    put(actuator.plant.condition[k].bypass);
    put(int(actuator.controller(k).finding()));
    put(actuator.tripTime(k));
    put(1000 * actuator.controller(k).trim());
  }
  return state;
}
}
