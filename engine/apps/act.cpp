// Moves the surface, breaks something if asked to, and prints what happened or writes a log. Usage:
// act [--name value ...]
#include <algorithm>
#include <cstdio>
#include <string>

#include "eha/actuator.hpp"

using namespace eha;

int main(int argc, char** argv) {
  Parameters parameters;
  double angle = 8;
  double frequency = 0.5;
  double load = 300;
  double seconds = 4;
  double fault_time = 2;
  int fault = 0;
  int seed = 1;
  bool log = false;
  for (int i = 1; i < argc; ++i) {
    const std::string option = argv[i];
    if (option == "--log") {
      log = true;
      continue;
    }
    if (option == "--unwatched") {
      parameters.monitor = false;
      continue;
    }
    if (i + 1 >= argc) {
      return std::fprintf(stderr, "missing value for %s\n", option.c_str()), 1;
    }
    const std::string text = argv[++i];
    const double value = std::atof(text.c_str());
    if (option == "--angle") {
      angle = value;
    } else if (option == "--frequency") {
      frequency = value;
    } else if (option == "--load") {
      load = value;
    } else if (option == "--oil") {
      parameters.oil_temperature = value;
    } else if (option == "--seconds") {
      seconds = value;
    } else if (option == "--at") {
      fault_time = value;
    } else if (option == "--seed") {
      seed = int(value);
    } else if (option == "--fault") {
      while (fault < kFaults && text != name(Fault(fault))) {
        ++fault;
      }
      if (fault == kFaults) {
        std::fprintf(stderr, "faults:");
        for (int number = 1; number < kFaults; ++number) {
          std::fprintf(stderr, " \"%s\"", name(Fault(number)));
        }
        return std::fprintf(stderr, "\n"), 1;
      }
    } else {
      return std::fprintf(stderr,
                          "options: --angle deg --frequency Hz --load N·m --oil °C --seconds s "
                          "--fault name --at s --seed n --unwatched --log\n"),
             1;
    }
  }
  Actuator actuator(parameters, unsigned(seed));
  actuator.load = load;
  double worst = 0;
  bool broken = false;
  if (log) {
    std::printf(
        "time,commanded_deg,angle_deg,force_a,force_b,pressure_a1,pressure_b1,speed_1,current_1\n");
  }
  while (actuator.time() < seconds) {
    if (!broken && actuator.time() >= fault_time) {
      actuator.inject(0, Fault(fault));
      broken = true;
    }
    actuator.command(radians(angle) * std::sin(2 * kPi * frequency * actuator.time()));
    actuator.run(0.001);
    if (actuator.time() > 0.5) {
      worst = std::max(worst, std::fabs(actuator.plant.state.angle - actuator.commanded()));
    }
    const LaneState& lane = actuator.plant.state.lane[0];
    if (log) {
      std::printf("%.3f,%.4f,%.4f,%.0f,%.0f,%.0f,%.0f,%.1f,%.2f\n", actuator.time(),
                  degrees(actuator.commanded()), degrees(actuator.plant.state.angle),
                  actuator.plant.rodForce(0), actuator.plant.rodForce(1), lane.pressure_a,
                  lane.pressure_b, lane.speed, lane.current);
    }
  }
  if (log) {
    return 0;
  }
  std::printf("largest error %.2f degrees\n", degrees(worst));
  if (!actuator.controller(0).healthy()) {
    std::printf("lane A was switched off %.0f ms after the fault by its %s check\n",
                1000 * (actuator.tripTime(0) - fault_time), name(actuator.controller(0).finding()));
  } else if (actuator.controller(0).lostSensor() >= 0) {
    std::printf("lane A dropped its sensor %d\n", actuator.controller(0).lostSensor() + 1);
  }
}
