// Tests of the actuator simulation. Each result is compared with something computed another way.
// Prints a summary and saves it to results/tests_engine.txt, where tools/export_web_data.py reads
// it.
#include <chrono>
#include <cstdio>
#include <fstream>
#include <stdexcept>
#include <string>

#include "eha/fluid.hpp"
#include "eha/heat.hpp"
#include "eha/measure.hpp"

using namespace eha;

namespace {
void expect(bool condition, const std::string& message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}
bool near(double value, double wanted, double share) {
  return std::fabs(value - wanted) <= share * std::fabs(wanted);
}

void oilStiffnessMatchesItsVolume() {
  for (const double air : {0.0, 0.005, 0.02}) {
    Parameters parameters;
    parameters.entrained_air = air;
    for (const double pressure : {3e5, 1.5e6, 1e7, 2.1e7}) {
      const double step = pressure * 1e-4;
      const double measured =
          -mixture(parameters, pressure).swelling * 2 * step /
          (mixture(parameters, pressure + step).swelling - mixture(parameters, pressure - step).swelling);
      expect(near(mixture(parameters, pressure).bulk_modulus, measured, 1e-3),
             "bulk modulus differs from the slope of the volume");
    }
  }
  expect(near(viscosity(40), 14, 1e-6) && near(viscosity(100), 3.45, 1e-6),
         "viscosity misses the two points it was drawn through");
}

void noOilIsLostOrMade() {
  Actuator actuator(Parameters{}, 1);
  actuator.load = 1500;
  actuator.setTurbulence(300);
  const double before = actuator.plant.oilContent(0);
  for (int k = 0; k < 6; ++k) {
    actuator.command(radians(k % 2 ? -22 : 22));
    actuator.run(1);
  }
  expect(near(actuator.plant.oilContent(0), before, 1e-3),
         "a lane gained or lost more than 0.1% of its oil");
}

void leakedOilLeavesTheLane() {
  Actuator actuator(Parameters{}, 1);
  actuator.run(0.5);
  const double before = actuator.plant.oilContent(0);
  actuator.inject(0, Fault::oil_loss);
  double spilled = 0;
  for (int i = 0; i < 2000; ++i) {
    spilled += 0.001 * 4e-12 * (actuator.plant.state.lane[0].pressure_a - kAtmosphere);
    actuator.run(0.001);
  }
  expect(near(before - actuator.plant.oilContent(0), spilled, 0.03),
         "the reservoir does not account for the leak");
}

void surfaceBouncesAtTheComputedFrequency() {
  for (const double stiffness : {5e7, 5e9}) {
    Parameters parameters;
    parameters.mount_stiffness = stiffness;
    for (const double position : {-0.045, -0.02, 0.0, 0.03}) {
      for (const double force : {0.0, 12000.0}) {
        const OilColumn found = oilColumn(parameters, position, force);
        expect(near(found.simulated, found.computed, 0.03),
               "the oil column is off by more than 3%");
      }
    }
  }
  Parameters rigid;
  rigid.mount_stiffness = 5e9;
  const auto alone = [&](double position) {
    return oilColumn(rigid, position, 0).simulated /
           linkage(rigid, angleAt(rigid, position)).leverage;
  };
  expect(alone(0) < 0.85 * alone(0.045) && alone(0) < 0.85 * alone(-0.045),
         "the oil is not softest in the middle of the stroke");
}

void leverageIsTheSlopeOfTheRod() {
  const Parameters parameters;
  for (const double angle : {-28.0, -10.0, 0.0, 15.0, 28.0}) {
    const double actuator = radians(angle);
    const double step = 1e-6;
    expect(
        near(linkage(parameters, actuator).leverage,
             (linkage(parameters, actuator + step).extension - linkage(parameters, actuator - step).extension) / (2 * step), 1e-6),
        "leverage is not the slope of the extension");
    expect(std::fabs(angleAt(parameters, linkage(parameters, actuator).extension) - actuator) < 1e-9,
           "the angle does not come back from the extension");
  }
}

void energyBalances() {
  Parameters parameters;
  parameters.position_noise = parameters.pressure_noise = parameters.speed_noise = parameters.current_noise = 0;
  parameters.seal_friction = parameters.rod_damping = parameters.pump_drag = parameters.pump_viscous_drag = parameters.pump_pressure_drag = 0;
  parameters.pump_leak = parameters.piston_leak = parameters.case_leak = 0;
  Actuator actuator(parameters, 1);
  actuator.load = -2500;
  actuator.run(1);
  const double before = actuator.plant.electrical_energy[0] - actuator.plant.copper_loss[0];
  const double work = actuator.plant.rod_work[0];
  actuator.command(radians(15));
  actuator.run(1.5);
  expect(near(actuator.plant.electrical_energy[0] - actuator.plant.copper_loss[0] - before,
              actuator.plant.rod_work[0] - work, 0.03),
         "electrical energy does not end up at the rod");
}

void topSpeedAndStallMatchTheirFormulas() {
  Parameters parameters;
  parameters.monitor = false;
  parameters.dynamic_pressure = 0;
  Actuator actuator(parameters, 1);
  actuator.command(radians(-20));
  actuator.run(1.5);
  actuator.command(radians(20));
  double fastest = 0;
  for (int i = 0; i < 600; ++i) {
    actuator.run(0.001);
    fastest = std::max(fastest, actuator.plant.state.lane[0].velocity);
  }
  expect(near(fastest, parameters.topRodSpeed(), 0.08),
         "top rod speed differs from pump flow over piston area");

  Actuator pushed(parameters, 1);
  pushed.startWithout(1);
  pushed.load = -0.97 * parameters.stall() * parameters.horn;
  pushed.run(3);
  expect(std::fabs(degrees(pushed.plant.state.angle)) < 1,
         "one lane cannot hold a load just below stall");
  pushed.load = -1.1 * parameters.stall() * parameters.horn;
  pushed.run(3);
  expect(degrees(pushed.plant.state.angle) < -5,
         "one lane holds more than its relief valve allows");
}

void halvingTheTimeStepChangesNothing() {
  const auto drive = [](int split) {
    Plant plant{Parameters{}};
    for (int i = 0; i < 20000; ++i) {
      const double time = i * 2.5e-5;
      for (LaneCondition& lane : plant.condition) {
        lane.voltage = 40 * std::sin(12 * time);
      }
      plant.external_moment = 800 * std::sin(30 * time);
      for (int k = 0; k < split; ++k) {
        plant.advance(2.5e-5 / split);
      }
    }
    return plant.state;
  };
  const PlantState coarse = drive(1);
  const PlantState fine = drive(4);
  expect(std::fabs(coarse.angle - fine.angle) < 1e-6 &&
             near(coarse.lane[0].difference(), fine.lane[0].difference(), 2e-3),
         "the time step is too long");
}

void lanesShareTheLoad() {
  Actuator actuator(Parameters{}, 4);
  actuator.setSensorOffset(0, 1e-4, 1e-4);
  actuator.setSensorOffset(1, -1e-4, -1e-4);
  actuator.load = -1000;
  actuator.run(4);
  const double each = 1000 / (2 * linkage(Parameters{}, actuator.plant.state.angle).leverage);
  expect(near(actuator.plant.rodForce(0), each, 0.05) && near(actuator.plant.rodForce(1), each, 0.05),
         "the lanes do not carry half the load each");
}

void everyDangerousFaultIsCaught() {
  for (const Fault fault : {Fault::drive_loss, Fault::runaway, Fault::seized_pump}) {
    for (const double celsius : {-20.0, 40.0, 90.0}) {
      for (int lane = 0; lane < kLanes; ++lane) {
        Parameters parameters;
        parameters.oil_temperature = celsius;
        Actuator actuator(parameters, unsigned(11 + lane));
        Actuator whole(parameters, unsigned(11 + lane));
        double worst = 0;
        for (Actuator* each : {&actuator, &whole}) {
          each->load = 800;
        }
        while (actuator.time() < 3) {
          if (std::fabs(actuator.time() - 1.2) < 1e-6) {
            actuator.inject(lane, fault);
          }
          for (Actuator* each : {&actuator, &whole}) {
            each->command(radians(8) * std::sin(4 * each->time()));
            each->run(0.001);
          }
          worst = std::max(worst, std::fabs(actuator.plant.state.angle - whole.plant.state.angle));
        }
        expect(!actuator.controller(lane).healthy() && actuator.controller(1 - lane).healthy(),
               std::string(name(fault)) + ": the wrong lanes are running");
        expect(actuator.plant.condition[lane].bypass == 1 && degrees(worst) < 0.5,
               std::string(name(fault)) + ": the surface moved too far");
      }
    }
  }
}

void theBrokenSensorIsTheOneDropped() {
  for (const Fault fault : {Fault::jumping_sensor, Fault::drifting_sensor, Fault::stuck_sensor}) {
    for (unsigned seed = 1; seed <= 12; ++seed) {
      Actuator actuator(Parameters{}, seed);
      actuator.setSensorOffset(0, seed % 2 ? 1e-4 : -1e-4, seed % 3 ? -1e-4 : 1e-4);
      actuator.setSensorOffset(1, seed % 4 ? 1e-4 : -1e-4, 1e-4);
      actuator.load = 80.0 * seed;
      while (actuator.time() < 4) {
        if (std::fabs(actuator.time() - 1 - 0.05 * seed) < 1e-6) {
          actuator.inject(0, fault);
        }
        actuator.command(radians(6) * std::sin(3 * actuator.time()));
        actuator.run(0.001);
      }
      expect(actuator.controller(0).lostSensor() == 0 && actuator.controller(0).healthy() &&
                 actuator.controller(1).healthy(),
             std::string(name(fault)) + ": the good sensor was dropped");
    }
  }
}

void aPassiveLaneOnlyDrags() {
  Parameters parameters;
  Actuator actuator(parameters, 1);
  actuator.startWithout(1);
  actuator.command(radians(-20));
  actuator.run(1.5);
  actuator.command(radians(20));
  double drag = 0;
  for (int i = 0; i < 400; ++i) {
    actuator.run(0.001);
    drag = std::min(drag, actuator.plant.rodForce(1));
  }
  const double flow = parameters.topRodSpeed() * parameters.area;
  const double across = 0.5 * parameters.oil_density * std::pow(flow / parameters.bypass_area, 2);
  expect(near(-drag, across * parameters.area + parameters.seal_friction + parameters.rod_damping * parameters.topRodSpeed(), 0.15),
         "drag of the passive lane differs from the orifice formula");
}

void chambersNeverRunDry() {
  for (const double celsius : {-40.0, 40.0}) {
    Parameters parameters;
    parameters.oil_temperature = celsius;
    Actuator actuator(parameters, 1);
    actuator.load = 1500;
    actuator.setTurbulence(200);
    actuator.run(0.5);
    for (int k = 0; k < 6; ++k) {
      actuator.command(radians(k % 2 ? -22 : 22));
      actuator.run(0.8);
    }
    expect(actuator.lowestChamber() > 0.5 * parameters.boost, "a chamber fell far below the reservoir");
  }
}

void slowHeatModelMatchesItsSteadyState() {
  const Duty duty{12 * 3600, 20, 0, 2500, 0, 0, 1, 1};
  const Parameters parameters;
  const HeatPoint last = followHeat(parameters, {duty}, {20, 20}, 600).back();
  expect(near(6 * (last.oil - last.ambient), last.copper + last.other, 0.02),
         "heat out differs from heat in");
  expect(near(5 * (last.winding - last.oil), last.copper, 0.02), "the winding is not in balance");
}

void theSameSeedGivesTheSameRun() {
  const auto end = [](unsigned seed) {
    Actuator actuator(Parameters{}, seed);
    actuator.setTurbulence(100);
    actuator.command(0.1);
    actuator.run(1);
    return actuator.plant.state.angle;
  };
  expect(end(5) == end(5) && end(5) != end(6), "seeds do not control the run");
}
}  // namespace

int main() {
  const std::pair<const char*, void (*)()> tests[] = {
      {"oilStiffnessMatchesItsVolume", oilStiffnessMatchesItsVolume},
      {"noOilIsLostOrMade", noOilIsLostOrMade},
      {"leakedOilLeavesTheLane", leakedOilLeavesTheLane},
      {"surfaceBouncesAtTheComputedFrequency", surfaceBouncesAtTheComputedFrequency},
      {"leverageIsTheSlopeOfTheRod", leverageIsTheSlopeOfTheRod},
      {"energyBalances", energyBalances},
      {"topSpeedAndStallMatchTheirFormulas", topSpeedAndStallMatchTheirFormulas},
      {"halvingTheTimeStepChangesNothing", halvingTheTimeStepChangesNothing},
      {"lanesShareTheLoad", lanesShareTheLoad},
      {"everyDangerousFaultIsCaught", everyDangerousFaultIsCaught},
      {"theBrokenSensorIsTheOneDropped", theBrokenSensorIsTheOneDropped},
      {"aPassiveLaneOnlyDrags", aPassiveLaneOnlyDrags},
      {"chambersNeverRunDry", chambersNeverRunDry},
      {"slowHeatModelMatchesItsSteadyState", slowHeatModelMatchesItsSteadyState},
      {"theSameSeedGivesTheSameRun", theSameSeedGivesTheSameRun}};
  std::ofstream summary("results/tests_engine.txt");
  int passed = 0;
  for (const auto& [name, test] : tests) {
    const auto began = std::chrono::steady_clock::now();
    std::string message;
    try {
      test();
    } catch (const std::exception& caught) {
      message = caught.what();
    }
    passed += message.empty();
    char line[400];
    std::snprintf(line, sizeof line, "%-40s %s  (%.1f s) %s", name,
                  message.empty() ? "PASS" : "FAIL",
                  std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count(),
                  message.c_str());
    std::printf("%s\n", line);
    summary << line << '\n';
  }
  std::printf("%d of %zu tests passed\n", passed, std::size(tests));
  return passed != int(std::size(tests));
}
