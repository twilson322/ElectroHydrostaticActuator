// The whole actuator: the plant, both lanes' computers with their sensors, and the faults that can
// be put into them.
#pragma once
#include <random>

#include "eha/lane_controller.hpp"
#include "eha/plant.hpp"

namespace eha {

enum class Fault {
  none,
  drive_loss,
  runaway,
  seized_pump,
  seal_leak,
  oil_loss,
  stuck_sensor,
  jumping_sensor,
  drifting_sensor
};
constexpr int kFaults = 9;
const char* name(Fault fault);
const char* name(Finding finding);

class Actuator {
 public:
  Actuator(const Parameters& parameters, unsigned seed);

  void command(double angle) { commanded_ = angle; }
  void inject(int lane, Fault fault) { faults_[lane] = {fault, time_}; }
  void bypass(int lane) { controllers_[lane].trip(Finding::by_hand); }
  void setEqualizing(bool on) {
    for (LaneController& lane : controllers_) {
      lane.setEqualizing(on);
    }
  }
  void setSensorOffset(int lane, double first, double second) { offsets_[lane] = {first, second}; }
  void setPressureOffset(int lane, double difference) { pressure_offset_[lane] = difference; }
  // Extra leakage of a worn piston seal.
  void setWear(int lane, double leak) { wear_[lane] = leak; }
  void setTurbulence(double moment) { turbulence_ = moment; }
  // Runs without a lane from the start, as if it had failed and moved to bypass.
  void startWithout(int lane);

  void step();  // one period of the current loop
  static constexpr double kPeriod = 5e-5;
  void run(double seconds) {
    for (long left = std::lround(seconds / kPeriod); left > 0; --left) {
      step();
    }
  }

  double time() const { return time_; }
  double commanded() const { return commanded_; }
  double tripTime(int lane) const { return trip_time_[lane]; }
  double lowestChamber() const { return lowest_chamber_; }
  void forgetLowestChamber() { lowest_chamber_ = 1e12; }
  const LaneController& controller(int lane) const { return controllers_[lane]; }
  // Half the difference between the rod forces: what the lanes spend on each other.
  double forceFight() const { return 0.5 * (plant.rodForce(0) - plant.rodForce(1)); }

  Plant plant;
  double load = 0;  // steady outside moment

 private:
  struct ActiveFault {
    Fault fault = Fault::none;
    double since = 0;
  };
  LaneReadings read(int lane);
  void applyFault(int lane);
  void moveBypass(int lane);

  Parameters parameters_;
  std::array<LaneController, kLanes> controllers_;
  std::array<ActiveFault, kLanes> faults_;
  std::array<std::array<double, 2>, kLanes> offsets_{};
  std::array<double, kLanes> frozen_{}, wear_{}, pressure_offset_{}, trip_time_;
  std::array<Broadcast, kLanes> messages_;
  std::mt19937 random_;
  std::normal_distribution<double> normal_;
  long periods_ = 0;
  double time_ = 0, commanded_ = 0, smooth_target_ = 0, turbulence_ = 0, gust_ = 0,
         lowest_chamber_ = 1e12;
};

}  // namespace eha
