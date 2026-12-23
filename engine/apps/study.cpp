// Runs the published studies and writes results/<name>.json. Usage: study [name]
#include <algorithm>
#include <atomic>
#include <cstdio>
#include <fstream>
#include <functional>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "eha/heat.hpp"
#include "eha/measure.hpp"

using namespace eha;

namespace {

void inParallel(int count, const std::function<void(int)>& job) {
  std::atomic<int> next{0};
  const auto work = [&] {
    for (int i; (i = next++) < count;) {
      job(i);
    }
  };
  std::vector<std::thread> threads;
  for (unsigned i = 1; i < std::max(1u, std::thread::hardware_concurrency()); ++i) {
    threads.emplace_back(work);
  }
  work();
  for (auto& thread : threads) {
    thread.join();
  }
}

class Row {
 public:
  Row& add(const char* key, double value) { return raw(key, number(value)); }
  Row& add(const char* key, const char* value) {
    return raw(key, "\"" + std::string(value) + "\"");
  }
  Row& add(const char* key, const std::vector<double>& values) {
    std::string out = "[";
    for (size_t i = 0; i < values.size(); ++i) {
      out += (i ? ", " : "") + number(values[i]);
    }
    return raw(key, out + "]");
  }
  std::string text() const { return "{" + out_ + "}"; }

 private:
  static std::string number(double value) {
    std::ostringstream out;
    out.precision(7);
    out << value;
    return out.str();
  }
  Row& raw(const char* key, const std::string& value) {
    out_ += (out_.empty() ? "\"" : ", \"") + std::string(key) + "\": " + value;
    return *this;
  }
  std::string out_;
};

std::string list(const std::vector<Row>& rows) {
  std::string out = "[\n";
  for (size_t i = 0; i < rows.size(); ++i) {
    out += "  " + rows[i].text() + (i + 1 < rows.size() ? ",\n" : "\n");
  }
  return out + "]\n";
}

std::vector<Row> compute(int count, const std::function<Row(int)>& row) {
  std::vector<Row> rows(static_cast<size_t>(count));
  inParallel(count, [&](int i) { rows[size_t(i)] = row(i); });
  return rows;
}

double percentile(std::vector<double> values, double share) {
  if (values.empty()) {
    return 0;
  }
  std::sort(values.begin(), values.end());
  return values[size_t(std::lround(share * double(values.size() - 1)))];
}

// Conditions that a drawn actuator works in: sensor errors, wear, temperature, load and what it is
// asked to do.
struct Draw {
  Parameters parameters;
  double offsets[kLanes][2], pressure_offsets[kLanes], wear[kLanes], load, turbulence, middle,
      amplitude, frequency, start;
  unsigned seed;

  Draw(const Parameters& base, unsigned number) : parameters(base), seed(number) {
    std::mt19937 random(number);
    const auto between = [&](double low, double high) {
      return std::uniform_real_distribution<double>(low, high)(random);
    };
    for (int k = 0; k < kLanes; ++k) {
      for (double& offset : offsets[k]) {
        offset = between(-1e-4, 1e-4);
      }
      pressure_offsets[k] = between(-1.5e5, 1.5e5);
      wear[k] = between(0, 3e-13);
    }
    parameters.oil_temperature = between(-20, 90);
    parameters.entrained_air = between(0.002, 0.01);
    parameters.dynamic_pressure = between(2000, 20000);
    parameters.mount_stiffness = between(4e7, 6e7);
    parameters.seal_friction = between(100, 400);
    load = between(-1000, 1000);
    turbulence = between(0, 200);
    middle = radians(between(-8, 8));
    amplitude = radians(between(2, 10));
    frequency = between(0.2, 0.8);
    start = between(1.5, 3);
  }
  Actuator build() const {
    Actuator actuator(parameters, seed);
    for (int k = 0; k < kLanes; ++k) {
      actuator.setSensorOffset(k, offsets[k][0], offsets[k][1]);
      actuator.setPressureOffset(k, pressure_offsets[k]);
      actuator.setWear(k, wear[k]);
    }
    actuator.load = load;
    actuator.setTurbulence(turbulence);
    return actuator;
  }
  void steer(Actuator& actuator) const {
    actuator.command(middle + amplitude * std::sin(2 * kPi * frequency * actuator.time()));
  }
};

double largestSteadyGain(Parameters parameters, int lanes) {
  parameters.seal_friction = 20;  // little friction, so that nothing hides a growing oscillation
  parameters.position_noise = parameters.pressure_noise = parameters.speed_noise =
      parameters.current_noise = 0;
  const auto rings = [&](double gain) {
    parameters.position_gain = gain;
    for (const double celsius : {0.0, 80.0}) {
      parameters.oil_temperature = celsius;
      Actuator actuator(parameters, 1);
      if (lanes == 1) {
        actuator.startWithout(1);
      }
      actuator.load = 1500;
      actuator.run(1);
      actuator.load = 0;
      actuator.run(1);
      double high = -1;
      double low = 1;
      for (int i = 0; i < 4000; ++i) {
        actuator.step();
        high = std::max(high, actuator.plant.state.angle);
        low = std::min(low, actuator.plant.state.angle);
      }
      if (high - low > radians(0.02)) {
        return true;
      }
    }
    return false;
  };
  double low = 10;
  double high = 800;
  for (int i = 0; i < 10; ++i) {
    const double middle = std::sqrt(low * high);
    (rings(middle) ? high : low) = middle;
  }
  return low;
}

std::string gain() {
  const std::vector<double> feedbacks{0, 0.5e-5, 1e-5, 1.5e-5, 2e-5, 3e-5, 4e-5};
  return list(compute(int(feedbacks.size()), [&](int i) {
    Parameters parameters;
    parameters.pressure_feedback = feedbacks[size_t(i)];
    Row row;
    row.add("feedback", parameters.pressure_feedback)
        .add("two", largestSteadyGain(parameters, 2))
        .add("one", largestSteadyGain(parameters, 1));
    parameters.seal_friction = 50;
    Actuator actuator(parameters, 1);
    actuator.run(0.5);
    return row.add("stiffness", stiffnessAt(actuator, 400, 4));
  }));
}

std::string column() {
  const std::vector<double> boosts{0.3e6, 0.5e6, 0.75e6, 1e6, 1.5e6, 2e6, 3e6};
  const std::vector<double> airs{0.002, 0.005, 0.02};
  return list(compute(int(boosts.size() * airs.size()), [&](int i) {
    Parameters parameters;
    parameters.boost = boosts[size_t(i) % boosts.size()];
    parameters.entrained_air = airs[size_t(i) / boosts.size()];
    const OilColumn found = oilColumn(parameters, 0, 0);
    return Row()
        .add("boost", parameters.boost)
        .add("air", parameters.entrained_air)
        .add("simulated", found.simulated)
        .add("computed", found.computed);
  }));
}

std::string response() {
  const std::vector<double> frequencies{1, 2, 3, 4, 6, 8, 10, 12, 16, 20, 25, 30, 40};
  const char* kinds[] = {"both", "one", "locked"};
  return list(compute(int(frequencies.size()) * 6, [&](int i) {
    const double frequency = frequencies[size_t(i) % frequencies.size()];
    const int kind = i / int(frequencies.size()) % 3;
    const bool wide = i >= 3 * int(frequencies.size());
    Parameters parameters;
    if (kind == 2) {
      parameters.bypass_area = 0;
      parameters.monitor = false;  // the lane is off but its bypass valve did not open
    }
    Actuator actuator(parameters, 1);
    if (kind) {
      actuator.startWithout(1);
    }
    actuator.run(0.5);
    const Response found = followSine(actuator, radians(wide ? 2 : 0.5), frequency);
    Row row;
    row.add("lanes", kinds[kind])
        .add("amplitude", wide ? 2 : 0.5)
        .add("frequency", frequency)
        .add("gain", found.gain)
        .add("phase", degrees(found.phase));
    if (kind == 2) {
      parameters.monitor = true;
      Actuator watched(parameters, 1);
      watched.startWithout(1);
      watched.run(0.5);
      followSine(watched, radians(wide ? 2 : 0.5), frequency);
      row.add("good_lane_lost", !watched.controller(0).healthy());
    }
    return row;
  }));
}

std::string stiffness() {
  const std::vector<double> frequencies{0.5, 1, 2, 4, 8, 12, 16, 24, 32, 40, 50};
  return list(compute(int(frequencies.size()) * 2, [&](int i) {
    const bool single = i >= int(frequencies.size());
    Actuator actuator(Parameters{}, 1);
    if (single) {
      actuator.startWithout(1);
    }
    actuator.run(0.5);
    const double frequency = frequencies[size_t(i) % frequencies.size()];
    return Row()
        .add("lanes", single ? 1 : 2)
        .add("frequency", frequency)
        .add("stiffness", stiffnessAt(actuator, 400, frequency));
  }));
}

std::string fight() {
  constexpr int kDraws = 500;
  return list(compute(kDraws, [&](int i) {
    Row row;
    for (const bool equalize : {false, true}) {
      Parameters base;
      base.equalize = equalize;
      const Draw draw(base, unsigned(1000 + i));
      Actuator actuator = draw.build();
      actuator.command(draw.middle);
      actuator.run(4);
      double sum = 0;
      for (int k = 0; k < 1000; ++k) {
        actuator.run(0.001);
        sum += actuator.forceFight();
      }
      double peak = 0;
      const double from = actuator.time();
      while (actuator.time() < from + 5) {
        draw.steer(actuator);
        actuator.run(0.001);
        peak = std::max(peak, std::fabs(actuator.forceFight()));
      }
      row.add(equalize ? "equalized" : "alone", std::fabs(sum / 1000))
          .add(equalize ? "equalized_moving" : "alone_moving", peak);
      if (equalize) {
        row.add("trim", actuator.controller(0).trim())
            .add("trips", !actuator.controller(0).healthy() + !actuator.controller(1).healthy());
      }
    }
    return row;
  }));
}

struct FaultOutcome {
  double worst, seconds;
  bool noticed, other_lane_lost;
};

FaultOutcome breakLane(const Draw& draw, Fault fault, double watched) {
  Actuator broken = draw.build();
  Actuator whole = draw.build();
  FaultOutcome out{0, 0, false, false};
  const auto together = [&](double until) {
    while (broken.time() < until) {
      draw.steer(broken);
      draw.steer(whole);
      broken.run(0.001);
      whole.run(0.001);
      out.worst =
          std::max(out.worst, std::fabs(broken.plant.state.angle - whole.plant.state.angle));
    }
  };
  together(draw.start);
  out.worst = 0;
  broken.inject(0, fault);
  together(draw.start + watched);
  const LaneController& lane = broken.controller(0);
  out.noticed = !lane.healthy() || lane.lostSensor() == 0;
  out.seconds = lane.healthy() ? 0 : broken.tripTime(0) - draw.start;
  out.other_lane_lost = !broken.controller(1).healthy();
  return out;
}

std::string faults() {
  constexpr int kDraws = 60;
  std::vector<Row> rows;
  for (int number = 1; number < kFaults; ++number) {
    const Fault fault = Fault(number);
    const double watched = fault == Fault::oil_loss ? 20 : 3;
    Row row;
    row.add("fault", name(fault)).add("draws", kDraws);
    for (const bool monitor : {true, false}) {
      std::vector<FaultOutcome> found(kDraws);
      inParallel(kDraws, [&](int i) {
        Parameters base;
        base.monitor = monitor;
        found[size_t(i)] = breakLane(Draw(base, unsigned(5000 + i)), fault, watched);
      });
      std::vector<double> worst;
      std::vector<double> seconds;
      int noticed = 0;
      int tripped = 0;
      int other = 0;
      for (const FaultOutcome& outcome : found) {
        worst.push_back(degrees(outcome.worst));
        noticed += outcome.noticed;
        other += outcome.other_lane_lost;
        if (outcome.seconds > 0) {
          seconds.push_back(outcome.seconds);
          ++tripped;
        }
      }
      const std::string tag = monitor ? "" : "_unwatched";
      row.add(("median" + tag).c_str(), percentile(worst, 0.5))
          .add(("worst" + tag).c_str(), percentile(worst, 1));
      if (monitor) {
        row.add("noticed", noticed)
            .add("tripped", tripped)
            .add("other_lost", other)
            .add("seconds", percentile(seconds, 0.5))
            .add("slowest", percentile(seconds, 1));
      }
    }
    rows.push_back(row);
  }
  return list(rows);
}

std::string alarms() {
  constexpr int kDraws = 300;
  constexpr double kSeconds = 60;
  std::vector<int> tripped(kDraws);
  inParallel(kDraws, [&](int i) {
    const Draw draw(Parameters{}, unsigned(20000 + i));
    Actuator actuator = draw.build();
    while (actuator.time() < kSeconds) {
      draw.steer(actuator);
      actuator.run(0.001);
    }
    tripped[size_t(i)] = !actuator.controller(0).healthy() || !actuator.controller(1).healthy() ||
                         actuator.controller(0).lostSensor() >= 0 ||
                         actuator.controller(1).lostSensor() >= 0;
  });
  int count = 0;
  for (const int was_tripped : tripped) {
    count += was_tripped;
  }
  return list(
      {Row().add("draws", kDraws).add("minutes", kSeconds / 60).add("false_alarms", count)});
}

// One runaway while the surface moves, with the monitor and without.
std::string runaway() {
  std::vector<Row> rows;
  for (const bool monitor : {true, false}) {
    Parameters parameters;
    parameters.monitor = monitor;
    Actuator actuator(parameters, 3);
    actuator.load = 300;
    std::vector<double> time;
    std::vector<double> angle;
    std::vector<double> wanted;
    std::vector<double> force_a;
    std::vector<double> force_b;
    while (actuator.time() < 3.5) {
      actuator.command(radians(8) * std::sin(2 * kPi * 0.5 * actuator.time()));
      if (std::fabs(actuator.time() - 2) < 1e-6) {
        actuator.inject(0, Fault::runaway);
      }
      if (actuator.time() > 1.499) {
        time.push_back(actuator.time() - 2);
        angle.push_back(degrees(actuator.plant.state.angle));
        wanted.push_back(degrees(actuator.commanded()));
        force_a.push_back(actuator.plant.rodForce(0) / 1000);
        force_b.push_back(actuator.plant.rodForce(1) / 1000);
      }
      actuator.run(0.005);
    }
    rows.push_back(Row()
                       .add("monitor", monitor)
                       .add("trip", actuator.tripTime(0) - 2)
                       .add("time", time)
                       .add("wanted", wanted)
                       .add("angle", angle)
                       .add("force_a", force_a)
                       .add("force_b", force_b));
  }
  return list(rows);
}

const std::vector<Duty>& flightPlan(int lanes) {
  static std::vector<Duty> plans[3];
  std::vector<Duty>& plan = plans[lanes];
  if (plan.empty()) {
    plan = {{600, 40, 500, 0, 5, radians(10), 0.05, 2},      // taxi on a hot day
            {1200, 5, 12000, 400, 80, radians(4), 0.2, 2},   // climb
            {3600, -40, 9000, 300, 30, radians(1), 0.1, 2},  // cruise
            {1200, 0, 12000, 400, 120, radians(4), 0.3, 2},  // descent
            {600, 30, 6000, 500, 250, radians(8), 0.5, 2},   // approach in rough air
            {600, 40, 500, 0, 5, radians(10), 0.05, 2}};     // taxi
    for (size_t i = 2; i < plan.size(); ++i) {
      plan[i].lanes = lanes;
    }
  }
  return plan;
}

std::string flight() {
  return list(compute(2, [&](int i) {
    const int lanes = 2 - i;
    Row row;
    std::vector<double> time;
    std::vector<double> winding;
    std::vector<double> oil;
    std::vector<double> ambient;
    for (const HeatPoint& point : followHeat(Parameters{}, flightPlan(lanes), {40, 40}, 60)) {
      time.push_back(point.time / 60);
      winding.push_back(point.winding);
      oil.push_back(point.oil);
      ambient.push_back(point.ambient);
    }
    return row.add("lanes", lanes)
        .add("time", time)
        .add("winding", winding)
        .add("oil", oil)
        .add("ambient", ambient);
  }));
}

// How long one lane can hold a steady moment before its winding reaches its limit.
std::string hold() {
  const std::vector<double> moments{500, 1000, 1500, 2000, 2500, 3000, 3500};
  return list(compute(int(moments.size()) * 2, [&](int i) {
    const double moment = moments[size_t(i) % moments.size()];
    const int lanes = i < int(moments.size()) ? 2 : 1;
    const Duty duty{4 * 3600, 40, 0, moment, 0, 0, 1, lanes};
    double reached = -1;
    double hottest = 0;
    for (const HeatPoint& point : followHeat(Parameters{}, {duty}, {60, 60}, 5)) {
      hottest = std::max(hottest, point.winding);
      if (point.winding >= kWindingLimit) {
        reached = point.time;
        break;
      }
    }
    return Row()
        .add("lanes", lanes)
        .add("moment", moment)
        .add("seconds", reached)
        .add("hottest", hottest);
  }));
}
}  // namespace

int main(int argc, char** argv) {
  const std::pair<const char*, std::string (*)()> studies[] = {
      {"gain", gain},     {"column", column}, {"response", response}, {"stiffness", stiffness},
      {"fight", fight},   {"faults", faults}, {"alarms", alarms},     {"runaway", runaway},
      {"flight", flight}, {"hold", hold}};
  bool ran = false;
  for (const auto& [name, study] : studies) {
    if (argc > 1 && std::string(argv[1]) != name) {
      continue;
    }
    std::printf("%s\n", name);
    std::fflush(stdout);
    std::ofstream(std::string("results/") + name + ".json") << study();
    ran = true;
  }
  if (!ran) {
    return std::fprintf(
               stderr,
               "studies: gain column response stiffness fight faults alarms runaway flight hold\n"),
           1;
  }
}
