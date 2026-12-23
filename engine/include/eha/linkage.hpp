// The rod turns the surface through a horn, so its leverage changes with the angle.
#pragma once
#include "eha/parameters.hpp"

namespace eha {

struct Linkage {
  double extension, leverage;
};

inline Linkage linkage(const Parameters& parameters, double angle) {
  const double along = parameters.rod_length + parameters.horn * std::sin(angle);
  const double across = parameters.horn * (std::cos(angle) - 1);
  const double length = std::hypot(along, across);
  return {length - parameters.rod_length,
          parameters.horn * (along * std::cos(angle) - across * std::sin(angle)) / length};
}

// The angle at a rod extension, by Newton's method.
inline double angleAt(const Parameters& parameters, double extension) {
  double angle = std::asin(std::fmax(-0.99, std::fmin(0.99, extension / parameters.horn)));
  for (int i = 0; i < 4; ++i) {
    const Linkage now = linkage(parameters, angle);
    angle -= (now.extension - extension) / now.leverage;
  }
  return angle;
}

}  // namespace eha
