#pragma once
#include <cmath>
#include <stdexcept>
#include <string>

struct JointConfig
{
  std::string name;
  int id;
  int reference_position;
  int direction;
  double units_per_degree;
  double min_deg;
  double max_deg;
};

inline void  validateJointConfig(const JointConfig &config)
{  if(config.name.empty() || config.id<1 || config.id>6){
     throw std::invalid_argument("Invalid joint name or servo ID");
     }
  if (config.reference_position < 500 || config.reference_position > 2500) {
    throw std::invalid_argument("Reference position must be 500..2500");
  }
  if (config.direction != 1 && config.direction != -1) {
    throw std::invalid_argument("Direction must be 1 or -1");
  }
  if (!std::isfinite(config.units_per_degree) || config.units_per_degree <= 0.0 ||
      !std::isfinite(config.min_deg) || !std::isfinite(config.max_deg) ||
      config.min_deg > config.max_deg) {
    throw std::invalid_argument("Invalid angle scale or limits");
  }
}


inline int angleToPosition(const JointConfig &config, double angle_deg)
{
  if (!std::isfinite(angle_deg) ||
      angle_deg < config.min_deg || angle_deg > config.max_deg) {
    throw std::invalid_argument("Angle is outside configured limits");
  }

  const double raw = config.reference_position +
    config.direction * config.units_per_degree * angle_deg;

  if (!std::isfinite(raw) || raw < 500.0 || raw > 2500.0) {
    throw std::invalid_argument("Converted position is outside 500..2500");
  }
  return static_cast<int>(std::lround(raw));
}

