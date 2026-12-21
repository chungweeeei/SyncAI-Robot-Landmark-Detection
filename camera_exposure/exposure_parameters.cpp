#include "syncai_landmark_detection/camera_exposure/exposure_parameters.hpp"

#include <cstdint>
#include <vector>

#include "syncai_landmark_detection/node_utils.hpp"

namespace syncai_landmark_detection
{
namespace camera_exposure
{

ExposureParams declareExposurePolicyParameters(
  const rclcpp::Node::SharedPtr & node, const std::string & prefix)
{
  // Every name sits under the plugin's own, as `<prefix>.exposure.<key>`. Each is declared with
  // ExposureParams' default (where the reason for each value is kept) and read in one line.
  const auto declare = [&](const std::string & key, const rclcpp::ParameterValue & value) {
    const std::string full_name = prefix + ".exposure." + key;
    declare_parameter_if_not_declared(node, full_name, value);
    return node->get_parameter(full_name);
  };
  const auto integer = [&](const std::string & key, int value) {
    return static_cast<int>(declare(key, rclcpp::ParameterValue(value)).as_int());
  };
  const auto number = [&](const std::string & key, double value) {
    return declare(key, rclcpp::ParameterValue(value)).as_double();
  };

  const ExposureParams defaults;
  ExposureParams params;
  // Copied first: as_integer_array() refers into the Parameter declare() returns,
  // which C++17 destroys before a range-for over it starts, and a ladder read
  // that way began with the allocator's bookkeeping (16600, or a negative rung
  // that kept the node from starting).
  const std::vector<int64_t> default_ladder(defaults.ladder_us.begin(), defaults.ladder_us.end());
  const std::vector<int64_t> ladder_us =
    declare("ladder_us", rclcpp::ParameterValue(default_ladder)).as_integer_array();
  params.ladder_us.clear();
  for (const int64_t us : ladder_us) {
    params.ladder_us.push_back(static_cast<int>(us));
  }
  params.min_us = integer("min_us", defaults.min_us);
  params.max_us = integer("max_us", defaults.max_us);
  params.settle_frames = integer("settle_frames", defaults.settle_frames);
  params.miss_frames = integer("miss_frames", defaults.miss_frames);
  params.lost_frames = integer("lost_frames", defaults.lost_frames);
  params.target_p95 = number("target_p95", defaults.target_p95);
  params.lock_p95_min = number("lock_p95_min", defaults.lock_p95_min);
  params.lock_p95_max = number("lock_p95_max", defaults.lock_p95_max);
  params.lock_max_saturated = number("lock_max_saturated", defaults.lock_max_saturated);
  params.unlock_max_saturated = number("unlock_max_saturated", defaults.unlock_max_saturated);
  params.unlock_p95_min = number("unlock_p95_min", defaults.unlock_p95_min);
  params.unlock_frames = integer("unlock_frames", defaults.unlock_frames);
  params.max_step = number("max_step", defaults.max_step);
  return params;
}

}  // namespace camera_exposure
}  // namespace syncai_landmark_detection
