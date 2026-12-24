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
  // Every name sits under the plugin's own, as `<prefix>.exposure.<key>`, with ExposureParams'
  // default (where the reason for each value is kept).
  const auto param = [&](const std::string & key, const auto & value) {
    return declare_and_get_parameter(node, prefix + ".exposure." + key, value);
  };

  const ExposureParams defaults;
  ExposureParams params;
  const std::vector<int64_t> ladder_us =
    param("ladder_us", std::vector<int64_t>(defaults.ladder_us.begin(), defaults.ladder_us.end()));
  params.ladder_us.assign(ladder_us.begin(), ladder_us.end());
  params.min_us = param("min_us", defaults.min_us);
  params.max_us = param("max_us", defaults.max_us);
  params.settle_frames = param("settle_frames", defaults.settle_frames);
  params.miss_frames = param("miss_frames", defaults.miss_frames);
  params.lost_frames = param("lost_frames", defaults.lost_frames);
  params.target_p95 = param("target_p95", defaults.target_p95);
  params.lock_p95_min = param("lock_p95_min", defaults.lock_p95_min);
  params.lock_p95_max = param("lock_p95_max", defaults.lock_p95_max);
  params.lock_max_saturated = param("lock_max_saturated", defaults.lock_max_saturated);
  params.unlock_max_saturated = param("unlock_max_saturated", defaults.unlock_max_saturated);
  params.unlock_p95_min = param("unlock_p95_min", defaults.unlock_p95_min);
  params.unlock_frames = param("unlock_frames", defaults.unlock_frames);
  params.max_step = param("max_step", defaults.max_step);
  return params;
}

}  // namespace camera_exposure
}  // namespace syncai_landmark_detection
