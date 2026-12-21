#include "syncai_landmark_detection/plugins/aruco_detector/detector_parameters.hpp"

#include <stdexcept>

namespace syncai_landmark_detection
{
namespace aruco
{

std::string validateThresholdWindow(int min_px, int max_px, int step_px)
{
  if (min_px < 3) {
    return "the smallest adaptive threshold window is " + std::to_string(min_px) +
           " px; cv::aruco takes 3 px or more";
  }
  if (max_px < min_px) {
    return "the largest adaptive threshold window (" + std::to_string(max_px) +
           " px) is smaller than the smallest (" + std::to_string(min_px) + " px)";
  }
  if (step_px <= 0) {
    return "the adaptive threshold window step is " + std::to_string(step_px) +
           " px; it must be > 0";
  }
  return "";
}

cv::Ptr<cv::aruco::DetectorParameters> detectorParameters(
  int corner_refine_win_px, int threshold_win_min_px, int threshold_win_max_px,
  int threshold_win_step_px, bool inverted)
{
  const std::string window_error =
    validateThresholdWindow(threshold_win_min_px, threshold_win_max_px, threshold_win_step_px);
  if (!window_error.empty()) {
    throw std::invalid_argument(window_error);
  }

  auto parameters = cv::aruco::DetectorParameters::create();
  // Sub-pixel corners: the pose (Rz above all, and Y with it) is set by
  // corner precision; unrefined, a 10 cm marker at 1 m picks the mirrored
  // solution (charger-main).
  parameters->cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
  parameters->cornerRefinementWinSize = corner_refine_win_px;
  // The dock print has a white rim ~4 px outside the marker at 1 m; at the
  // default 0.05 the rim and the marker count as one and only the rim, which
  // never decodes, is kept (charger, 2026-09-29).
  parameters->minMarkerDistanceRate = 0.01;
  // A window that fits inside the marker's black border sees only black, and
  // the border's middle thresholds as background: the outline breaks and the
  // marker is lost (the dock's from ~205 px with OpenCV's 3-23 px).
  parameters->adaptiveThreshWinSizeMin = threshold_win_min_px;
  parameters->adaptiveThreshWinSizeMax = threshold_win_max_px;
  parameters->adaptiveThreshWinSizeStep = threshold_win_step_px;
  parameters->detectInvertedMarker = inverted;
  return parameters;
}

}  // namespace aruco
}  // namespace syncai_landmark_detection
