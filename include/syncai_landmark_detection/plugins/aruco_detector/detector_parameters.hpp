#ifndef SYNCAI_LANDMARK_DETECTION__PLUGINS__ARUCO_DETECTOR__DETECTOR_PARAMETERS_HPP_
#define SYNCAI_LANDMARK_DETECTION__PLUGINS__ARUCO_DETECTOR__DETECTOR_PARAMETERS_HPP_

// The cv::aruco detector parameters the ArUco plugin searches with. ROS-free
// (OpenCV only), so test/test_detector_parameters.cpp covers them on synthetic
// prints of the dock's marker without a node.

#include <opencv2/aruco.hpp>

#include <string>

namespace syncai_landmark_detection
{
namespace aruco
{

/**
 * @brief Why adaptive threshold windows cannot be used, or an empty string
 * when they can.
 *
 * The limits are cv::aruco's own assertions (min >= 3, max >= min,
 * step > 0). Checked when the plugin starts: cv::aruco checks them only in
 * detectMarkers, where a failure would throw out of every frame at the dock.
 * An even window passes: OpenCV 4.5.4 found the dock's print with 4-54 px.
 */
std::string validateThresholdWindow(int min_px, int max_px, int step_px);

/**
 * @brief The parameters every cv::aruco::detectMarkers call of the plugin
 * uses. The windows are not checked here: the caller checks them once with
 * validateThresholdWindow(), at start.
 *
 * @param corner_refine_win_px cornerSubPix's half window.
 * @param threshold_win_min_px The adaptive threshold's smallest window.
 * @param threshold_win_max_px Its largest window: wider than the marker's
 * black border (a side / 8) at the nearest the marker is seen from.
 * @param threshold_win_step_px The step from one window to the next.
 * @param inverted Also try every candidate with black and white swapped.
 */
cv::Ptr<cv::aruco::DetectorParameters> detectorParameters(
  int corner_refine_win_px, int threshold_win_min_px, int threshold_win_max_px,
  int threshold_win_step_px, bool inverted);

}  // namespace aruco
}  // namespace syncai_landmark_detection

#endif  // SYNCAI_LANDMARK_DETECTION__PLUGINS__ARUCO_DETECTOR__DETECTOR_PARAMETERS_HPP_
