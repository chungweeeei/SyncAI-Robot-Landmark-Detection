// The parameters the ArUco plugin hands cv::aruco, and synthetic prints of the
// dock's marker found with them at every size the approach sees.
//
// The 3-23 px windows' miss (what made the 3-53 px windows) is not here: an
// evenly lit synthetic print is found with either. The real frames are not
// evenly lit (the 2026-12-21 bag: the marker's white cells near 50 / 255, its
// rim near 100), and that bag is where the miss is reproduced.

#include <gtest/gtest.h>
#include <opencv2/aruco.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <stdexcept>
#include <string>
#include <vector>

#include "syncai_landmark_detection/plugins/aruco_detector/detector_parameters.hpp"

namespace aruco = syncai_landmark_detection::aruco;

namespace
{

// The dock's print: DICT_6X6_250 id 42.
constexpr int kMarkerId = 42;
// Its side at the approach's final pose on g23_119: 0.088 m at ~0.235 m from
// the camera, fx ~708.
constexpr int kFinalPoseSidePx = 265;

// Grey levels of the print's white and of the black panel around it.
struct Lighting
{
  int white;
  int black;
};
// The 2026-12-21 bag at the locked 16600 us: the rim near 100, the panel near 15.
constexpr Lighting kDim{110, 12};
// The exposure search's darker rungs.
constexpr Lighting kDark{50, 6};
// A lit room.
constexpr Lighting kLit{200, 30};

cv::Ptr<cv::aruco::Dictionary> dockDictionary()
{
  return cv::aruco::getPredefinedDictionary(cv::aruco::DICT_6X6_250);
}

// A 1280x720 frame of the dock's print centred on `centre`: the marker, a
// white rim an eighth of its side wide (as in the 2026-12-21 frames), on the
// black panel, slightly blurred like a real lens.
cv::Mat dockFrame(int side_px, const cv::Point & centre, const Lighting & light)
{
  cv::Mat marker;
  cv::aruco::drawMarker(dockDictionary(), kMarkerId, side_px, marker, 1);
  const int rim = side_px / 8;
  const int print_side = side_px + 2 * rim;
  cv::Mat frame(720, 1280, CV_8UC1, cv::Scalar(light.black));
  const cv::Rect print(
    centre.x - print_side / 2, centre.y - print_side / 2, print_side, print_side);
  frame(print).setTo(cv::Scalar(light.white));
  // drawMarker's 0 / 255 become the lighting's black / white.
  cv::Mat lit;
  marker.convertTo(lit, CV_8UC1, (light.white - light.black) / 255.0, light.black);
  lit.copyTo(frame(cv::Rect(print.x + rim, print.y + rim, side_px, side_px)));
  cv::GaussianBlur(frame, frame, cv::Size(3, 3), 0.8);
  return frame;
}

bool findsDockMarker(
  const cv::Mat & frame, const cv::Ptr<cv::aruco::DetectorParameters> & parameters)
{
  std::vector<std::vector<cv::Point2f>> corners;
  std::vector<int> ids;
  cv::aruco::detectMarkers(frame, dockDictionary(), corners, ids, parameters);
  return std::find(ids.begin(), ids.end(), kMarkerId) != ids.end();
}

// The params file's settings with the given windows.
cv::Ptr<cv::aruco::DetectorParameters> withWindows(int min_px, int max_px, int step_px)
{
  return aruco::detectorParameters(2, min_px, max_px, step_px, false);
}

}  // namespace

TEST(DetectorParameters, CarriesThePluginsSettings)
{
  const auto parameters = aruco::detectorParameters(2, 3, 53, 10, true);
  EXPECT_EQ(parameters->cornerRefinementMethod, cv::aruco::CORNER_REFINE_SUBPIX);
  EXPECT_EQ(parameters->cornerRefinementWinSize, 2);
  EXPECT_DOUBLE_EQ(parameters->minMarkerDistanceRate, 0.01);
  EXPECT_TRUE(parameters->detectInvertedMarker);
  EXPECT_EQ(parameters->adaptiveThreshWinSizeMin, 3);
  EXPECT_EQ(parameters->adaptiveThreshWinSizeMax, 53);
  EXPECT_EQ(parameters->adaptiveThreshWinSizeStep, 10);
}

TEST(DetectorParameters, RejectsWindowsOpenCvRefuses)
{
  EXPECT_EQ(aruco::validateThresholdWindow(3, 53, 10), "");
  EXPECT_EQ(aruco::validateThresholdWindow(3, 3, 1), "");
  EXPECT_NE(aruco::validateThresholdWindow(2, 53, 10), "");
  EXPECT_NE(aruco::validateThresholdWindow(33, 23, 10), "");
  EXPECT_NE(aruco::validateThresholdWindow(3, 53, 0), "");
  EXPECT_NE(aruco::validateThresholdWindow(3, 53, -10), "");
  // Refused before cv::aruco sees it: its own assert would throw out of the
  // image callback, once per frame, at the dock.
  EXPECT_THROW(aruco::detectorParameters(2, 2, 53, 10, false), std::invalid_argument);
}

TEST(DetectorParameters, FindsThePrintAtTheFinalPose)
{
  EXPECT_TRUE(
    findsDockMarker(dockFrame(kFinalPoseSidePx, {640, 360}, kDim), withWindows(3, 53, 10)));
}

TEST(DetectorParameters, TakesAnEvenWindow)
{
  // validateThresholdWindow lets an even window through, so cv::aruco must
  // take one (OpenCV 4.5.4 did, 2026-12-21).
  EXPECT_TRUE(
    findsDockMarker(dockFrame(kFinalPoseSidePx, {640, 360}, kDim), withWindows(4, 54, 10)));
}

TEST(DetectorParameters, FindsThePrintAtEverySizeOfTheApproach)
{
  // From the staging pose (~45 px) to past the final pose, in three lightings
  // and three places in the image: the wider windows must not cost the far,
  // small marker what they gain for the near one.
  const auto parameters = withWindows(3, 53, 10);
  const std::vector<cv::Point> centres{{640, 360}, {300, 360}, {980, 200}};
  std::string missed;
  for (const Lighting & light : {kDark, kDim, kLit}) {
    for (const cv::Point & centre : centres) {
      for (int side = 40; side <= 300; side += 4) {
        if (!findsDockMarker(dockFrame(side, centre, light), parameters)) {
          missed += " " + std::to_string(side) + " px at (" + std::to_string(centre.x) + ", " +
                    std::to_string(centre.y) + "), white " + std::to_string(light.white) + ";";
        }
      }
    }
  }
  EXPECT_TRUE(missed.empty()) << "not found:" << missed;
}
