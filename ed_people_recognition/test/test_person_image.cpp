#include "ed_people_recognition/person_image.h"

#include <ed/measurement.h>
#include <rgbd/image.h>

#include <gtest/gtest.h>

#include <set>
#include <utility>

using ed_people_recognition::boxMask;
using ed_people_recognition::personImageBox;
using ed_people_recognition::personMeasurement;

image_recognition_msgs::Recognition part(int x, int y, int width = 0, int height = 0)
{
    image_recognition_msgs::Recognition recognition;
    recognition.roi.x_offset = x;
    recognition.roi.y_offset = y;
    recognition.roi.width = width;
    recognition.roi.height = height;
    return recognition;
}

TEST(PersonImageBox, AroundAllKeypointsWithAMargin)
{
    cv::Rect box;
    ASSERT_TRUE(personImageBox({part(100, 50), part(180, 400), part(150, 200, 10, 10)}, 640, 480, 0.1, 8, box));
    EXPECT_EQ(cv::Rect(92, 15, 96, 420), box);  // 80 x 350 grown by max(8, 8) and 35 pixels
}

TEST(PersonImageBox, ClippedToTheImage)
{
    cv::Rect box;
    ASSERT_TRUE(personImageBox({part(5, 10), part(630, 470)}, 640, 480, 0.1, 8, box));
    EXPECT_EQ(cv::Rect(0, 0, 640, 480), box);
}

TEST(PersonImageBox, NoBodyPartsNoBox)
{
    cv::Rect box(1, 2, 3, 4);
    EXPECT_FALSE(personImageBox({}, 640, 480, 0.1, 8, box));
    EXPECT_EQ(cv::Rect(1, 2, 3, 4), box);  // unchanged
    EXPECT_FALSE(personImageBox({part(10, 10)}, 0, 0, 0.1, 8, box));
}

TEST(PersonImageBox, OutsideTheImageNoBox)
{
    cv::Rect box;
    EXPECT_FALSE(personImageBox({part(700, 500), part(720, 560)}, 640, 480, 0.1, 8, box));
}

TEST(PersonImageBox, OneKeypointGetsTheMinimumMarginAroundIt)
{
    cv::Rect box;
    ASSERT_TRUE(personImageBox({part(100, 100)}, 640, 480, 0.1, 8, box));
    EXPECT_EQ(cv::Rect(92, 92, 16, 16), box);
}

TEST(PersonImageBox, KeypointsPastTheRightAndBottomEdgeAreClipped)
{
    cv::Rect box;
    ASSERT_TRUE(personImageBox({part(600, 400), part(700, 520)}, 640, 480, 0.1, 8, box));
    EXPECT_EQ(cv::Rect(590, 388, 50, 92), box);
}

/** The full-resolution pixels a mask covers in an image of this width */
std::set<std::pair<int, int>> pixels(const ed::ImageMask& mask, int image_width)
{
    std::set<std::pair<int, int>> covered;
    for (ed::ImageMask::const_iterator it = mask.begin(image_width); it != mask.end(); ++it)
        covered.insert({it().x, it().y});
    return covered;
}

/** Whether every pixel of the box is covered, and every covered pixel is inside the image */
void expectCovers(const std::set<std::pair<int, int>>& covered, const cv::Rect& box, int width, int height)
{
    for (int y = box.y; y < box.y + box.height; ++y)
        for (int x = box.x; x < box.x + box.width; ++x)
            EXPECT_TRUE(covered.count({x, y})) << x << ", " << y;
    for (const auto& p : covered)
        EXPECT_TRUE(p.first >= 0 && p.first < width && p.second >= 0 && p.second < height)
            << p.first << ", " << p.second;
}

TEST(BoxMask, AtAQuarterOfTheResolutionTheBoxIsRoundedOutToBlocks)
{
    cv::Rect box(10, 20, 8, 4);
    ed::ImageMask mask = boxMask(box, 640, 480);
    EXPECT_EQ(160, mask.width());
    std::set<std::pair<int, int>> covered = pixels(mask, 640);
    expectCovers(covered, box, 640, 480);
    EXPECT_EQ(3u * 16u, covered.size());  // blocks x 2..4, y 5: pixels x 8..19, y 20..23
}

TEST(BoxMask, AnImageNotDivisibleByFourKeepsItsResolution)
{
    cv::Rect box(10, 20, 8, 4);
    ed::ImageMask mask = boxMask(box, 642, 481);
    EXPECT_EQ(642, mask.width());
    std::set<std::pair<int, int>> covered = pixels(mask, 642);
    expectCovers(covered, box, 642, 481);
    EXPECT_EQ(32u, covered.size());
}

TEST(BoxMask, ABoxAtTheCornerStaysInsideTheImage)
{
    cv::Rect box(630, 470, 10, 10);
    expectCovers(pixels(boxMask(box, 640, 480), 640), box, 640, 480);
}

TEST(PersonMeasurement, TheImageMaskedByTheKeypointBoxFromTheCamerasPose)
{
    rgbd::ImagePtr image(new rgbd::Image);
    image->setRGBImage(cv::Mat(480, 640, CV_8UC3, cv::Scalar(0, 0, 0)));
    geo::Pose3D camera(1, 2, 1.2);
    ed::MeasurementConstPtr measurement = personMeasurement(image, {part(100, 50), part(180, 400)}, camera, 0.1, 8);
    ASSERT_TRUE(measurement);
    EXPECT_EQ(image, measurement->image());
    EXPECT_EQ(camera.t, measurement->sensorPose().t);
    expectCovers(pixels(measurement->imageMask(), 640), cv::Rect(92, 15, 96, 420), 640, 480);
}

TEST(PersonMeasurement, NoneWithoutAnImageOrWithoutAKeypointInIt)
{
    rgbd::ImagePtr image(new rgbd::Image);
    image->setRGBImage(cv::Mat(480, 640, CV_8UC3, cv::Scalar(0, 0, 0)));
    EXPECT_FALSE(personMeasurement(rgbd::ImagePtr(), {part(100, 50)}, geo::Pose3D::identity(), 0.1, 8));
    EXPECT_FALSE(personMeasurement(image, {part(700, 500)}, geo::Pose3D::identity(), 0.1, 8));
    EXPECT_FALSE(personMeasurement(image, {}, geo::Pose3D::identity(), 0.1, 8));
}

int main(int argc, char** argv)
{
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
