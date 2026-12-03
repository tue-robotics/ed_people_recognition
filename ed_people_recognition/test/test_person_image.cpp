#include "ed_people_recognition/person_image.h"

#include <gtest/gtest.h>

using ed_people_recognition::personImageBox;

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

int main(int argc, char** argv)
{
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
