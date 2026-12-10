#ifndef ED_PEOPLE_RECOGNITION_PERSON_IMAGE_H_
#define ED_PEOPLE_RECOGNITION_PERSON_IMAGE_H_

#include <ed/mask.h>
#include <ed/types.h>
#include <geolib/datatypes.h>
#include <image_recognition_msgs/Recognition.h>
#include <opencv2/core.hpp>
#include <rgbd/types.h>

#include <vector>

namespace ed_people_recognition
{

/**
 * @brief The box of a person in the camera image: around all regions of the person's body parts (pose keypoints),
 * with a margin on every side, inside the image. It is what a person's measurement keeps, so that ED's
 * get_entity_info gives the person's picture (measurement_image_unmasked), as it does for objects.
 *
 * Example: keypoints at (100, 50) and (180, 400), margin 0.1, image 640 x 480 -> cv::Rect(92, 15, 96, 420)
 *
 * @param body_parts the person's body parts (Person3D::body_parts_pose), each with its region in the image
 * @param image_width width of the image the regions are in
 * @param image_height height of that image
 * @param margin margin on every side, as a part of the box's width or height
 * @param min_margin_pixels the margin is at least this many pixels
 * @param box the box (output)
 * @return false when there are no body parts, or none inside the image: the person then gets no measurement
 */
bool personImageBox(const std::vector<image_recognition_msgs::Recognition>& body_parts, int image_width,
                    int image_height, double margin, int min_margin_pixels, cv::Rect& box);

/**
 * @brief The mask of a box in an image, as a person's measurement keeps it; at a quarter of the resolution when the
 * image's size allows it (ED's ImageMask scales a point to a block), so that a large person costs few points.
 *
 * Example: box cv::Rect(10, 20, 8, 4) in a 640 x 480 image -> a 160 x 120 mask with the points (2..4, 5)
 *
 * @param box the box, inside the image
 * @param image_width width of the image
 * @param image_height height of the image
 * @return the mask; it covers the whole box, rounded out to the mask's blocks
 */
ed::ImageMask boxMask(const cv::Rect& box, int image_width, int image_height);

/**
 * @brief A person's measurement: the camera image, masked by the box of their keypoints (personImageBox, boxMask), seen
 * from the camera's pose. ED's get_entity_info then gives the person's picture.
 *
 * Example: a 640 x 480 image and keypoints at (100, 50) and (180, 400) -> the image with the mask of cv::Rect(92, 15,
 * 96, 420); no keypoint inside the image -> nullptr
 *
 * @param image the camera image; nullptr when the images could not be converted
 * @param body_parts the person's body parts (Person3D::body_parts_pose), each with its region in the image
 * @param sensor_pose the camera's pose, in geolib's camera convention
 * @param margin margin on every side of the keypoints' box, as a part of its width or height
 * @param min_margin_pixels the margin is at least this many pixels
 * @return the measurement; nullptr without an image or without a box: the person then gets no picture
 */
ed::MeasurementConstPtr personMeasurement(const rgbd::ImageConstPtr& image,
                                          const std::vector<image_recognition_msgs::Recognition>& body_parts,
                                          const geo::Pose3D& sensor_pose, double margin, int min_margin_pixels);

}  // namespace ed_people_recognition

#endif  // ED_PEOPLE_RECOGNITION_PERSON_IMAGE_H_
