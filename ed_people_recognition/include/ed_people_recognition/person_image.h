#ifndef ED_PEOPLE_RECOGNITION_PERSON_IMAGE_H_
#define ED_PEOPLE_RECOGNITION_PERSON_IMAGE_H_

#include <image_recognition_msgs/Recognition.h>
#include <opencv2/core.hpp>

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

}  // namespace ed_people_recognition

#endif  // ED_PEOPLE_RECOGNITION_PERSON_IMAGE_H_
