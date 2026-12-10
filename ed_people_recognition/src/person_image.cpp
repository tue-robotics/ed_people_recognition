#include "ed_people_recognition/person_image.h"

#include <ed/measurement.h>
#include <rgbd/image.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace ed_people_recognition
{

bool personImageBox(const std::vector<image_recognition_msgs::Recognition>& body_parts, int image_width,
                    int image_height, double margin, int min_margin_pixels, cv::Rect& box)
{
    if (body_parts.empty() || image_width <= 0 || image_height <= 0)
        return false;

    int x_min = std::numeric_limits<int>::max(), y_min = std::numeric_limits<int>::max();
    int x_max = std::numeric_limits<int>::min(), y_max = std::numeric_limits<int>::min();
    for (const image_recognition_msgs::Recognition& part : body_parts)
    {
        x_min = std::min(x_min, static_cast<int>(part.roi.x_offset));
        y_min = std::min(y_min, static_cast<int>(part.roi.y_offset));
        x_max = std::max(x_max, static_cast<int>(part.roi.x_offset + part.roi.width));
        y_max = std::max(y_max, static_cast<int>(part.roi.y_offset + part.roi.height));
    }
    // A person is in the image when their keypoints are; the margin alone does not bring them in
    if (x_min >= image_width || y_min >= image_height || x_max < 0 || y_max < 0)
        return false;

    int dx = std::max(min_margin_pixels, static_cast<int>(std::lround(margin * (x_max - x_min))));
    int dy = std::max(min_margin_pixels, static_cast<int>(std::lround(margin * (y_max - y_min))));
    x_min = std::max(0, x_min - dx);
    y_min = std::max(0, y_min - dy);
    x_max = std::min(image_width, x_max + dx);
    y_max = std::min(image_height, y_max + dy);
    if (x_max <= x_min || y_max <= y_min)
        return false;

    box = cv::Rect(x_min, y_min, x_max - x_min, y_max - y_min);
    return true;
}

ed::ImageMask boxMask(const cv::Rect& box, int image_width, int image_height)
{
    int factor = (image_width % 4 == 0 && image_height % 4 == 0) ? 4 : 1;
    ed::ImageMask mask(image_width / factor, image_height / factor);
    for (int y = box.y / factor; y < (box.y + box.height + factor - 1) / factor; ++y)
        for (int x = box.x / factor; x < (box.x + box.width + factor - 1) / factor; ++x)
            mask.addPoint(cv::Point2i(x, y));
    return mask;
}

ed::MeasurementConstPtr personMeasurement(const rgbd::ImageConstPtr& image,
                                          const std::vector<image_recognition_msgs::Recognition>& body_parts,
                                          const geo::Pose3D& sensor_pose, double margin, int min_margin_pixels)
{
    if (!image)
        return ed::MeasurementConstPtr();
    int width = image->getRGBImage().cols, height = image->getRGBImage().rows;
    cv::Rect box;
    if (!personImageBox(body_parts, width, height, margin, min_margin_pixels, box))
        return ed::MeasurementConstPtr();
    return ed::MeasurementConstPtr(new ed::Measurement(image, boxMask(box, width, height), sensor_pose));
}

}  // namespace ed_people_recognition
