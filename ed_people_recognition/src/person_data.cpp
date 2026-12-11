#include "ed_people_recognition/person_data.h"

#include <tue/config/configuration.h>

#include <sstream>
#include <string>
#include <vector>

namespace
{

//! A list of strings as a YAML flow list: {"red", "blue"} -> "[red, blue]" (moved from the plugin)
void VectorOfStringToStringOfVector(const std::vector<std::string>& vector, std::string& string)
{
    std::stringstream ss;
    ss << "[";
    bool stream_first = true;
    for (auto it = vector.cbegin(); it != vector.cend(); ++it)
    {
        if (!stream_first)
            ss << ", ";
        ss << *it;
        stream_first = false;
    }
    ss << "]";
    string = ss.str();
}

}  // namespace

namespace ed_people_recognition
{

tue::config::DataPointer personData(const people_recognition_msgs::Person3D& person)
{
    tue::Configuration data_config;

    data_config.writeGroup("header");
        data_config.setValue("seq", (int) person.header.seq);
        data_config.writeGroup("stamp");
            data_config.setValue("sec", (int) person.header.stamp.sec);
            data_config.setValue("nsec", (int) person.header.stamp.nsec);
        data_config.endGroup();
        data_config.setValue("frame_id", person.header.frame_id);
    data_config.endGroup();

    data_config.setValue("name", person.name);
    data_config.setValue("age", person.age);
    data_config.setValue("gender", person.gender);
    data_config.setValue("gender_confidence", person.gender_confidence);
    data_config.setValue("posture", person.posture);
    data_config.setValue("emotion", person.emotion);

    std::string shirt_colors;
    VectorOfStringToStringOfVector(person.shirt_colors, shirt_colors);
    data_config.setValue("shirt_colors", shirt_colors);

    // What a failing module did not measure: an empty list there is then not "none seen"
    std::string failed_properties;
    VectorOfStringToStringOfVector(person.failed_properties, failed_properties);
    data_config.setValue("failed_properties", failed_properties);

    data_config.writeGroup("position");
    data_config.setValue("x", person.position.x);
    data_config.setValue("y", person.position.y);
    data_config.setValue("z", person.position.z);
    data_config.endGroup();

    data_config.writeGroup("velocity");
    data_config.setValue("x", person.velocity.x);
    data_config.setValue("y", person.velocity.y);
    data_config.setValue("z", person.velocity.z);
    data_config.endGroup();

    data_config.setValue("reliability", person.reliability);

    std::string tagnames;
    VectorOfStringToStringOfVector(person.tagnames, tagnames);
    data_config.setValue("tagnames", tagnames);

    std::string tags;
    VectorOfStringToStringOfVector(person.tags, tags);
    data_config.setValue("tags", tags);

    data_config.writeGroup("pointing_pose");
        data_config.writeGroup("position");
            data_config.setValue("x", person.pointing_pose.position.x);
            data_config.setValue("y", person.pointing_pose.position.y);
            data_config.setValue("z", person.pointing_pose.position.z);
        data_config.endGroup();

        data_config.writeGroup("orientation");
            data_config.setValue("x", person.pointing_pose.orientation.x);
            data_config.setValue("y", person.pointing_pose.orientation.y);
            data_config.setValue("z", person.pointing_pose.orientation.z);
            data_config.setValue("w", person.pointing_pose.orientation.w);
        data_config.endGroup();
    data_config.endGroup();

    return data_config.data();
}

}  // namespace ed_people_recognition
