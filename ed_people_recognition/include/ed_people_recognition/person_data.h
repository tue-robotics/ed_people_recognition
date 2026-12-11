#ifndef ED_PEOPLE_RECOGNITION_PERSON_DATA_H_
#define ED_PEOPLE_RECOGNITION_PERSON_DATA_H_

#include <people_recognition_msgs/Person3D.h>
#include <tue/config/data_pointer.h>

namespace ed_people_recognition
{

/**
 * @brief What ED keeps of a recognised person as the data of their entity: the properties of people recognition
 * (name, posture, shirt colours, what failed to be measured, tags, ...), which ed_python reads as PersonProperties.
 * Lists are written as YAML flow lists, so that the entity's data reads them back as lists.
 *
 * Example: a person with shirt_colors {"red", "blue"} and failed_properties {} -> data with
 * "shirt_colors: [red, blue]" and "failed_properties: []"
 *
 * @param person the person as people recognition reports them
 * @return the data, for ed::UpdateRequest::addData
 */
tue::config::DataPointer personData(const people_recognition_msgs::Person3D& person);

}  // namespace ed_people_recognition

#endif  // ED_PEOPLE_RECOGNITION_PERSON_DATA_H_
