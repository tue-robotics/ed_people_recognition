#ifndef ED_PEOPLE_RECOGNITION_PEOPLE_IN_WORLD_H_
#define ED_PEOPLE_RECOGNITION_PEOPLE_IN_WORLD_H_

#include <ed/types.h>

#include <string>

namespace ed_people_recognition
{

//! The extra type of a person not recognised by name: they are replaced at the next detection
const std::string UNKNOWN_PERSON = "unknown_person";

/**
 * @brief Adds a detected person to the world model update: type "person", and UNKNOWN_PERSON for someone not
 * recognised by name.
 *
 * Example: addPerson(req, "") -> a new id with the types {person, unknown_person};
 *          addPerson(req, "john") -> "john" with the type {person}
 *
 * @param req the update the person is added to
 * @param name the name face recognition gave the person; empty for someone it does not know
 * @return the person's entity id: the name, or a new id
 */
std::string addPerson(ed::UpdateRequest& req, const std::string& name);

/**
 * @brief Removes every unknown person (UNKNOWN_PERSON) of the world model, so that only the people of the latest
 * detection remain; people recognised by name stay.
 *
 * Example: a world with an unknown person and "john" -> the update removes the unknown person only
 *
 * @param world the world model
 * @param req the update the removals are added to
 */
void removeUnknownPeople(const ed::WorldModel& world, ed::UpdateRequest& req);

}  // namespace ed_people_recognition

#endif  // ED_PEOPLE_RECOGNITION_PEOPLE_IN_WORLD_H_
