#include "ed_people_recognition/people_in_world.h"

#include <ed/entity.h>
#include <ed/update_request.h>
#include <ed/world_model.h>

namespace ed_people_recognition
{

std::string addPerson(ed::UpdateRequest& req, const std::string& name)
{
    const std::string id = name.empty() ? ed::Entity::generateID().str() : name;
    req.setType(id, "person");
    if (name.empty())
        req.addType(id, UNKNOWN_PERSON);  // setType would replace "person": an entity has one main type
    return id;
}

void removeUnknownPeople(const ed::WorldModel& world, ed::UpdateRequest& req)
{
    for (auto it = world.begin(); it != world.end(); ++it)
    {
        if (*it && (*it)->hasType(UNKNOWN_PERSON))
            req.removeEntity((*it)->id());
    }
}

}  // namespace ed_people_recognition
