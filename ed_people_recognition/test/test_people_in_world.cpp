#include "ed_people_recognition/people_in_world.h"

#include <ed/entity.h>
#include <ed/update_request.h>
#include <ed/world_model.h>

#include <gtest/gtest.h>

using ed_people_recognition::addPerson;
using ed_people_recognition::removeUnknownPeople;

TEST(PeopleInWorld, AnUnknownPersonIsAPersonUntilTheNextDetection)
{
    ed::WorldModel world;
    ed::UpdateRequest first;
    std::string unknown = addPerson(first, "");
    std::string john = addPerson(first, "john");
    world.update(first);
    EXPECT_EQ("person", world.getEntity(unknown)->type());
    EXPECT_EQ("person", world.getEntity(john)->type());

    ed::UpdateRequest next;  // the next detection
    removeUnknownPeople(world, next);
    std::string newcomer = addPerson(next, "");
    world.update(next);

    EXPECT_FALSE(world.getEntity(unknown));  // regression: unknown people were never removed (types overwritten)
    EXPECT_TRUE(world.getEntity(john));
    EXPECT_TRUE(world.getEntity(newcomer));
}

int main(int argc, char** argv)
{
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
