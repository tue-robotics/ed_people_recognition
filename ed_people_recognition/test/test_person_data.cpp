#include "ed_people_recognition/person_data.h"

#include <gtest/gtest.h>
#include <tue/config/yaml_emitter.h>

#include <sstream>
#include <string>

namespace
{

//! The person's data as ED gives it in an entity's info (ed's msg_conversions emits it as YAML)
std::string emitted(const people_recognition_msgs::Person3D& person)
{
    std::stringstream ss;
    tue::config::YAMLEmitter().emit(ed_people_recognition::personData(person), ss);
    return ss.str();
}

}  // namespace

TEST(PersonData, ListsAreYamlFlowLists)
{
    people_recognition_msgs::Person3D person;
    person.name = "anna";
    person.shirt_colors = {"red", "blue"};
    person.tags = {"LWaving"};
    std::string data = emitted(person);
    EXPECT_NE(std::string::npos, data.find("name: anna\n")) << data;
    EXPECT_NE(std::string::npos, data.find("shirt_colors: [red, blue]\n")) << data;
    EXPECT_NE(std::string::npos, data.find("tags: [LWaving]\n")) << data;
    EXPECT_NE(std::string::npos, data.find("failed_properties: []\n")) << data;
}

TEST(PersonData, WhatAFailingModuleDidNotMeasureIsKept)
{
    people_recognition_msgs::Person3D person;
    person.failed_properties = {"shirt_colors"};
    std::string data = emitted(person);
    EXPECT_NE(std::string::npos, data.find("shirt_colors: []\n")) << data;
    EXPECT_NE(std::string::npos, data.find("failed_properties: [shirt_colors]\n")) << data;
}

int main(int argc, char** argv)
{
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
