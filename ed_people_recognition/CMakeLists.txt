cmake_minimum_required(VERSION 3.5)
project(ed_people_recognition)

add_compile_options(-Wall -Werror=all)
add_compile_options(-Wextra -Werror=extra)

find_package(catkin REQUIRED COMPONENTS
  ed
  ${PROJECT_NAME}_msgs
  image_geometry
  image_recognition_msgs
  people_recognition_msgs
  rgbd
  roscpp
  sensor_msgs
)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${PROJECT_NAME}_people
  CATKIN_DEPENDS ed ${PROJECT_NAME}_msgs image_geometry image_recognition_msgs people_recognition_msgs rgbd roscpp sensor_msgs
)

include_directories(
  include
  SYSTEM
  ${catkin_INCLUDE_DIRS}
)

add_library(${PROJECT_NAME}_people
  src/people_in_world.cpp
  src/person_data.cpp
  src/person_image.cpp
)
target_link_libraries(${PROJECT_NAME}_people ${catkin_LIBRARIES})
add_dependencies(${PROJECT_NAME}_people ${catkin_EXPORTED_TARGETS})

add_library(${PROJECT_NAME}_plugin
  src/people_recognition_plugin.cpp
)

target_link_libraries(${PROJECT_NAME}_plugin ${PROJECT_NAME}_people ${catkin_LIBRARIES})
add_dependencies(${PROJECT_NAME}_plugin ${catkin_EXPORTED_TARGETS})

# ------------------------------------------------------------------------------------------------
#                                          Install
# ------------------------------------------------------------------------------------------------

install(
  FILES plugins.xml
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(
  DIRECTORY include/
  DESTINATION ${CATKIN_GLOBAL_INCLUDE_DESTINATION}
)

install(
  TARGETS ${PROJECT_NAME}_people ${PROJECT_NAME}_plugin
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_GLOBAL_BIN_DESTINATION}
)

# ------------------------------------------------------------------------------------------------
#                                           TESTS
# ------------------------------------------------------------------------------------------------

if (CATKIN_ENABLE_TESTING)
  find_package(catkin_lint_cmake REQUIRED)
  catkin_add_catkin_lint_test("-W2 --ignore HEADER_OUTSIDE_PACKAGE_INCLUDE_PATH")

  catkin_add_gtest(test_person_image test/test_person_image.cpp)
  target_link_libraries(test_person_image ${PROJECT_NAME}_people ${catkin_LIBRARIES})

  catkin_add_gtest(test_people_in_world test/test_people_in_world.cpp)
  target_link_libraries(test_people_in_world ${PROJECT_NAME}_people ${catkin_LIBRARIES})

  catkin_add_gtest(test_person_data test/test_person_data.cpp)
  target_link_libraries(test_person_data ${PROJECT_NAME}_people ${catkin_LIBRARIES})
endif()
