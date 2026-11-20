cmake_minimum_required(VERSION 3.10)
project(rm_chassis_controllers)

## Use C++14
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## By adding -Wall and -Werror, the compiler does not ignore warnings anymore,
## enforcing cleaner code.
add_definitions(-Wall -Werror -Wno-enum-compare)

## Find catkin macros and libraries
find_package(catkin REQUIRED
        COMPONENTS
        roscpp
        rm_msgs

        rm_common

        controller_interface
        effort_controllers
        tf2_geometry_msgs
        nav_msgs
        angles
        dynamic_reconfigure
)

find_package(Eigen3 REQUIRED)
# find_package(Boost REQUIRED COMPONENTS filesystem system)
# find_package(Threads REQUIRED)

generate_dynamic_reconfigure_options(
  cfg/LQRWeight.cfg
  cfg/PowerLimit.cfg
)

###################################
## catkin specific configuration ##
###################################
## The catkin_package macro generates cmake config files for your package
## Declare things to be passed to dependent projects
## INCLUDE_DIRS: uncomment this if your package contains header files
## LIBRARIES: libraries you create in this project that dependent projects also need
## CATKIN_DEPENDS: catkin_packages dependent projects also need
## DEPENDS: system dependencies of this project that dependent projects also need
catkin_package(
        INCLUDE_DIRS
        include
        ${EIGEN3_INCLUDE_DIR}
        LIBRARIES
        CATKIN_DEPENDS
        roscpp
        rm_msgs

        rm_common

        effort_controllers
        tf2_geometry_msgs
        nav_msgs
        angles
        dynamic_reconfigure
        LIBRARIES ${PROJECT_NAME} rm_bipedal_ground_core
)

###########
## Build ##
###########

## Specify additional locations of header files
include_directories(
        include
        include/rm_chassis_controllers
        ${catkin_INCLUDE_DIRS}
        ${EIGEN3_INCLUDE_DIR}
)


file(GLOB_RECURSE BIPEDAL_SOURCES
        "src/bipedal_wheel_controller/*.cpp"
        "src/bipedal_wheel_controller/*.c"
)
file(GLOB_RECURSE GROUND_CORE_SOURCES
  "src/bipedal_wheel_controller/vmc/*.cpp"
  "src/bipedal_wheel_controller/vmc/*.c"
  "src/bipedal_wheel_controller/dynamics/*.cpp"
  "src/bipedal_wheel_controller/estimation/*.cpp"
  "src/bipedal_wheel_controller/core/*.cpp")
list(APPEND GROUND_CORE_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/src/bipedal_wheel_controller/base_task.cpp")
list(REMOVE_ITEM BIPEDAL_SOURCES ${GROUND_CORE_SOURCES})
add_library(rm_bipedal_ground_core ${GROUND_CORE_SOURCES})
# Fixed-size Eigen QP arithmetic must be optimized even in an untyped workspace build.
set_source_files_properties(src/bipedal_wheel_controller/core/support_mpc.cpp
                           src/bipedal_wheel_controller/estimation/height_observer.cpp
                           PROPERTIES COMPILE_FLAGS "-O2")
target_link_libraries(rm_bipedal_ground_core ${catkin_LIBRARIES})
add_dependencies(rm_bipedal_ground_core ${catkin_EXPORTED_TARGETS})


## Declare cpp executables
add_library(${PROJECT_NAME}
        src/chassis_base.cpp
        src/omni.cpp
        src/sentry.cpp
        src/swerve.cpp
        src/balance.cpp
        ${BIPEDAL_SOURCES}
)

## Specify libraries to link executable targets against
target_link_libraries(${PROJECT_NAME}
        rm_bipedal_ground_core
        ${catkin_LIBRARIES}
        # ${Boost_LIBRARIES}
        # Threads::Threads
)

add_dependencies(${PROJECT_NAME} ${PROJECT_NAME}_gencfg ${catkin_EXPORTED_TARGETS})

#############
## Install ##
#############

# Mark executables and/or libraries for installation
install(
        TARGETS ${PROJECT_NAME} rm_bipedal_ground_core
        ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
        LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
        RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

# Mark cpp header files for installation
install(
        DIRECTORY include/${PROJECT_NAME}/
        DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
        FILES_MATCHING PATTERN "*.h"
)

# Mark other files for installation
install(
        DIRECTORY test
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
install(
        FILES rm_chassis_controllers_plugins.xml
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

#############
## Testing ##
#############
if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)
  add_rostest_gtest(bipedal_observation_test test/bipedal_observation.test
                    test/bipedal_observation_test.cpp test/chassis_base_transition_test.cpp test/height_observer_test.cpp)
  if(TARGET bipedal_observation_test)
    target_link_libraries(bipedal_observation_test ${PROJECT_NAME} ${catkin_LIBRARIES})
  endif()
endif()
