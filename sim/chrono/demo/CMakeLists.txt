# The ARTcar depth camera + ROS simulation, built against an installed Chrono (see ../Dockerfile).
# Source your ROS setup and the chrono_ros_interfaces workspace before configuring, then pass
# -DChrono_DIR=<chrono install>/lib/cmake/Chrono
cmake_minimum_required(VERSION 3.18)
project(artcar_depth_sim C CXX)

set(CMAKE_CXX_STANDARD 17)  # required by ROS Humble

find_package(Chrono COMPONENTS Vehicle Sensor VSG ROS CONFIG REQUIRED)

add_executable(demo_ROS_artcar_depth demo_ROS_artcar_depth.cpp)
target_compile_definitions(demo_ROS_artcar_depth PRIVATE
    "CHRONO_DATA_DIR=\"${CHRONO_DATA_DIR}\""
    "CHRONO_VEHICLE_DATA_DIR=\"${CHRONO_VEHICLE_DATA_DIR}\"")
target_link_libraries(demo_ROS_artcar_depth PRIVATE ${CHRONO_TARGETS})
