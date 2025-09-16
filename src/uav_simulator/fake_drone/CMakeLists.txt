cmake_minimum_required(VERSION 2.8.3)
project(poscmd_2_odom)

set(CMAKE_BUILD_TYPE "Release")
#set(CMAKE_CXX_FLAGS "-std=c++11")
ADD_COMPILE_OPTIONS(-std=c++11 )
ADD_COMPILE_OPTIONS(-std=c++14 )
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g")

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  nav_msgs
  quadrotor_msgs
)
find_package(Eigen3 REQUIRED)

catkin_package()

include_directories(
# include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
)

add_executable (Dji src/Dji.cpp)
target_link_libraries(Dji
  ${catkin_LIBRARIES})

add_executable (PX4 src/PX4.cpp)
  target_link_libraries(PX4
    ${catkin_LIBRARIES})

add_executable (pipe src/pipe.cpp)
target_link_libraries(pipe
  ${catkin_LIBRARIES})

