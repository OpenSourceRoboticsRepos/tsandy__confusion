cmake_minimum_required(VERSION 2.8.3)
project(confusion)

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++11 -Wfatal-errors")

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rosbag
  roslib
  std_msgs
  geometry_msgs
  sensor_msgs
  #adrl_tag_detector
  message_generation
  image_transport
  cv_bridge
)

find_package(Eigen3 REQUIRED)
find_package(Ceres REQUIRED)
find_package(OpenCV REQUIRED)

add_message_files(FILES
  TagMsg.msg
  TagArray.msg
)
generate_messages(DEPENDENCIES
   std_msgs
   geometry_msgs
)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ConFusor BatchFusor Diagram ImuPropagator
  CATKIN_DEPENDS roscpp
  DEPENDS CERES OpenCV
)

include_directories(
  include
  examples
  examples/apriltag
  test
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
  ${CERES_INCLUDE_DIR}
  ${OpenCV_INCLUDE_DIRS}
)

add_library(ConFusor src/ConFusor.cpp)
target_link_libraries(ConFusor ${CERES_LIBRARIES})

add_library(BatchFusor src/BatchFusor.cpp)
target_link_libraries(BatchFusor ${CERES_LIBRARIES})

add_library(Diagram src/Diagram.cpp)
target_link_libraries(Diagram ${OpenCV_LIBRARIES})

add_library(ImuPropagator src/ImuPropagator.cpp)


#add_executable(drawDiagramDemo src/DrawDiagramDemo.cpp)
#target_link_libraries(drawDiagramDemo ConFusor Diagram ${catkin_LIBRARIES} ${OpenCV_LIBRARIES} ${CERES_LIBRARIES})


catkin_add_gtest(parameterizationTest test/parameterizationTest.cpp)
target_link_libraries(parameterizationTest ${catkin_LIBRARIES} ${CERES_LIBRARIES})

catkin_add_gtest(measurementManagerTest test/MeasurementManagerTest.cpp)
target_link_libraries(measurementManagerTest ConFusor ${catkin_LIBRARIES} ${CERES_LIBRARIES})

catkin_add_gtest(ImuChainTest test/ImuChainTest.cpp)
target_link_libraries(ImuChainTest ConFusor ${catkin_LIBRARIES} ${CERES_LIBRARIES})

catkin_add_gtest(ConFusorTest test/ConFusorTest.cpp)
target_link_libraries(ConFusorTest BatchFusor ConFusor Diagram ${catkin_LIBRARIES} ${OpenCV_LIBRARIES} ${CERES_LIBRARIES})

catkin_add_gtest(PriorCostTest test/PriorCostTest.cpp)
target_link_libraries(PriorCostTest ${catkin_LIBRARIES} ${CERES_LIBRARIES})

catkin_add_gtest(marginalizationTest test/marginalizationTest.cpp)
target_link_libraries(marginalizationTest ${catkin_LIBRARIES} ${CERES_LIBRARIES})


add_library(apriltag-common
  examples/apriltag/common/g2d.c
  examples/apriltag/common/getopt.c
  examples/apriltag/common/homography.c
  examples/apriltag/common/image_f32.c
  examples/apriltag/common/image_u8.c
  examples/apriltag/common/image_u8x3.c
  examples/apriltag/common/image_u8x4.c
  examples/apriltag/common/matd.c
  examples/apriltag/common/pam.c
  examples/apriltag/common/pjpeg.c
  examples/apriltag/common/pjpeg-idct.c
  examples/apriltag/common/pnm.c
  examples/apriltag/common/string_util.c
  examples/apriltag/common/svd22.c
  examples/apriltag/common/time_util.c
  examples/apriltag/common/unionfind.c
  examples/apriltag/common/workerpool.c
  examples/apriltag/common/zarray.c
  examples/apriltag/common/zhash.c
  examples/apriltag/common/zmaxheap.c)
target_link_libraries(apriltag-common pthread m)
set_target_properties(apriltag-common PROPERTIES COMPILE_FLAGS "-std=gnu99 -Wall -Wno-unused-parameter -Wno-unused-function -pthread -O4 -fno-strict-overflow")

add_library(apriltag
  examples/apriltag/apriltag.c
  examples/apriltag/apriltag_quad_thresh.c
  examples/apriltag/tag16h5.c
  examples/apriltag/tag25h9.c
  examples/apriltag/tag25h7.c
  examples/apriltag/tag36h10.c
  examples/apriltag/tag36artoolkit.c
  examples/apriltag/tag36h11.c)
target_link_libraries(apriltag
  apriltag-common ${catkin_LIBRARIES})
set_target_properties(apriltag PROPERTIES COMPILE_FLAGS "-std=gnu99 -Wall -Wno-unused-parameter -Wno-unused-function -pthread -O4 -fno-strict-overflow")
	


add_library(april_tag_detector examples/src/april_tag_detector.cpp)
target_link_libraries(april_tag_detector apriltag ${catkin_LIBRARIES} ${OpenCV_LIBRARIES})
add_dependencies(april_tag_detector ${confusion_EXPORTED_TARGETS})
	
add_executable(tag_tracker examples/src/TagTracker.cpp)
target_link_libraries(tag_tracker april_tag_detector ConFusor Diagram BatchFusor ImuPropagator ${catkin_LIBRARIES} ${CERES_LIBRARIES} ${OpenCV_LIBRARIES})
add_dependencies(tag_tracker ${confusion_EXPORTED_TARGETS})
