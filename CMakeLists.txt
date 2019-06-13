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
    message_generation
    image_transport
    cv_bridge
    tf)

find_package(Eigen3 REQUIRED)
find_package(Ceres QUIET)
find_package(OpenCV QUIET)

add_message_files(FILES
  TagMsg.msg
  TagArray.msg
  OdomWithState.msg)
generate_messages(DEPENDENCIES
  std_msgs
  geometry_msgs)

if (Ceres_FOUND)
  if (OpenCV_FOUND)
    add_definitions("-DOPENCV_FOUND=1")

    catkin_package(
        INCLUDE_DIRS include example
        LIBRARIES ConFusor BatchFusor MeasurementManager Diagram ImuPropagator april_tag_detector Logger april_tag_interface ExternalReferenceTrackingModule
        CATKIN_DEPENDS roscpp image_transport cv_bridge
        DEPENDS CERES OpenCV
    )
    include_directories(${OpenCV_INCLUDE_DIRS})

    add_library(Diagram src/Diagram.cpp)
    target_link_libraries(Diagram ${OpenCV_LIBRARIES})
  else ()
    message(WARNING "OpenCV not found. Will not be able to use the MHE Diagram drawing functionality or the TagTracker example.")
    catkin_package(
        INCLUDE_DIRS include example
        LIBRARIES ConFusor BatchFusor MeasurementManager Diagram ImuPropagator Logger ExternalReferenceTrackingModule
        CATKIN_DEPENDS roscpp
        DEPENDS CERES
    )
  endif ()

  include_directories(
      include
      example
      example/apriltag
      test
      ${catkin_INCLUDE_DIRS}
      ${EIGEN3_INCLUDE_DIR}
      ${CERES_INCLUDE_DIR})

  add_library(ConFusor src/ConFusor.cpp)
  target_link_libraries(ConFusor ${CERES_LIBRARIES})

  add_library(BatchFusor src/BatchFusor.cpp)
  target_link_libraries(BatchFusor ${CERES_LIBRARIES})

  add_library(MeasurementManager src/MeasurementManager.cpp)
  add_library(ImuPropagator src/ImuPropagator.cpp)
  add_library(Logger src/Logger.cpp)

  add_library(ExternalReferenceTrackingModule src/modules/ExternalReferenceTrackingModule.cpp)
  add_dependencies(ExternalReferenceTrackingModule ${confusion_EXPORTED_TARGETS})

  catkin_add_gtest(parameterizationTest test/parameterizationTest.cpp)
  target_link_libraries(parameterizationTest ${catkin_LIBRARIES} ${CERES_LIBRARIES})

  catkin_add_gtest(measurementManagerTest test/MeasurementManagerTest.cpp)
  target_link_libraries(measurementManagerTest ConFusor MeasurementManager ${catkin_LIBRARIES} ${CERES_LIBRARIES})

  catkin_add_gtest(ImuChainTest test/ImuChainTest.cpp)
  target_link_libraries(ImuChainTest ConFusor MeasurementManager ${catkin_LIBRARIES} ${CERES_LIBRARIES})

  catkin_add_gtest(ConFusorTest test/ConFusorTest.cpp)
  target_link_libraries(ConFusorTest BatchFusor ConFusor MeasurementManager Diagram Logger ${catkin_LIBRARIES} ${OpenCV_LIBRARIES} ${CERES_LIBRARIES})
  add_dependencies(ConFusorTest ${confusion_EXPORTED_TARGETS})

  catkin_add_gtest(PriorCostTest test/PriorCostTest.cpp)
  target_link_libraries(PriorCostTest ${catkin_LIBRARIES} ${CERES_LIBRARIES})

  catkin_add_gtest(marginalizationTest test/marginalizationTest.cpp)
  target_link_libraries(marginalizationTest ${catkin_LIBRARIES} ${CERES_LIBRARIES})

  catkin_add_gtest(distancesTest test/distancesTest.cpp)
  target_link_libraries(distancesTest ${catkin_LIBRARIES} ${CERES_LIBRARIES})

  if (OpenCV_FOUND)
    add_library(apriltag-common
        example/apriltag/common/g2d.c
        example/apriltag/common/getopt.c
        example/apriltag/common/homography.c
        example/apriltag/common/image_f32.c
        example/apriltag/common/image_u8.c
        example/apriltag/common/image_u8x3.c
        example/apriltag/common/image_u8x4.c
        example/apriltag/common/matd.c
        example/apriltag/common/pam.c
        example/apriltag/common/pjpeg.c
        example/apriltag/common/pjpeg-idct.c
        example/apriltag/common/pnm.c
        example/apriltag/common/string_util.c
        example/apriltag/common/svd22.c
        example/apriltag/common/time_util.c
        example/apriltag/common/unionfind.c
        example/apriltag/common/workerpool.c
        example/apriltag/common/zarray.c
        example/apriltag/common/zhash.c
        example/apriltag/common/zmaxheap.c)
    target_link_libraries(apriltag-common pthread m)
    set_target_properties(apriltag-common PROPERTIES COMPILE_FLAGS "-std=gnu99 -Wall -Wno-unused-parameter -Wno-unused-function -pthread -O4 -fno-strict-overflow")

    add_library(apriltag
        example/apriltag/apriltag.c
        example/apriltag/apriltag_quad_thresh.c
        example/apriltag/tag16h5.c
        example/apriltag/tag25h9.c
        example/apriltag/tag25h7.c
        example/apriltag/tag36h10.c
        example/apriltag/tag36artoolkit.c
        example/apriltag/tag36h11.c)
    target_link_libraries(apriltag
        apriltag-common ${catkin_LIBRARIES})
    set_target_properties(apriltag PROPERTIES COMPILE_FLAGS "-std=gnu99 -Wall -Wno-unused-parameter -Wno-unused-function -pthread -O4 -fno-strict-overflow")

    add_library(april_tag_detector example/apriltag/april_tag_detector.cpp)
    target_link_libraries(april_tag_detector apriltag ${catkin_LIBRARIES} ${OpenCV_LIBRARIES})
    add_dependencies(april_tag_detector ${confusion_EXPORTED_TARGETS})

    add_library(april_tag_interface example/src/AprilTagInterface.cpp)
    target_link_libraries(april_tag_interface april_tag_detector ${catkin_LIBRARIES} ${OpenCV_LIBRARIES})
    add_dependencies(april_tag_detector ${confusion_EXPORTED_TARGETS})

    add_executable(tag_tracker_node example/src/tag_tracker_node.cpp)
    target_link_libraries(tag_tracker_node april_tag_interface ConFusor MeasurementManager Diagram BatchFusor ImuPropagator Logger ${catkin_LIBRARIES} ${CERES_LIBRARIES} ${OpenCV_LIBRARIES})
    add_dependencies(tag_tracker_node ${confusion_EXPORTED_TARGETS})
  endif ()

else ()
  message(WARNING "Ceres Solver not found. Will only build the ConFusion utilities.")

  catkin_package(
      INCLUDE_DIRS include
      LIBRARIES ImuPropagator
      CATKIN_DEPENDS roscpp
  )

  include_directories(
      include
      test
      ${catkin_INCLUDE_DIRS}
      ${EIGEN3_INCLUDE_DIR}
  )

  add_library(ImuPropagator src/ImuPropagator.cpp)

endif ()


add_executable(visualize_pose src/utilities/visualizePose.cpp)
target_link_libraries(visualize_pose ${catkin_LIBRARIES})