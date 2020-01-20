cmake_minimum_required(VERSION 2.8.3)
project(confusion)

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++11 -Wfatal-errors")

#add_subdirectory(external/ceres-solver)
#
#include_directories(/home/tim/android_sanbdox/opencv-3.4.8-android-sdk/OpenCV-android-sdk/sdk/native/jni/include)
#add_library( lib_opencv SHARED IMPORTED )
#set_target_properties(lib_opencv PROPERTIES IMPORTED_LOCATION /home/tim/android_sanbdox/CameraPlayground/app/src/main/jniLibs/${ANDROID_ABI}/libopencv_java3.so)

# OpenCV
include_directories(/home/tim/android_sanbdox/opencv-3.4.8-android-sdk/OpenCV-android-sdk/sdk/native/jni/include)
add_library( lib_opencv SHARED IMPORTED )
set_target_properties(lib_opencv PROPERTIES IMPORTED_LOCATION /home/tim/android_sanbdox/CameraPlayground/app/src/main/jniLibs/${ANDROID_ABI}/libopencv_java3.so)

# Ceres solver from cmake build following github instructions
include_directories(/home/tim/source/ceres-solver/include /home/tim/source/ceres-solver-android-build/config /home/tim/source/ceres-solver/internal/ceres/miniglog)
add_library( lib_ceres SHARED IMPORTED )
set_target_properties(lib_ceres PROPERTIES IMPORTED_LOCATION /home/tim/android_sanbdox/CameraPlayground/app/src/main/jniLibs/${ANDROID_ABI}/libceres.so)

# Boost (copied directory from /usr/include and can only use the header-only components)
include_directories(/home/tim/source/boost-header-only)

find_package(Eigen3 REQUIRED)
#find_package(Ceres REQUIRED)
#find_package(OpenCV QUIET)

#if (Ceres_FOUND)
  include_directories(
      include
      example
      include/confusion/modules/apriltag/external
      test
      ${EIGEN3_INCLUDE_DIR})
#      ${CERES_INCLUDE_DIR})

  set(ConFusion_SOURCES
    src/ConFusor.cpp
    src/BatchFusor.cpp
    src/MeasurementManager.cpp
    src/models/ImuChain.cpp
    src/ImuPropagator.cpp
    src/Logger.cpp
    src/utilities/StaticParameterRandomWalkProcess.cpp
    src/utilities/utilities.cpp)

#  add_library(ExternalReferenceTrackingModule src/modules/ExternalReferenceTrackingModule.cpp)
#  add_dependencies(ExternalReferenceTrackingModule
#    confusion_generate_messages_cpp
#    ${confusion_EXPORTED_TARGETS})

  set(ConFusion_LIBRARIES ConFusion) # ExternalReferenceTrackingModule)

  set(ConFusion_DEPENDS CERES)

#  if (OpenCV_FOUND)
    add_definitions("-DOPENCV_FOUND=1")

#    include_directories(${OpenCV_INCLUDE_DIRS})

    set(ConFusion_SOURCES ${ConFusion_SOURCES} src/Diagram.cpp)
    set(ConFusion_LIBRARIES ${ConFusion_LIBRARIES} apriltag apriltag-common april_tag_detector april_tag_module)
    set(ConFusion_DEPENDS ${ConFusion_DEPENDS} OpenCV)

    add_library(lib_confusion ${ConFusion_SOURCES})
    target_link_libraries(lib_confusion lib_ceres lib_opencv)

    add_library(apriltag-common
      include/confusion/modules/apriltag/external/common/g2d.c
      include/confusion/modules/apriltag/external/common/getopt.c
      include/confusion/modules/apriltag/external/common/homography.c
      include/confusion/modules/apriltag/external/common/image_f32.c
      include/confusion/modules/apriltag/external/common/image_u8.c
      include/confusion/modules/apriltag/external/common/image_u8x3.c
      include/confusion/modules/apriltag/external/common/image_u8x4.c
      include/confusion/modules/apriltag/external/common/matd.c
      include/confusion/modules/apriltag/external/common/pam.c
      include/confusion/modules/apriltag/external/common/pjpeg.c
      include/confusion/modules/apriltag/external/common/pjpeg-idct.c
      include/confusion/modules/apriltag/external/common/pnm.c
      include/confusion/modules/apriltag/external/common/string_util.c
      include/confusion/modules/apriltag/external/common/svd22.c
      include/confusion/modules/apriltag/external/common/time_util.c
      include/confusion/modules/apriltag/external/common/unionfind.c
      include/confusion/modules/apriltag/external/common/workerpool.c
      include/confusion/modules/apriltag/external/common/zarray.c
      include/confusion/modules/apriltag/external/common/zhash.c
      include/confusion/modules/apriltag/external/common/zmaxheap.c)
    target_link_libraries(apriltag-common m)
    set_target_properties(apriltag-common PROPERTIES COMPILE_FLAGS "-std=gnu99 -Wall -Wno-unused-parameter -Wno-unused-function -O4 -fno-strict-overflow")

    add_library(apriltag
      include/confusion/modules/apriltag/external/apriltag.c
      include/confusion/modules/apriltag/external/apriltag_quad_thresh.c
      include/confusion/modules/apriltag/external/tag16h5.c
      include/confusion/modules/apriltag/external/tag25h9.c
      include/confusion/modules/apriltag/external/tag25h7.c
      include/confusion/modules/apriltag/external/tag36h10.c
      include/confusion/modules/apriltag/external/tag36artoolkit.c
      include/confusion/modules/apriltag/external/tag36h11.c)
    target_link_libraries(apriltag apriltag-common)
    set_target_properties(apriltag PROPERTIES COMPILE_FLAGS "-std=gnu99 -Wall -Wno-unused-parameter -Wno-unused-function -O4 -fno-strict-overflow")

    add_library(april_tag_detector include/confusion/modules/apriltag/external/april_tag_detector.cpp)
    target_link_libraries(april_tag_detector apriltag lib_opencv)

    add_library(april_tag_module src/modules/AprilTagModule.cpp)
    target_link_libraries(april_tag_module april_tag_detector lib_opencv lib_confusion)

    add_library(vi_tag_tracking_module example/src/ViTagTrackingModule.cpp)
    target_link_libraries(vi_tag_tracking_module april_tag_module) # april_tag_detector lib_opencv lib_ceres lib_confusion)

#    add_executable(tag_tracker_node example/src/tag_tracker_node.cpp)
#    target_link_libraries(tag_tracker_node april_tag_module ConFusion lib_ceres lib_opencv)
#

#  else ()
#    message(WARNING "OpenCV not found. Will not be able to use the MHE Diagram drawing functionality or the TagTracker example.")
#add_library(ConFusion ${ConFusion_SOURCES})
#target_link_libraries(ConFusion lib_ceres)
#  endif ()



#  catkin_add_gtest(parameterizationTest test/parameterizationTest.cpp)
#  target_link_libraries(parameterizationTest ${CERES_LIBRARIES})
#
#  catkin_add_gtest(measurementManagerTest test/MeasurementManagerTest.cpp)
#  target_link_libraries(measurementManagerTest ConFusion ${CERES_LIBRARIES})
#
#  catkin_add_gtest(ImuChainTest test/ImuChainTest.cpp)
#  target_link_libraries(ImuChainTest ConFusion ${CERES_LIBRARIES})
#
#  catkin_add_gtest(ConFusorTest test/ConFusorTest.cpp)
#  target_link_libraries(ConFusorTest ConFusion ${OpenCV_LIBRARIES} ${CERES_LIBRARIES})
#  add_dependencies(ConFusorTest confusion_generate_messages_cpp ${confusion_EXPORTED_TARGETS})
#
#  catkin_add_gtest(PriorCostTest test/PriorCostTest.cpp)
#  target_link_libraries(PriorCostTest ConFusion ${CERES_LIBRARIES})
#
#  catkin_add_gtest(marginalizationTest test/marginalizationTest.cpp)
#  target_link_libraries(marginalizationTest ConFusion ${CERES_LIBRARIES})
#
#  catkin_add_gtest(distancesTest test/distancesTest.cpp)
#  target_link_libraries(distancesTest ${CERES_LIBRARIES})
#
#  catkin_add_gtest(rotationUtilsTest test/RotationUtilsTest.cpp)
#  target_link_libraries(rotationUtilsTest ${CERES_LIBRARIES})
#
#  install(DIRECTORY include/confusion/ example/confusion/
#    DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
#    )
#
#  install(TARGETS ${ConFusion_LIBRARIES}
#    ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
#    LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
#    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
#    )

#  catkin_package(
#    INCLUDE_DIRS include example
#    LIBRARIES ${ConFusion_LIBRARIES}
#    CATKIN_DEPENDS roscpp image_transport cv_bridge message_runtime
#    DEPENDS ${ConFusion_DEPENDS}
#  )

#else ()
#  message(WARNING "Ceres Solver not found. Will only build the ConFusion utilities.")
#
##  catkin_package(
##      INCLUDE_DIRS include
##      LIBRARIES ImuPropagator
##      CATKIN_DEPENDS roscpp message_runtime
##  )
#
#  include_directories(
#      include
#      test
#      ${catkin_INCLUDE_DIRS}
#      ${EIGEN3_INCLUDE_DIR}
#  )
#
#  add_library(ImuPropagator src/ImuPropagator.cpp)
#
#endif ()

## Integration of gtest taken from example at https://github.com/google/googletest/blob/master/googletest/README.md
## Download and unpack googletest at configure time
#configure_file(CMakeLists.txt.in googletest-download/CMakeLists.txt)
#execute_process(COMMAND ${CMAKE_COMMAND} -G "${CMAKE_GENERATOR}" .
#  RESULT_VARIABLE result
#  WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/googletest-download )
#if(result)
#  message(FATAL_ERROR "CMake step for googletest failed: ${result}")
#endif()
#execute_process(COMMAND ${CMAKE_COMMAND} --build .
#  RESULT_VARIABLE result
#  WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/googletest-download )
#if(result)
#  message(FATAL_ERROR "Build step for googletest failed: ${result}")
#endif()
#
## Prevent overriding the parent project's compiler/linker
## settings on Windows
#set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
#
## Add googletest directly to our build. This defines
## the gtest and gtest_main targets.
#add_subdirectory(${CMAKE_CURRENT_BINARY_DIR}/googletest-src
#  ${CMAKE_CURRENT_BINARY_DIR}/googletest-build
#  EXCLUDE_FROM_ALL)
#
## The gtest/gtest_main targets carry header search path
## dependencies automatically when using CMake 2.8.11 or
## later. Otherwise we have to add them here ourselves.
#if (CMAKE_VERSION VERSION_LESS 2.8.11)
#  include_directories("${gtest_SOURCE_DIR}/include")
#endif()
#
## Link runTests with what we want to test and the GTest and pthread library
#add_executable(rate_test test/RateTest.cpp)
#target_link_libraries(rate_test gtest_main)
#add_test(NAME rate_teset_test COMMAND rate_test)