cmake_minimum_required(VERSION 2.8.3)
project(confusion)

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++11 -Wfatal-errors")

# Find and include external libraries
if (ANDROID)
  MESSAGE(WARNING "Building for android")
  MESSAGE(WARNING "CMAKE_BUILD_TYPE=" ${CMAKE_BUILD_TYPE})

  # All external include directories should be symbolically linked to the path below
  # See android_notex.txt for more detailed instructions
  # (e.g. for eigen, do ln -s /usr/include/eigen3/Eigen)
  include_directories(${APP_SOURCE_DIR})
  include_directories(${APP_SOURCE_DIR}/external_includes)
  include_directories(${APP_SOURCE_DIR}/external_includes/config) # This is because the ceres config can't share the symbolic link to the base ceres includes

  # OpenCV
  #include_directories(${APP_SOURCE_DIR}/external_includes/include_opencv)
  add_library( lib_opencv SHARED IMPORTED )
  set_target_properties(lib_opencv PROPERTIES IMPORTED_LOCATION ${APP_SOURCE_DIR}/../external_native_libraries/${ANDROID_ABI}/libopencv_java3.so)

  # Ceres solver from cmake build following github instructions
  #include_directories(/home/tim/source/ceres-solver/include /home/tim/source/ceres-solver-android-build/config /home/tim/source/ceres-solver/internal/ceres/miniglog)
  add_library( lib_ceres SHARED IMPORTED )
  set_target_properties(lib_ceres PROPERTIES IMPORTED_LOCATION ${APP_SOURCE_DIR}/../external_native_libraries/${ANDROID_ABI}/libceres.so)

  ## OpenCV
  #include_directories(/home/tim/android_sanbdox/opencv-3.4.8-android-sdk/OpenCV-android-sdk/sdk/native/jni/include)
  #add_library( lib_opencv SHARED IMPORTED )
  #set_target_properties(lib_opencv PROPERTIES IMPORTED_LOCATION /home/tim/android_sanbdox/CameraPlayground/app/src/main/jniLibs/${ANDROID_ABI}/libopencv_java3.so)
  add_library(lib_ndk_log SHARED IMPORTED )
  set_target_properties(lib_ndk_log PROPERTIES IMPORTED_LOCATION /home/tim/Android/Sdk/ndk/20.1.5948944/platforms/android-24/arch-arm64/usr/lib/liblog.so) #${ANDROID_ABI}/usr/lib64/liblog.so)

  # Ceres solver from cmake build following github instructions
  #include_directories(/home/tim/source/ceres-solver/include /home/tim/source/ceres-solver-android-build/config /home/tim/source/ceres-solver/internal/ceres/miniglog)
  #add_library( lib_ceres SHARED IMPORTED )
  #set_target_properties(lib_ceres PROPERTIES IMPORTED_LOCATION /home/tim/android_sanbdox/CameraPlayground/app/src/main/jniLibs/${ANDROID_ABI}/libceres.so)

  # Boost (copied directory from /usr/include and can only use the header-only components)
  #include_directories(/home/tim/source/boost-header-only)

  # Link to android NDK libs
  # todo Is this needed? How to link more intelligently?
  add_library(lib_jnigraphics SHARED IMPORTED )
  set_target_properties(lib_jnigraphics PROPERTIES IMPORTED_LOCATION /home/tim/Android/Sdk/ndk/20.1.5948944/platforms/android-27/arch-arm64/usr/lib/libjnigraphics.so)
  add_library(lib_z SHARED IMPORTED )
  set_target_properties(lib_z PROPERTIES IMPORTED_LOCATION /home/tim/Android/Sdk/ndk/20.1.5948944/platforms/android-27/arch-arm64/usr/lib/libz.so)
else()
  MESSAGE(WARNING "Building for this system")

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
  find_package(Ceres REQUIRED)
  find_package(OpenCV QUIET)

  MESSAGE(WARNING "Catkin includes: " ${catkin_INCLUDE_DIRS})

  include_directories(
    ${catkin_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIR}
    ${CERES_INCLUDE_DIR}
    ${OpenCV_INCLUDE_DIRS}
  )
endif ()


include_directories(
    include
    example
    include/confusion/modules/apriltag/external
    test)

set(ConFusion_SOURCES
  src/ConFusor.cpp
  src/BatchFusor.cpp
  src/MeasurementManager.cpp
  src/models/ImuChain.cpp
  src/ImuPropagator.cpp
  src/Logger.cpp
  src/utilities/StaticParameterRandomWalkProcess.cpp
  src/utilities/utilities.cpp)

#  if (OpenCV_FOUND)
    add_definitions("-DOPENCV_FOUND=1")

#    include_directories(${OpenCV_INCLUDE_DIRS})

#    set(ConFusion_SOURCES ${ConFusion_SOURCES} src/Diagram.cpp)

set(ConFusion_SOURCES ${ConFusion_SOURCES}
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
#    target_link_libraries(apriltag-common m)
#    set_target_properties(apriltag-common PROPERTIES COMPILE_FLAGS "-std=gnu99 -Wall -Wno-unused-parameter -Wno-unused-function -O3 -fno-strict-overflow")

set(ConFusion_SOURCES ${ConFusion_SOURCES}
  include/confusion/modules/apriltag/external/apriltag.c
      include/confusion/modules/apriltag/external/apriltag_quad_thresh.c
      include/confusion/modules/apriltag/external/tag16h5.c
      include/confusion/modules/apriltag/external/tag25h9.c
      include/confusion/modules/apriltag/external/tag25h7.c
      include/confusion/modules/apriltag/external/tag36h10.c
      include/confusion/modules/apriltag/external/tag36artoolkit.c
      include/confusion/modules/apriltag/external/tag36h11.c)
#    set_target_properties(apriltag PROPERTIES COMPILE_FLAGS "-std=gnu99 -Wall -Wno-unused-parameter -Wno-unused-function -O3 -fno-strict-overflow")

set(ConFusion_SOURCES ${ConFusion_SOURCES}
  include/confusion/modules/apriltag/external/april_tag_detector.cpp
  src/modules/AprilTagModule.cpp
  example/src/ViTagTrackingModule.cpp)

  add_library(confusion ${ConFusion_SOURCES})

# Optionally build all of the ROS-dependent stuff
if (NOT ANDROID)
  add_message_files(FILES
    TagMsg.msg
    TagArray.msg
    OdomWithState.msg)
  generate_messages(DEPENDENCIES
    std_msgs
    geometry_msgs)

  catkin_package(
    INCLUDE_DIRS include example include/confusion/modules/apriltag/external test
    LIBRARIES ${ConFusion_LIBRARIES}
    CATKIN_DEPENDS roscpp image_transport cv_bridge message_runtime
    DEPENDS ${ConFusion_DEPENDS}
  )

  add_library(ExternalReferenceTrackingModule src/modules/ExternalReferenceTrackingModule.cpp)
  add_dependencies(ExternalReferenceTrackingModule
    confusion_generate_messages_cpp
    ${confusion_EXPORTED_TARGETS})

  add_executable(visualize_pose src/utilities/visualizePose.cpp)
  target_link_libraries(visualize_pose ${catkin_LIBRARIES})

endif()

#  target_link_libraries(confusion lib_ceres lib_opencv lib_ndk_log)
#
#  add_executable(tag_tracker_node example/src/tag_tracker_node.cpp)
#  target_link_libraries(tag_tracker_node confusion lib_ceres lib_opencv lib_ndk_log lib_jnigraphics lib_z)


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
