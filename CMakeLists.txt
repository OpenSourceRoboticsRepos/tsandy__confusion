cmake_minimum_required(VERSION 3.0.2)
project(confusion VERSION 1.0)

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++11 -Wfatal-errors")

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
  src/LocalParameterization.cpp
  src/Parameter.cpp
  src/PriorConstraint.cpp
  src/ProcessChain.cpp
  src/PriorCost.cpp
  src/State.cpp
  src/StateVector.cpp
  src/StaticParameterVector.cpp
  src/UpdateMeasurement.cpp
  src/models/ErtMeasBase.cpp
  src/utilities/StaticParameterRandomWalkProcess.cpp
  src/utilities/utilities.cpp
  src/utilities/time_utils.cpp
  src/utilities/trajectory_alignment.cpp
  src/modules/ImuModule.cpp
  src/modules/ExternalReferenceTrackingModule.cpp)

# We build for either android, catkin, or neither
if (NOT ANDROID)
  # We check first here so that if catkin is found, we can make sure later
  # that all required dependencies are found
  find_package(catkin QUIET)
endif()

# Find and include external libraries
if (ANDROID)
  MESSAGE(STATUS "Building ConFusion for android. APP_SOURCE_DIR=" ${APP_SOURCE_DIR} " ANDROID_ABI=" ${ANDROID_ABI})
  MESSAGE(STATUS "CMAKE_BUILD_TYPE=" ${CMAKE_BUILD_TYPE})

  # All external include directories should be symbolically linked to the path below
  # See android_notex.txt for more detailed instructions
  # (e.g. for eigen, do ln -s /usr/include/eigen3/Eigen)
  include_directories(${APP_SOURCE_DIR})
  include_directories(${APP_SOURCE_DIR}/external_includes)
  include_directories(${APP_SOURCE_DIR}/external_includes/config) # This is because the ceres config can't share the symbolic link to the base ceres includes

  # OpenCV
  add_library( lib_opencv SHARED IMPORTED )
  set_target_properties(lib_opencv PROPERTIES IMPORTED_LOCATION ${APP_SOURCE_DIR}/../external_native_libraries/${ANDROID_ABI}/libopencv_java3.so)

  # Ceres solver from cmake build following github instructions
  add_library( lib_ceres SHARED IMPORTED )
  set_target_properties(lib_ceres PROPERTIES IMPORTED_LOCATION ${APP_SOURCE_DIR}/../external_native_libraries/${ANDROID_ABI}/libceres.so)

  set(external_libraries lib_opencv lib_ceres)

  #TODO(Tim) It looks like these are only required when building an executable for android, which we never have to do.
  #Remove if we are never going to run unit tests for android.
  ## NdkLogging
#  add_library(lib_ndk_log SHARED IMPORTED )
#  set_target_properties(lib_ndk_log PROPERTIES IMPORTED_LOCATION ${ANDROID_NDK}/platforms/android-${ANDROID_NATIVE_API_LEVEL}/arch-arm64/usr/lib/liblog.so) #${ANDROID_ABI}/usr/lib64/liblog.so)
#
#  #  # Link to android NDK libs
#  add_library(lib_jnigraphics SHARED IMPORTED )
#  set_target_properties(lib_jnigraphics PROPERTIES IMPORTED_LOCATION /home/tim/Android/Sdk/ndk/20.1.5948944/platforms/android-27/arch-arm64/usr/lib/libjnigraphics.so)
#  add_library(lib_z SHARED IMPORTED )
#  set_target_properties(lib_z PROPERTIES IMPORTED_LOCATION /home/tim/Android/Sdk/ndk/20.1.5948944/platforms/android-27/arch-arm64/usr/lib/libz.so)
#
#  set(external_libraries ${external_libraries} lib_ndk_log lib_jnigraphics lib_z)

elseif(catkin_FOUND)
  MESSAGE(STATUS "Building ConFusion for ROS.")

  # If catkin is found, but these packages are not, the build should fail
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
  find_package(OpenCV REQUIRED) # TODO(Tim) OpenCV could be an optional dependency. Diagram.cpp and apriltag stuff are the only things that depend.

  include_directories(
    ${catkin_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIR}
    ${CERES_INCLUDE_DIR}
    ${OpenCV_INCLUDE_DIRS}
  )

  add_message_files(FILES
    TagMsg.msg
    TagArray.msg
    OdomWithState.msg)
  generate_messages(DEPENDENCIES
    std_msgs
    geometry_msgs)

  catkin_package(
    INCLUDE_DIRS include example include/confusion/modules/apriltag/external test
    LIBRARIES confusion ExternalReferenceTrackingModuleRos
    CATKIN_DEPENDS roscpp image_transport cv_bridge message_runtime
    DEPENDS CERES OpenCV
  )

  set(ConFusion_SOURCES ${ConFusion_SOURCES}
    src/Diagram.cpp
    src/modules/AprilTagModuleRos.cpp
    src/utilities/ros_conversions.cpp)

  set(external_libraries ${catkin_LIBRARIES} ${CERES_LIBRARIES} ${OpenCV_LIBRARIES})
else ()
  MESSAGE(STATUS "Building ConFusion standalone")
  set(BUILD_STANDALONE ON)

  find_package(Eigen3 REQUIRED)
  find_package(Ceres REQUIRED)
  find_package(OpenCV REQUIRED) # TODO(Tim) OpenCV could be an optional dependency. Just requires more

  include_directories(
    ${catkin_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIR}
    ${CERES_INCLUDE_DIR}
    ${OpenCV_INCLUDE_DIRS}
  )

  set(ConFusion_SOURCES ${ConFusion_SOURCES}
    src/Diagram.cpp)

  set(external_libraries ${catkin_LIBRARIES} ${CERES_LIBRARIES} ${OpenCV_LIBRARIES})
endif ()

# Also build apriltag stuff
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
  include/confusion/modules/apriltag/external/common/zmaxheap.c
  include/confusion/modules/apriltag/external/apriltag.c
  include/confusion/modules/apriltag/external/apriltag_quad_thresh.c
  include/confusion/modules/apriltag/external/tag16h5.c
  include/confusion/modules/apriltag/external/tag25h9.c
  include/confusion/modules/apriltag/external/tag25h7.c
  include/confusion/modules/apriltag/external/tag36h10.c
  include/confusion/modules/apriltag/external/tag36artoolkit.c
  include/confusion/modules/apriltag/external/tag36h11.c
  include/confusion/modules/apriltag/external/april_tag_detector.cpp
  src/modules/AprilTagModule.cpp
  src/modules/apriltag_utils.cpp)

add_library(confusion ${ConFusion_SOURCES})
target_link_libraries(confusion ${external_libraries})


# Build all of the ROS-dependent stuff and install targets for the RSL build server
if (catkin_FOUND)
  add_library(ExternalReferenceTrackingModuleRos src/modules/ExternalReferenceTrackingModuleRos.cpp)
  add_dependencies(ExternalReferenceTrackingModuleRos
    confusion_generate_messages_cpp
    ${confusion_EXPORTED_TARGETS})

  add_executable(visualize_pose src/utilities/visualizePose.cpp)
  target_link_libraries(visualize_pose confusion ${catkin_LIBRARIES})

  add_executable(tag_tracker_node example/src/tag_tracker_node.cpp)
  target_link_libraries(tag_tracker_node confusion ${catkin_LIBRARIES} ${CERES_LIBRARIES} ${OpenCV_LIBRARIES})

  install(DIRECTORY include/confusion/ example/confusion_example/
    DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
    )

  install(TARGETS ${ConFusion_LIBRARIES}
    ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
    LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
    )
endif()

# Unit tests
if (BUILD_STANDALONE)
  # Integration of gtest taken from example at
  # https://github.com/google/googletest/blob/master/googletest/README.md

  enable_testing()

  # Download and unpack googletest at configure time
  configure_file(CMakeLists.txt.in googletest-download/CMakeLists.txt)
  execute_process(COMMAND ${CMAKE_COMMAND} -G "${CMAKE_GENERATOR}" .
    RESULT_VARIABLE result
    WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/googletest-download )
  if(result)
    message(FATAL_ERROR "CMake step for googletest failed: ${result}")
  endif()
  execute_process(COMMAND ${CMAKE_COMMAND} --build .
    RESULT_VARIABLE result
    WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/googletest-download )
  if(result)
    message(FATAL_ERROR "Build step for googletest failed: ${result}")
  endif()

  # Prevent overriding the parent project's compiler/linker
  # settings on Windows
  set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)

  # Add googletest directly to our build. This defines
  # the gtest and gtest_main targets.
  add_subdirectory(${CMAKE_CURRENT_BINARY_DIR}/googletest-src
    ${CMAKE_CURRENT_BINARY_DIR}/googletest-build
    EXCLUDE_FROM_ALL)

  # The gtest/gtest_main targets carry header search path
  # dependencies automatically when using CMake 2.8.11 or
  # later. Otherwise we have to add them here ourselves.
  if (CMAKE_VERSION VERSION_LESS 2.8.11)
    include_directories("${gtest_SOURCE_DIR}/include")
  endif()

  # Link runTests with what we want to test and the GTest and pthread library
  add_executable(parameterization_test test/parameterization_test.cpp
          test/local_parameterization_test_fixture.cpp)
  target_link_libraries(parameterization_test gtest_main confusion ${external_libraries})
  add_test(NAME parameterizationTest COMMAND parameterization_test)

  add_executable(MeasurementManagerTest test/MeasurementManagerTest.cpp)
  target_link_libraries(MeasurementManagerTest gtest_main confusion ${external_libraries})
  add_test(NAME MeasurementManagerTest_test COMMAND MeasurementManagerTest)

  add_executable(ImuChainTest test/ImuChainTest.cpp)
  target_link_libraries(ImuChainTest gtest_main confusion ${external_libraries})
  add_test(NAME ImuChainTest_test COMMAND ImuChainTest)

  add_executable(PriorCostTest test/PriorCostTest.cpp)
  target_link_libraries(PriorCostTest gtest_main confusion ${external_libraries})
  add_test(NAME PriorCostTest_test COMMAND PriorCostTest)

  add_executable(marginalizationTest test/marginalizationTest.cpp)
  target_link_libraries(marginalizationTest gtest_main confusion ${external_libraries})
  add_test(NAME marginalizationTest_test COMMAND marginalizationTest)

  add_executable(distancesTest test/distancesTest.cpp test/parameterization_test.cpp)
  target_link_libraries(distancesTest gtest_main confusion ${external_libraries})
  add_test(NAME distancesTest_test COMMAND distancesTest)

  add_executable(RotationUtilsTest test/RotationUtilsTest.cpp)
  target_link_libraries(RotationUtilsTest gtest_main confusion ${external_libraries})
  add_test(NAME RotationUtilsTest_test COMMAND RotationUtilsTest)

  add_executable(static_parameter_random_walk_process_tester test/static_parameter_random_walk_process_tester.cpp)
  target_link_libraries(static_parameter_random_walk_process_tester gtest_main confusion ${external_libraries})
  add_test(NAME static_parameter_random_walk_process_test COMMAND static_parameter_random_walk_process_tester)

endif()

if (catkin_FOUND)
  catkin_add_gtest(parameterization_test test/parameterization_test.cpp
          test/local_parameterization_test_fixture.cpp)
  target_link_libraries(parameterization_test confusion ${external_libraries})

  catkin_add_gtest(measurementManagerTest test/MeasurementManagerTest.cpp)
  target_link_libraries(measurementManagerTest confusion ${external_libraries})

  catkin_add_gtest(ImuChainTest test/ImuChainTest.cpp)
  target_link_libraries(ImuChainTest confusion ${external_libraries})

  catkin_add_gtest(ConFusorTest test/ConFusorTest.cpp)
  target_link_libraries(ConFusorTest confusion ${external_libraries})
  add_dependencies(ConFusorTest confusion_generate_messages_cpp ${confusion_EXPORTED_TARGETS})

  catkin_add_gtest(PriorCostTest test/PriorCostTest.cpp)
  target_link_libraries(PriorCostTest confusion ${external_libraries})

  catkin_add_gtest(marginalizationTest test/marginalizationTest.cpp)
  target_link_libraries(marginalizationTest confusion ${external_libraries})

  catkin_add_gtest(distancesTest test/distancesTest.cpp)
  target_link_libraries(distancesTest ${external_libraries})

  catkin_add_gtest(rotationUtilsTest test/RotationUtilsTest.cpp)
  target_link_libraries(rotationUtilsTest ${external_libraries})

  catkin_add_gtest(static_parameter_random_walk_process_tester test/static_parameter_random_walk_process_tester.cpp)
  target_link_libraries(static_parameter_random_walk_process_tester confusion ${external_libraries})

endif ()








