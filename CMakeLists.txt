cmake_minimum_required(VERSION 2.8.3)
project(confusion)

#set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++11 -Wfatal-errors -mavx -mfma")
#set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++11 -Wfatal-errors -march=native")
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

if (Ceres_FOUND)
    if (OpenCV_FOUND)
        add_definitions("-DOPENCV_FOUND=1")

        add_message_files(FILES
                TagMsg.msg
                TagArray.msg)
        generate_messages(DEPENDENCIES
                std_msgs
                geometry_msgs)

        catkin_package(
                INCLUDE_DIRS include extern
                LIBRARIES ConFusor BatchFusor Diagram ImuPropagator april_tag_detector TagTracker
                CATKIN_DEPENDS roscpp image_transport cv_bridge
                DEPENDS CERES OpenCV
        )
        include_directories(${OpenCV_INCLUDE_DIRS})

        add_library(Diagram src/Diagram.cpp)
        target_link_libraries(Diagram ${OpenCV_LIBRARIES})
    else ()
        message(WARNING "OpenCV not found. Will not be able to use the MHE Diagram drawing functionality or the TagTracker example.")
        catkin_package(
                INCLUDE_DIRS include extern
                LIBRARIES ConFusor BatchFusor Diagram ImuPropagator
                CATKIN_DEPENDS roscpp
                DEPENDS CERES
        )
    endif ()

    include_directories(
            include
            extern
            extern/apriltag
            test
            ${catkin_INCLUDE_DIRS}
            ${EIGEN3_INCLUDE_DIR}
            ${CERES_INCLUDE_DIR})

    add_library(ConFusor src/ConFusor.cpp)
    target_link_libraries(ConFusor ${CERES_LIBRARIES})

    add_library(BatchFusor src/BatchFusor.cpp)
    target_link_libraries(BatchFusor ${CERES_LIBRARIES})

    add_library(ImuPropagator src/ImuPropagator.cpp)

    #add_executable(drawDiagramDemo src/DrawDiagramDemo.cpp)
    #target_link_libraries(drawDiagramDemo ConFusor Diagram ${catkin_LIBRARIES} ${OpenCV_LIBRARIES} ${CERES_LIBRARIES})
    add_executable(vectorization_debug src/VectorizationDebug.cpp)
    target_link_libraries(vectorization_debug ConFusor Diagram ${catkin_LIBRARIES} ${OpenCV_LIBRARIES} ${CERES_LIBRARIES})

    catkin_add_gtest(parameterizationTest test/parameterizationTest.cpp)
    target_link_libraries(parameterizationTest ${catkin_LIBRARIES} ${CERES_LIBRARIES})

    catkin_add_gtest(measurementManagerTest test/MeasurementManagerTest.cpp)
    target_link_libraries(measurementManagerTest ConFusor ${catkin_LIBRARIES} ${CERES_LIBRARIES})

    catkin_add_gtest(ImuChainTest test/ImuChainTest.cpp)
    target_link_libraries(ImuChainTest ConFusor ${catkin_LIBRARIES} ${CERES_LIBRARIES})

    catkin_add_gtest(ConFusorTest test/ConFusorTest.cpp)
    target_link_libraries(ConFusorTest BatchFusor ConFusor Diagram ${catkin_LIBRARIES} ${OpenCV_LIBRARIES} ${CERES_LIBRARIES})
    add_dependencies(ConFusorTest ${confusion_EXPORTED_TARGETS})

    catkin_add_gtest(PriorCostTest test/PriorCostTest.cpp)
    target_link_libraries(PriorCostTest ${catkin_LIBRARIES} ${CERES_LIBRARIES})

    catkin_add_gtest(marginalizationTest test/marginalizationTest.cpp)
    target_link_libraries(marginalizationTest ${catkin_LIBRARIES} ${CERES_LIBRARIES})

#    if (OpenCV_FOUND)
#        add_library(apriltag-common
#                extern/apriltag/common/g2d.c
#                extern/apriltag/common/getopt.c
#                extern/apriltag/common/homography.c
#                extern/apriltag/common/image_f32.c
#                extern/apriltag/common/image_u8.c
#                extern/apriltag/common/image_u8x3.c
#                extern/apriltag/common/image_u8x4.c
#                extern/apriltag/common/matd.c
#                extern/apriltag/common/pam.c
#                extern/apriltag/common/pjpeg.c
#                extern/apriltag/common/pjpeg-idct.c
#                extern/apriltag/common/pnm.c
#                extern/apriltag/common/string_util.c
#                extern/apriltag/common/svd22.c
#                extern/apriltag/common/time_util.c
#                extern/apriltag/common/unionfind.c
#                extern/apriltag/common/workerpool.c
#                extern/apriltag/common/zarray.c
#                extern/apriltag/common/zhash.c
#                extern/apriltag/common/zmaxheap.c)
#        target_link_libraries(apriltag-common pthread m)
#        set_target_properties(apriltag-common PROPERTIES COMPILE_FLAGS "-std=gnu99 -Wall -Wno-unused-parameter -Wno-unused-function -pthread -O4 -fno-strict-overflow")
#
#        add_library(apriltag
#                extern/apriltag/apriltag.c
#                extern/apriltag/apriltag_quad_thresh.c
#                extern/apriltag/tag16h5.c
#                extern/apriltag/tag25h9.c
#                extern/apriltag/tag25h7.c
#                extern/apriltag/tag36h10.c
#                extern/apriltag/tag36artoolkit.c
#                extern/apriltag/tag36h11.c)
#        target_link_libraries(apriltag
#                apriltag-common ${catkin_LIBRARIES})
#        set_target_properties(apriltag PROPERTIES COMPILE_FLAGS "-std=gnu99 -Wall -Wno-unused-parameter -Wno-unused-function -pthread -O4 -fno-strict-overflow")
#
#        add_library(april_tag_detector extern/apriltag/april_tag_detector.cpp)
#        target_link_libraries(april_tag_detector apriltag ${catkin_LIBRARIES} ${OpenCV_LIBRARIES})
#        add_dependencies(april_tag_detector ${confusion_EXPORTED_TARGETS})
#
#        add_library(TagTracker src/examples/TagTracker.cpp)
#        target_link_libraries(TagTracker april_tag_detector ConFusor Diagram BatchFusor ImuPropagator ${catkin_LIBRARIES} ${CERES_LIBRARIES} ${OpenCV_LIBRARIES})
#        add_dependencies(TagTracker ${confusion_EXPORTED_TARGETS})
#
#        add_executable(tag_tracker_node src/examples/tag_tracker_node.cpp)
#        target_link_libraries(tag_tracker_node TagTracker ${catkin_LIBRARIES})
#        add_dependencies(tag_tracker_node ${confusion_EXPORTED_TARGETS})
#    endif ()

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