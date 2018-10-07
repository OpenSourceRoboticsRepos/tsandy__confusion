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
)

find_package(Eigen3 REQUIRED)
find_package(Ceres QUIET)
find_package(OpenCV QUIET)

if(Ceres_FOUND)
#    add_definitions("-DCERES_FOUND=1")

    if(OpenCV_FOUND)
        add_definitions("-DOPENCV_FOUND=1")

        catkin_package(
                INCLUDE_DIRS include
                LIBRARIES ConFusor BatchFusor Diagram ImuPropagator
                CATKIN_DEPENDS roscpp
                DEPENDS CERES OpenCV
        )
        include_directories(${OpenCV_INCLUDE_DIRS})

        add_library(Diagram src/Diagram.cpp)
        target_link_libraries(Diagram ${OpenCV_LIBRARIES})
    else()
        message(WARNING "OpenCV not found. Will not be able to use the MHE Diagram drawing functionality.")
        catkin_package(
                INCLUDE_DIRS include
                LIBRARIES ConFusor BatchFusor Diagram ImuPropagator
                CATKIN_DEPENDS roscpp
                DEPENDS CERES
        )
    endif()

    include_directories(
            include
            test
            ${catkin_INCLUDE_DIRS}
            ${EIGEN3_INCLUDE_DIR}
            ${CERES_INCLUDE_DIR}
    )

    add_library(ConFusor src/ConFusor.cpp)
    target_link_libraries(ConFusor ${CERES_LIBRARIES})

    add_library(BatchFusor src/BatchFusor.cpp)
    target_link_libraries(BatchFusor ${CERES_LIBRARIES})

    add_library(ImuPropagator src/ImuPropagator.cpp)

    catkin_add_gtest(parameterizationTest test/parameterizationTest.cpp)
    target_link_libraries(parameterizationTest ${catkin_LIBRARIES} ${CERES_LIBRARIES})
find_package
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

else()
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

endif()

