cmake_minimum_required(VERSION 3.10)
project(legged_wbc)

find_package(catkin REQUIRED
        COMPONENTS
        roscpp
        legged_common
        legged_estimator
        qpoases_catkin
)

find_package(rbdyn REQUIRED)
find_package(Eigen3 REQUIRED)

catkin_package(
        INCLUDE_DIRS
        include
        LIBRARIES
        ${PROJECT_NAME}
        CATKIN_DEPENDS
        roscpp
        legged_common
        legged_estimator
        qpoases_catkin
)

###########
## Build ##
###########

include_directories(
        include
        "/usr/include/eigen3"
        ${catkin_INCLUDE_DIRS}
)

add_library(${PROJECT_NAME}
        src/WBC.cpp
        src/QP/HierarchicalQP.cpp
        src/QP/WeightedQP.cpp
        src/TaskSet/ContactModel.cpp
        src/TaskSet/DynamicsTask.cpp
        src/TaskSet/ContactTask.cpp
        src/TaskSet/JointTorqueTask.cpp
        src/TaskSet/FrictionConeTask.cpp
        src/TaskSet/BaseAccelTask.cpp
        src/TaskSet/BasePosTask.cpp
        src/TaskSet/BaseOriTask.cpp
        src/TaskSet/FootSwingTask.cpp
        src/TaskSet/ContactForceTask.cpp
)

add_dependencies(${PROJECT_NAME} ${catkin_EXPORTED_TARGETS})

target_link_libraries(${PROJECT_NAME}
        ${catkin_LIBRARIES}
        rbdyn::rbdyn
)

#############
## Install ##
#############

install(TARGETS ${PROJECT_NAME}
        ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
        LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
        RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
        )

install(DIRECTORY include/${PROJECT_NAME}/
        DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
        FILES_MATCHING PATTERN "*.hpp"
        )
