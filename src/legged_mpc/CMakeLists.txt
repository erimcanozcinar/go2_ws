cmake_minimum_required(VERSION 3.10)
project(legged_mpc)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(catkin REQUIRED COMPONENTS
  ocs2_core
  ocs2_oc
  ocs2_mpc
  ocs2_sqp
  ocs2_robotic_tools
  legged_common
  legged_trajectory
  urdf
)
find_package(rbdyn REQUIRED)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(Boost REQUIRED COMPONENTS system filesystem log_setup log)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${PROJECT_NAME}
  CATKIN_DEPENDS ocs2_core ocs2_oc ocs2_mpc ocs2_sqp ocs2_robotic_tools legged_common legged_trajectory urdf
  DEPENDS Boost
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
)

add_library(${PROJECT_NAME}
  src/SrbModelParams.cpp
  src/FootholdPlan.cpp
  src/SrbReferenceManager.cpp
  src/SrbDynamics.cpp
  src/SrbConstraints.cpp
  src/SrbCost.cpp
  src/SrbMpcInterface.cpp
  src/WarmStartGuard.cpp
  src/CentroidalPreComputation.cpp
  src/CentroidalDynamics.cpp
  src/CentroidalMpcInterface.cpp
  src/CentroidalFootConstraints.cpp
  src/MpcBridge.cpp
)
add_dependencies(${PROJECT_NAME} ${catkin_EXPORTED_TARGETS})
target_link_libraries(${PROJECT_NAME}
  ${catkin_LIBRARIES}
  ${Boost_LIBRARIES}
  rbdyn::rbdyn
  ${CMAKE_DL_LIBS}
)
target_compile_options(${PROJECT_NAME} PUBLIC ${OCS2_CXX_FLAGS})

# Robot-free test (no ROS controller): stance and fixed trot, timing of warm-started single SQP iterations
add_executable(srb_mpc_standalone test/srbMpcStandalone.cpp)
target_link_libraries(srb_mpc_standalone ${PROJECT_NAME} ${catkin_LIBRARIES})
target_compile_options(srb_mpc_standalone PRIVATE ${OCS2_CXX_FLAGS})
target_compile_definitions(srb_mpc_standalone PRIVATE
  LEGGED_MPC_TASK_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/go2/task.info"
  GO2_URDF_FILE="${CMAKE_CURRENT_SOURCE_DIR}/../legged_examples/legged_unitree/legged_unitree_description/urdf/go2/go2.urdf"
)

# Same for the centroidal model: stand, trot in place, forward trot, lateral push; footholds chosen by the MPC
add_executable(centroidal_mpc_standalone test/centroidalMpcStandalone.cpp)
target_link_libraries(centroidal_mpc_standalone ${PROJECT_NAME} ${catkin_LIBRARIES})
target_compile_options(centroidal_mpc_standalone PRIVATE ${OCS2_CXX_FLAGS})
target_compile_definitions(centroidal_mpc_standalone PRIVATE
  LEGGED_MPC_CENTROIDAL_TASK_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/go2/task_centroidal.info"
  GO2_URDF_FILE="${CMAKE_CURRENT_SOURCE_DIR}/../legged_examples/legged_unitree/legged_unitree_description/urdf/go2/go2.urdf"
)

# Unit tests: catkin_make run_tests_legged_mpc
if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(test_centroidal_model test/testCentroidalModel.cpp)
  target_link_libraries(test_centroidal_model ${PROJECT_NAME} ${catkin_LIBRARIES})
  target_compile_options(test_centroidal_model PRIVATE ${OCS2_CXX_FLAGS})
  target_compile_definitions(test_centroidal_model PRIVATE
    GO2_URDF_FILE="${CMAKE_CURRENT_SOURCE_DIR}/../legged_examples/legged_unitree/legged_unitree_description/urdf/go2/go2.urdf"
  )

  catkin_add_gtest(test_foot_kinematics test/testFootKinematics.cpp)
  target_link_libraries(test_foot_kinematics ${PROJECT_NAME} ${catkin_LIBRARIES})
  target_compile_options(test_foot_kinematics PRIVATE ${OCS2_CXX_FLAGS})
  target_compile_definitions(test_foot_kinematics PRIVATE
    GO2_URDF_FILE="${CMAKE_CURRENT_SOURCE_DIR}/../legged_examples/legged_unitree/legged_unitree_description/urdf/go2/go2.urdf"
  )

  catkin_add_gtest(test_centroidal_foot_constraints test/testCentroidalFootConstraints.cpp)
  target_link_libraries(test_centroidal_foot_constraints ${PROJECT_NAME} ${catkin_LIBRARIES})
  target_compile_options(test_centroidal_foot_constraints PRIVATE ${OCS2_CXX_FLAGS})
  target_compile_definitions(test_centroidal_foot_constraints PRIVATE
    GO2_URDF_FILE="${CMAKE_CURRENT_SOURCE_DIR}/../legged_examples/legged_unitree/legged_unitree_description/urdf/go2/go2.urdf"
  )

  catkin_add_gtest(test_swing_heights test/testSwingHeights.cpp)
  target_link_libraries(test_swing_heights ${PROJECT_NAME} ${catkin_LIBRARIES})
  target_compile_options(test_swing_heights PRIVATE ${OCS2_CXX_FLAGS})
  target_compile_definitions(test_swing_heights PRIVATE
    LEGGED_MPC_TASK_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/go2/task.info"
    LEGGED_MPC_CENTROIDAL_TASK_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/go2/task_centroidal.info"
    GO2_URDF_FILE="${CMAKE_CURRENT_SOURCE_DIR}/../legged_examples/legged_unitree/legged_unitree_description/urdf/go2/go2.urdf"
  )
endif()
