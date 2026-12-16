# Reference implementations and shared acceptance checks for tests/ and bench/.
# This is the only place outside apps where MuJoCo's own kinematics and collision functions are
# called (as references).
add_library(amc_test_support STATIC mujoco_reference.cpp kinematics_checks.cpp planning_checks.cpp
  collision_checks.cpp)
target_include_directories(amc_test_support PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(amc_test_support PUBLIC amc_kinematics amc_collision amc_planning amc_model
  MuJoCo::mujoco)
target_compile_definitions(amc_test_support PRIVATE
  AMC_MODELS_DIR="${AMC_MODELS_DIR}" AMC_RESULTS_DIR="${AMC_RESULTS_DIR}")
amc_target_warnings(amc_test_support)

# M4/M5: MuJoCo dynamics reference and the dynamics/trajectory acceptance checks.
add_library(amc_dynamics_test_support STATIC dynamics_checks.cpp trajectory_checks.cpp)
target_include_directories(amc_dynamics_test_support PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(amc_dynamics_test_support PUBLIC amc_test_support amc_trajectory amc_sim
  MuJoCo::mujoco)
amc_target_warnings(amc_dynamics_test_support)

# M6: benchmark trajectories, mismatched controller model, tracking summaries.
add_library(amc_control_test_support STATIC control_checks.cpp)
target_include_directories(amc_control_test_support PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(amc_control_test_support PUBLIC amc_dynamics_test_support amc_plant)
amc_target_warnings(amc_control_test_support)
