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
