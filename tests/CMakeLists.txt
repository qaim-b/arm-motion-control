include(GoogleTest)

# amc_add_test(<name> <sources...>): one GoogleTest executable, each TEST registered with ctest.
function(amc_add_test name)
  add_executable(${name} ${ARGN})
  target_link_libraries(${name} PRIVATE amc_test_support amc_kinematics amc_sim
    GTest::gtest GTest::gtest_main)
  target_compile_definitions(${name} PRIVATE
    AMC_MODELS_DIR="${AMC_MODELS_DIR}"
    AMC_MENAGERIE_UR5E_DIR="${PROJECT_SOURCE_DIR}/third_party/mujoco_menagerie/universal_robots_ur5e")
  amc_target_warnings(${name})
  gtest_discover_tests(${name} DISCOVERY_TIMEOUT 120 PROPERTIES TIMEOUT 900)
endfunction()

amc_add_test(test_sim sim/test_scenario.cpp sim/test_simulation.cpp)
amc_add_test(test_model model/test_robot_model.cpp model/test_model_files.cpp)
amc_add_test(test_kinematics
  kinematics/test_forward_kinematics.cpp
  kinematics/test_jacobian.cpp
  kinematics/test_ur_analytic_ik.cpp
  kinematics/test_numeric_ik.cpp
  kinematics/test_cell_reach.cpp)
