include(GoogleTest)

# amc_add_test(<name> <sources...>): one GoogleTest executable, each TEST registered with ctest.
function(amc_add_test name)
  add_executable(${name} ${ARGN})
  target_link_libraries(${name} PRIVATE amc_test_support amc_kinematics amc_sim amc_planning
    GTest::gtest GTest::gtest_main)
  target_compile_definitions(${name} PRIVATE
    AMC_MODELS_DIR="${AMC_MODELS_DIR}"
    AMC_MENAGERIE_UR5E_DIR="${PROJECT_SOURCE_DIR}/third_party/mujoco_menagerie/universal_robots_ur5e")
  amc_target_warnings(${name})
  # PRE_TEST: list the tests when ctest runs, not at build time, so building never executes a
  # test binary (the tsan build must succeed even where TSan cannot run; see M0 note).
  gtest_discover_tests(${name} DISCOVERY_MODE PRE_TEST DISCOVERY_TIMEOUT 120 PROPERTIES TIMEOUT 900)
endfunction()

amc_add_test(test_sim sim/test_scenario.cpp sim/test_simulation.cpp)
amc_add_test(test_model model/test_robot_model.cpp model/test_model_files.cpp)
amc_add_test(test_kinematics
  kinematics/test_forward_kinematics.cpp
  kinematics/test_jacobian.cpp
  kinematics/test_ur_analytic_ik.cpp
  kinematics/test_numeric_ik.cpp
  kinematics/test_cell_reach.cpp)
amc_add_test(test_collision
  collision/test_distance.cpp
  collision/test_robot_geometry.cpp
  collision/test_collision_checker.cpp
  collision/test_path_check.cpp)
amc_add_test(test_planning
  planning/test_rrt_connect.cpp
  planning/test_cartesian_path.cpp
  planning/test_pick_place.cpp)
