# Libraries, layered bottom-up. Only amc_model (loading) and amc_sim (plant, reading the cell)
# link MuJoCo; kinematics and collision see only RobotModel and Eigen.

add_library(amc_core INTERFACE)
add_library(amc::core ALIAS amc_core)
target_include_directories(amc_core INTERFACE ${PROJECT_SOURCE_DIR}/include)
target_link_libraries(amc_core INTERFACE Eigen3::Eigen)
target_compile_features(amc_core INTERFACE cxx_std_20)

add_library(amc_model STATIC model/robot_model.cpp)
add_library(amc::model ALIAS amc_model)
target_link_libraries(amc_model PUBLIC amc_core PRIVATE MuJoCo::mujoco)
amc_target_warnings(amc_model)

add_library(amc_kinematics STATIC
  kinematics/forward_kinematics.cpp
  kinematics/jacobian.cpp
  kinematics/ur_analytic_ik.cpp
  kinematics/numeric_ik.cpp)
add_library(amc::kinematics ALIAS amc_kinematics)
target_link_libraries(amc_kinematics PUBLIC amc_model)
amc_target_warnings(amc_kinematics)

# M2: shapes, distances (segment-segment, GJK), UR5e capsules, robot checker, edge/path checks.
add_library(amc_collision STATIC
  collision/distance.cpp
  collision/robot_geometry.cpp
  collision/displacement_bound.cpp
  collision/collision_checker.cpp
  collision/path_check.cpp)
add_library(amc::collision ALIAS amc_collision)
target_link_libraries(amc_collision PUBLIC amc_kinematics)
amc_target_warnings(amc_collision)

add_library(amc_sim STATIC
  sim/scenario.cpp
  sim/simulation.cpp
  sim/cell_obstacles.cpp
  sim/trajectory_log.cpp)
add_library(amc::sim ALIAS amc_sim)
target_link_libraries(amc_sim PUBLIC amc_model amc_collision MuJoCo::mujoco PRIVATE amc_kinematics)
target_compile_definitions(amc_sim PRIVATE AMC_MODELS_DIR="${AMC_MODELS_DIR}")
amc_target_warnings(amc_sim)

