# Libraries, layered bottom-up. Only amc_model (loading) and amc_sim (plant) link MuJoCo;
# kinematics and everything built on it see only RobotModel and Eigen.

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

add_library(amc_sim STATIC
  sim/scenario.cpp
  sim/simulation.cpp
  sim/trajectory_log.cpp)
add_library(amc::sim ALIAS amc_sim)
target_link_libraries(amc_sim PUBLIC amc_model MuJoCo::mujoco PRIVATE amc_kinematics)
target_compile_definitions(amc_sim PRIVATE AMC_MODELS_DIR="${AMC_MODELS_DIR}")
amc_target_warnings(amc_sim)

# M4/M5: dynamics (spatial algebra, RNEA, CRBA) and trajectories (spline path, TOPP-RA).
add_library(amc_dynamics STATIC
  dynamics/dynamics_model.cpp
  dynamics/rnea.cpp
  dynamics/crba.cpp)
add_library(amc::dynamics ALIAS amc_dynamics)
target_link_libraries(amc_dynamics PUBLIC amc_model amc_kinematics)
amc_target_warnings(amc_dynamics)

add_library(amc_trajectory STATIC
  trajectory/spline_path.cpp
  trajectory/lp2d.cpp
  trajectory/toppra.cpp
  trajectory/trajectory.cpp
  trajectory/trapezoidal.cpp)
add_library(amc::trajectory ALIAS amc_trajectory)
target_link_libraries(amc_trajectory PUBLIC amc_dynamics)
amc_target_warnings(amc_trajectory)

# M6: joint controllers and velocity estimation (no MuJoCo), and the closed-loop plant
# (MuJoCo side: friction, noise, delay, saturation) with the tracking runner.
add_library(amc_control STATIC
  control/joint_controllers.cpp
  control/velocity_estimator.cpp)
add_library(amc::control ALIAS amc_control)
target_link_libraries(amc_control PUBLIC amc_dynamics amc_trajectory)
amc_target_warnings(amc_control)

add_library(amc_plant STATIC
  sim/plant.cpp
  sim/closed_loop.cpp)
add_library(amc::plant ALIAS amc_plant)
target_link_libraries(amc_plant PUBLIC amc_sim amc_control PRIVATE amc_kinematics)
amc_target_warnings(amc_plant)
