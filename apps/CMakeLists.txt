# Applications. demo_view (M0): seeded kitchen, waypoint motion, MJB + CSV for offline rendering.

add_executable(demo_view demo_view.cpp)
target_link_libraries(demo_view PRIVATE amc_sim amc_kinematics)
amc_target_warnings(demo_view)

# pick_place_run (M3, M7): plan a full pick-place sequence, time it (TOPP-RA, or the quintic
# stand-in), track it in MuJoCo (computed torque on the M6 plant, or the M0 PD stand-in), and
# write the model, log, signals and extras for scripts/export_viewer.py.
add_executable(pick_place_run pick_place_run.cpp)
target_link_libraries(pick_place_run PRIVATE amc_planning amc_sim amc_kinematics amc_collision
  amc_dynamics amc_trajectory amc_control amc_plant)
amc_target_warnings(pick_place_run)
