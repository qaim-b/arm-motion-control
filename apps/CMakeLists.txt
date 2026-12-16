# Applications. demo_view (M0): seeded kitchen, waypoint motion, MJB + CSV for offline rendering.

add_executable(demo_view demo_view.cpp)
target_link_libraries(demo_view PRIVATE amc_sim amc_kinematics)
amc_target_warnings(demo_view)

# pick_place_run (M3): plan a full pick-place sequence, time it, track it with the M0 PD in MuJoCo,
# and write the model, log, signals and extras for scripts/export_viewer.py.
add_executable(pick_place_run pick_place_run.cpp)
target_link_libraries(pick_place_run PRIVATE amc_planning amc_sim amc_kinematics)
amc_target_warnings(pick_place_run)
