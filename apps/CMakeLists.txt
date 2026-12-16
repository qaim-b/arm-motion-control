# Applications. demo_view (M0): seeded kitchen, waypoint motion, MJB + CSV for offline rendering.

add_executable(demo_view demo_view.cpp)
target_link_libraries(demo_view PRIVATE amc_sim amc_kinematics)
amc_target_warnings(demo_view)
