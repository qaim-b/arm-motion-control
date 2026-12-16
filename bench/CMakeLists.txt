# Benchmarks and acceptance runners. Run in the release preset via bench/run_all.sh, which saves
# their output to docs/results/.

find_package(benchmark REQUIRED)

function(amc_add_bench_tool name)
  add_executable(${name} ${ARGN})
  target_link_libraries(${name} PRIVATE amc_test_support amc_kinematics amc_sim amc_collision
    amc_planning)
  amc_target_warnings(${name})
endfunction()

amc_add_bench_tool(m1_acceptance m1_acceptance.cpp)
amc_add_bench_tool(numeric_ik_sweep numeric_ik_sweep.cpp)
amc_add_bench_tool(bench_kinematics bench_kinematics.cpp)
target_link_libraries(bench_kinematics PRIVATE benchmark::benchmark)

amc_add_bench_tool(m2_acceptance m2_acceptance.cpp)
amc_add_bench_tool(bench_collision bench_collision.cpp)
target_link_libraries(bench_collision PRIVATE benchmark::benchmark)
amc_add_bench_tool(m3_queries m3_queries.cpp)
amc_add_bench_tool(m3_sequence m3_sequence.cpp)
amc_add_bench_tool(kitchen_shelf_reach kitchen_shelf_reach.cpp)

# M4/M5
amc_add_bench_tool(m4_acceptance m4_acceptance.cpp)
target_link_libraries(m4_acceptance PRIVATE amc_dynamics_test_support)
amc_add_bench_tool(bench_dynamics bench_dynamics.cpp)
target_link_libraries(bench_dynamics PRIVATE amc_dynamics_test_support benchmark::benchmark)
amc_add_bench_tool(m5_acceptance m5_acceptance.cpp)
target_link_libraries(m5_acceptance PRIVATE amc_dynamics_test_support)
# M6
amc_add_bench_tool(m6_acceptance m6_acceptance.cpp)
target_link_libraries(m6_acceptance PRIVATE amc_control_test_support)
