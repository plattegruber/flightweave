# The benchmark (docs/benchmark.md): flightweave::step alone, timed over whole scenarios that
# the reference host flies. Built when FLIGHTWEAVE_BUILD_BENCHMARKS is ON. Not part of the
# core: it uses the standard library, exceptions and the heap freely, and replaces the global
# operator new in its own binary to count what step() allocates.
if(NOT TARGET flightweave_host)
  add_subdirectory(${PROJECT_SOURCE_DIR}/host ${CMAKE_CURRENT_BINARY_DIR}/host)
endif()

add_executable(flightweave_benchmark benchmark.cpp scenarios.cpp)
target_link_libraries(flightweave_benchmark PRIVATE flightweave_host flightweave_warnings)
if(MSVC)
  target_compile_options(flightweave_benchmark PRIVATE /EHsc)
endif()

# What the report names: the compiler and the flags the core was built with.
string(TOUPPER "${CMAKE_BUILD_TYPE}" bench_build_type)
get_target_property(bench_strict_flags flightweave_strict INTERFACE_COMPILE_OPTIONS)
string(REPLACE ";" " " bench_strict_flags "${bench_strict_flags}")
string(STRIP "${CMAKE_CXX_FLAGS} ${CMAKE_CXX_FLAGS_${bench_build_type}} -std=c++20 ${bench_strict_flags}"
  bench_flags)
target_compile_definitions(flightweave_benchmark PRIVATE
  FLIGHTWEAVE_BENCH_COMPILER="${CMAKE_CXX_COMPILER_ID} ${CMAKE_CXX_COMPILER_VERSION}"
  FLIGHTWEAVE_BENCH_BUILD_TYPE="${CMAKE_BUILD_TYPE}"
  FLIGHTWEAVE_BENCH_FLAGS="${bench_flags}")

# A short run under ctest (label: benchmark): the smallest sparse case once. It fails on a
# rejected tick or on a heap allocation inside step() after the first tick; it asserts no
# timing. It is registered whenever the benchmark is built, with or without the test suite
# (FLIGHTWEAVE_BUILD_TESTS): the top-level file enables testing for this directory.
add_test(NAME benchmark.smoke
  COMMAND flightweave_benchmark --agents 30 --case sparse --repeat 1)
set_tests_properties(benchmark.smoke PROPERTIES LABELS benchmark TIMEOUT 600)
