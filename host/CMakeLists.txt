# The reference host: scenario loader, acceleration-limited simulator, swept clearance
# checker, acceptance evaluation and traces. It is NOT part of the core: it may use the whole
# standard library, and it sees flightweave only through the public headers.
add_library(flightweave_host STATIC
  src/acceptance.cpp
  src/cases.cpp
  src/clearance.cpp
  src/coordinator.cpp
  src/docking.cpp
  src/docking_check.cpp
  src/docking_scenes.cpp
  src/docking_standin.cpp
  src/docking_trials.cpp
  src/intercept.cpp
  src/json.cpp
  src/mission.cpp
  src/pilot.cpp
  src/reassign.cpp
  src/scenario.cpp
  src/simulator.cpp
  src/trace.cpp)
target_include_directories(flightweave_host PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_features(flightweave_host PUBLIC cxx_std_20)
target_link_libraries(flightweave_host
  PUBLIC flightweave::flightweave
  PRIVATE $<BUILD_INTERFACE:flightweave_warnings>)
if(MSVC)
  target_compile_options(flightweave_host PRIVATE /EHsc)
endif()
