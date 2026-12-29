# The JetSelect-driven example: Acceptance A01 with every drone a rigid body flown by
# jetselect. Built only with -DFLIGHTWEAVE_BUILD_JETSELECT_EXAMPLE=ON; the top-level
# CMakeLists.txt then provides jetselect::jetselect (a consumer's checkout, or the pinned
# revision fetched). The core never links jetselect: only the two targets below do.

# Which jetselect this is, for the runner's first line: the checkout's own HEAD when it has
# one, else the pinned revision that was fetched.
if(FLIGHTWEAVE_JETSELECT_SOURCE_DIR)
  set(jetselect_dir ${FLIGHTWEAVE_JETSELECT_SOURCE_DIR})
  set(jetselect_origin "consumer checkout")
else()
  set(jetselect_dir ${jetselect_SOURCE_DIR})
  set(jetselect_origin "fetched")
endif()
set(jetselect_built_from "")
find_package(Git QUIET)
if(GIT_FOUND AND jetselect_dir)
  execute_process(COMMAND ${GIT_EXECUTABLE} -C ${jetselect_dir} rev-parse HEAD
    OUTPUT_VARIABLE jetselect_built_from OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET RESULT_VARIABLE jetselect_git_result)
  if(NOT jetselect_git_result EQUAL 0)
    set(jetselect_built_from "")
  endif()
endif()
if(NOT jetselect_built_from)
  if(FLIGHTWEAVE_JETSELECT_SOURCE_DIR)
    set(jetselect_built_from "unknown revision")
  else()
    set(jetselect_built_from ${FLIGHTWEAVE_JETSELECT_REVISION})
  endif()
endif()
if(jetselect_built_from STREQUAL FLIGHTWEAVE_JETSELECT_REVISION)
  set(jetselect_built_from "${jetselect_built_from} (${jetselect_origin}, the pinned revision)")
else()
  message(WARNING "flightweave: the JetSelect example is pinned to jetselect "
    "${FLIGHTWEAVE_JETSELECT_REVISION} but is being built against ${jetselect_built_from}")
  set(jetselect_built_from
    "${jetselect_built_from} (${jetselect_origin}, NOT the pinned ${FLIGHTWEAVE_JETSELECT_REVISION})")
endif()
# Written to a header: the text has spaces and brackets a command line would mangle.
file(CONFIGURE OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/generated/jetselect_built_from.h
  CONTENT "#define FLIGHTWEAVE_JETSELECT_BUILT_FROM \"${jetselect_built_from}\"\n")

# The drone of fixtures/hardware.json as a jetselect::Ship, rigid-body integration of the
# nozzle forces, and the pilot that puts both behind the reference host's Pilot seam.
add_library(flightweave_jetselect_host STATIC
  drone.cpp
  pilot.cpp
  rigid_body.cpp)
target_include_directories(flightweave_jetselect_host PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_features(flightweave_jetselect_host PUBLIC cxx_std_20)
target_link_libraries(flightweave_jetselect_host
  PUBLIC flightweave_host jetselect::jetselect
  PRIVATE $<BUILD_INTERFACE:flightweave_warnings>)
if(MSVC)
  target_compile_options(flightweave_jetselect_host PRIVATE /EHsc)
endif()

add_executable(flightweave_school_jetselect school_jetselect.cpp)
target_link_libraries(flightweave_school_jetselect PRIVATE
  flightweave_jetselect_host flightweave_warnings)
target_compile_definitions(flightweave_school_jetselect PRIVATE
  FLIGHTWEAVE_SCHOOL_FIXTURE="${PROJECT_SOURCE_DIR}/fixtures/school.json"
  FLIGHTWEAVE_HARDWARE_FIXTURE="${PROJECT_SOURCE_DIR}/fixtures/hardware.json")
target_include_directories(flightweave_school_jetselect PRIVATE
  ${CMAKE_CURRENT_BINARY_DIR}/generated)
if(MSVC)
  target_compile_options(flightweave_school_jetselect PRIVATE /EHsc)
endif()

# A01 once more, through JetSelect (label: acceptance). The same two runs as on the
# reference host: the baseline alone, and the crossing with '--shift auto', which sweeps the
# intruder through the JetSelect baseline and adds the intercepting run if it is needed.
add_test(NAME acceptance.a01_school_jetselect_baseline COMMAND flightweave_school_jetselect)
add_test(NAME acceptance.a01_school_jetselect_crossing
  COMMAND flightweave_school_jetselect --crossing --shift auto)
set_tests_properties(
  acceptance.a01_school_jetselect_baseline acceptance.a01_school_jetselect_crossing
  PROPERTIES LABELS acceptance TIMEOUT 900)
