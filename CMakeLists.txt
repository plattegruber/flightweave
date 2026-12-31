cmake_minimum_required(VERSION 3.21)
project(flightweave VERSION 0.1.0 LANGUAGES CXX)
set(CMAKE_CXX_EXTENSIONS OFF)

option(FLIGHTWEAVE_BUILD_TESTS "Build the contract and acceptance tests" ${PROJECT_IS_TOP_LEVEL})
option(FLIGHTWEAVE_BUILD_BENCHMARKS "Build the benchmark, along with the tests" OFF)
option(FLIGHTWEAVE_BUILD_EXAMPLES "Build the headless examples and the scenario runner" ${PROJECT_IS_TOP_LEVEL})
option(FLIGHTWEAVE_BUILD_JETSELECT_EXAMPLE "Build the JetSelect-driven example (needs jetselect)" OFF)
option(FLIGHTWEAVE_CHECK_HEADERS "Compile every public and internal header on its own" ${PROJECT_IS_TOP_LEVEL})
set(FLIGHTWEAVE_MAX_AGENTS 256 CACHE STRING "Compile-time agent capacity of Memory")
set(FLIGHTWEAVE_MAX_GROUPS 32 CACHE STRING "Compile-time group capacity of Memory")
# The core never links jetselect. Only the JetSelect-driven example does (and, later, the
# release C adapter target). The consumer may supply a checkout; otherwise the pinned revision
# is fetched.
set(FLIGHTWEAVE_JETSELECT_SOURCE_DIR "" CACHE PATH
  "Local jetselect checkout for the JetSelect example; empty fetches the pinned revision")
set(FLIGHTWEAVE_JETSELECT_REVISION 545b50dc4428a94191fae0e29b6f864b791f1b18 CACHE STRING
  "jetselect revision the JetSelect example is pinned to")

# CMake turns MSVC exceptions on globally. We choose per target instead.
if(MSVC)
  string(REPLACE "/EHsc" "" CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS}")
  string(REPLACE "/GR" "" CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS}")
endif()

# Warnings used by everything we own.
add_library(flightweave_warnings INTERFACE)
if(MSVC)
  target_compile_options(flightweave_warnings INTERFACE /W4 /WX /permissive-)
else()
  target_compile_options(flightweave_warnings INTERFACE
    -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wsign-conversion -Werror)
endif()

# Unreal's compiler rules: no exceptions, no RTTI. Plus predictable floating point.
add_library(flightweave_strict INTERFACE)
target_link_libraries(flightweave_strict INTERFACE flightweave_warnings)
if(MSVC)
  target_compile_options(flightweave_strict INTERFACE /GR- /fp:precise)
  target_compile_definitions(flightweave_strict INTERFACE _HAS_EXCEPTIONS=0)
else()
  target_compile_options(flightweave_strict INTERFACE
    -fno-exceptions -fno-rtti -ffp-contract=off)
endif()

# One file per internal module; see docs/design.md, "Module split".
set(FLIGHTWEAVE_SOURCES
  ${PROJECT_SOURCE_DIR}/core/src/approach.cpp
  ${PROJECT_SOURCE_DIR}/core/src/arena.cpp
  ${PROJECT_SOURCE_DIR}/core/src/arrival.cpp
  ${PROJECT_SOURCE_DIR}/core/src/assign.cpp
  ${PROJECT_SOURCE_DIR}/core/src/berth.cpp
  ${PROJECT_SOURCE_DIR}/core/src/bounds.cpp
  ${PROJECT_SOURCE_DIR}/core/src/candidates.cpp
  ${PROJECT_SOURCE_DIR}/core/src/canonical.cpp
  ${PROJECT_SOURCE_DIR}/core/src/describe.cpp
  ${PROJECT_SOURCE_DIR}/core/src/detour.cpp
  ${PROJECT_SOURCE_DIR}/core/src/diagnostics.cpp
  ${PROJECT_SOURCE_DIR}/core/src/dock.cpp
  ${PROJECT_SOURCE_DIR}/core/src/dodge.cpp
  ${PROJECT_SOURCE_DIR}/core/src/flock.cpp
  ${PROJECT_SOURCE_DIR}/core/src/giveway.cpp
  ${PROJECT_SOURCE_DIR}/core/src/hashing.cpp
  ${PROJECT_SOURCE_DIR}/core/src/match.cpp
  ${PROJECT_SOURCE_DIR}/core/src/planning_limits.cpp
  ${PROJECT_SOURCE_DIR}/core/src/membership.cpp
  ${PROJECT_SOURCE_DIR}/core/src/memory.cpp
  ${PROJECT_SOURCE_DIR}/core/src/orders.cpp
  ${PROJECT_SOURCE_DIR}/core/src/path.cpp
  ${PROJECT_SOURCE_DIR}/core/src/pilot.cpp
  ${PROJECT_SOURCE_DIR}/core/src/preferred.cpp
  ${PROJECT_SOURCE_DIR}/core/src/progress.cpp
  ${PROJECT_SOURCE_DIR}/core/src/resolve.cpp
  ${PROJECT_SOURCE_DIR}/core/src/retreat.cpp
  ${PROJECT_SOURCE_DIR}/core/src/room.cpp
  ${PROJECT_SOURCE_DIR}/core/src/roster.cpp
  ${PROJECT_SOURCE_DIR}/core/src/route.cpp
  ${PROJECT_SOURCE_DIR}/core/src/select.cpp
  ${PROJECT_SOURCE_DIR}/core/src/sides.cpp
  ${PROJECT_SOURCE_DIR}/core/src/socket.cpp
  ${PROJECT_SOURCE_DIR}/core/src/step.cpp
  ${PROJECT_SOURCE_DIR}/core/src/sweep.cpp
  ${PROJECT_SOURCE_DIR}/core/src/travel.cpp
  ${PROJECT_SOURCE_DIR}/core/src/validate.cpp)
add_library(flightweave STATIC ${FLIGHTWEAVE_SOURCES})
add_library(flightweave::flightweave ALIAS flightweave)
target_include_directories(flightweave PUBLIC core/include)
target_compile_features(flightweave PUBLIC cxx_std_20)
target_compile_definitions(flightweave PUBLIC
  FLIGHTWEAVE_MAX_AGENTS=${FLIGHTWEAVE_MAX_AGENTS}
  FLIGHTWEAVE_MAX_GROUPS=${FLIGHTWEAVE_MAX_GROUPS})
target_link_libraries(flightweave PRIVATE $<BUILD_INTERFACE:flightweave_strict>)

# Every header must compile on its own under Unreal's compiler rules: the public ones as a
# consumer sees them, the internal ones as the tests include them.
if(FLIGHTWEAVE_CHECK_HEADERS)
  file(GLOB public_headers CONFIGURE_DEPENDS RELATIVE ${PROJECT_SOURCE_DIR}/core/include
    ${PROJECT_SOURCE_DIR}/core/include/flightweave/*.h)
  file(GLOB internal_headers CONFIGURE_DEPENDS RELATIVE ${PROJECT_SOURCE_DIR}/core/src
    ${PROJECT_SOURCE_DIR}/core/src/*.h)
  set(header_checks)
  foreach(header ${public_headers} ${internal_headers})
    string(MAKE_C_IDENTIFIER ${header} id)
    set(source ${CMAKE_CURRENT_BINARY_DIR}/header_checks/${id}.cpp)
    file(CONFIGURE OUTPUT ${source} CONTENT "#include \"${header}\"\n")
    list(APPEND header_checks ${source})
  endforeach()
  add_library(flightweave_header_checks OBJECT ${header_checks})
  target_include_directories(flightweave_header_checks PRIVATE ${PROJECT_SOURCE_DIR}/core/src)
  target_link_libraries(flightweave_header_checks PRIVATE flightweave::flightweave flightweave_strict)

  # The core must also compile as ONE translation unit: UnrealBuildTool merges a module's
  # sources by default, and other consumers build jumbo files too. Two helpers of one name in
  # the unnamed namespaces of two modules would break that and nothing else, so it is built
  # here, under the same flags, and never linked.
  add_library(flightweave_unity_check OBJECT ${FLIGHTWEAVE_SOURCES})
  set_target_properties(flightweave_unity_check PROPERTIES
    UNITY_BUILD ON UNITY_BUILD_BATCH_SIZE 0)
  target_include_directories(flightweave_unity_check PRIVATE ${PROJECT_SOURCE_DIR}/core/include)
  target_compile_features(flightweave_unity_check PRIVATE cxx_std_20)
  target_compile_definitions(flightweave_unity_check PRIVATE
    FLIGHTWEAVE_MAX_AGENTS=${FLIGHTWEAVE_MAX_AGENTS}
    FLIGHTWEAVE_MAX_GROUPS=${FLIGHTWEAVE_MAX_GROUPS})
  target_link_libraries(flightweave_unity_check PRIVATE flightweave_strict)
endif()

# jetselect, for the JetSelect-driven example only. Its own tests and examples stay off, and
# its strict flags are private to it, so nothing leaks either way.
if(FLIGHTWEAVE_BUILD_JETSELECT_EXAMPLE AND NOT TARGET jetselect::jetselect)
  set(JETSELECT_BUILD_TESTS OFF CACHE BOOL "" FORCE)
  set(JETSELECT_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
  if(FLIGHTWEAVE_JETSELECT_SOURCE_DIR)
    add_subdirectory(${FLIGHTWEAVE_JETSELECT_SOURCE_DIR}
      ${CMAKE_CURRENT_BINARY_DIR}/jetselect EXCLUDE_FROM_ALL)
  else()
    include(FetchContent)
    FetchContent_Declare(jetselect
      GIT_REPOSITORY https://github.com/plattegruber/jetselect.git
      GIT_TAG ${FLIGHTWEAVE_JETSELECT_REVISION})
    FetchContent_MakeAvailable(jetselect)
  endif()
endif()

if(FLIGHTWEAVE_BUILD_TESTS OR FLIGHTWEAVE_BUILD_EXAMPLES OR FLIGHTWEAVE_BUILD_JETSELECT_EXAMPLE
   OR FLIGHTWEAVE_BUILD_BENCHMARKS)
  enable_testing()
endif()
# The directories below are added as they come into being; the skeleton configures without them.
# examples/CMakeLists.txt builds the JetSelect-driven example only when
# FLIGHTWEAVE_BUILD_JETSELECT_EXAMPLE is on, linking flightweave::flightweave jetselect::jetselect.
# The reference host: an acceleration-limited simulator, scenario loader and clearance checker
# shared by the examples and the acceptance tests. Not part of the core.
if((FLIGHTWEAVE_BUILD_TESTS OR FLIGHTWEAVE_BUILD_EXAMPLES OR FLIGHTWEAVE_BUILD_JETSELECT_EXAMPLE)
   AND EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/host/CMakeLists.txt)
  add_subdirectory(host)
endif()
if((FLIGHTWEAVE_BUILD_EXAMPLES OR FLIGHTWEAVE_BUILD_JETSELECT_EXAMPLE)
   AND EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/examples/CMakeLists.txt)
  add_subdirectory(examples)
endif()
if(FLIGHTWEAVE_BUILD_BENCHMARKS AND EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/bench/CMakeLists.txt)
  add_subdirectory(bench)
endif()
if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/tools/CMakeLists.txt)
  add_subdirectory(tools)
endif()
if(FLIGHTWEAVE_BUILD_TESTS AND EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/tests/CMakeLists.txt)
  add_subdirectory(tests)
endif()
