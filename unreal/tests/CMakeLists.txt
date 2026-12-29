# Tests for the parts of the Unreal plugin that do not need Unreal: the unit and frame boundary
# (FlightweaveUnits.h) and the conversion of orders for a pilot (FlightweavePilot.h). Nothing
# that includes an engine header is compiled here.
#
# On its own, as CI runs it:
#
#   cmake -S unreal/tests -B build-unreal -DCMAKE_BUILD_TYPE=Release
#   cmake --build build-unreal --config Release
#   ctest --test-dir build-unreal -C Release
#
# packages the plugin with tools/package_unreal.py and compiles the core and the two boundary
# headers FROM THE PACKAGE, the core file by file under Unreal's compiler rules, so the
# packaging script is checked too. Needs Python 3.8 or newer.
#
# As part of the top-level build (tests/CMakeLists.txt adds this directory) the same tests are
# compiled against the repository's own flightweave target and headers instead, with no
# packaging step; the packaging test is added only if Python is there.
cmake_minimum_required(VERSION 3.21)

set(REPO ${CMAKE_CURRENT_LIST_DIR}/../..)
set(unreal_test_sources test_flight.cpp test_pilot.cpp test_units.cpp)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  project(flightweave_unreal_tests LANGUAGES CXX)
  set(CMAKE_CXX_EXTENSIONS OFF)
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)

  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  file(GLOB_RECURSE inputs CONFIGURE_DEPENDS ${REPO}/core/src/* ${REPO}/core/include/*
    ${REPO}/unreal/Flightweave/* ${REPO}/tools/package_unreal.py)
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${inputs})
  execute_process(
    COMMAND ${Python3_EXECUTABLE} ${REPO}/tools/package_unreal.py ${CMAKE_BINARY_DIR}/Plugins
    COMMAND_ERROR_IS_FATAL ANY)
  set(PLUGIN ${CMAKE_BINARY_DIR}/Plugins/Flightweave/Source)

  # Stands in for the one Unreal header that the packaged core includes.
  file(CONFIGURE OUTPUT ${CMAKE_BINARY_DIR}/stub/HAL/Platform.h
    CONTENT "#pragma once\n#define DLLEXPORT\n#define DLLIMPORT\n")

  if(MSVC)
    string(REPLACE "/EHsc" "" CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS}")
    set(warnings /W4 /WX /permissive-)
    set(strict /GR- /fp:precise)
  else()
    set(warnings -Wall -Wextra -Wshadow -Wconversion -Wsign-conversion -Werror)
    set(strict -fno-exceptions -fno-rtti -ffp-contract=off)
  endif()

  # One translation unit per source, as FlightweaveCore.Build.cs asks of Unreal (bUseUnity =
  # false). The merged build is checked by the top-level project (flightweave_unity_check).
  file(GLOB core ${PLUGIN}/FlightweaveCore/Private/Core/*.cpp)
  add_library(plugin_core STATIC ${core})
  target_include_directories(plugin_core PUBLIC ${PLUGIN}/FlightweaveCore/Public
    ${PLUGIN}/FlightweaveRuntime/Public ${CMAKE_BINARY_DIR}/stub)
  # The capacities are the ones FlightweaveCore.Build.cs gives every Unreal module.
  file(READ ${PLUGIN}/FlightweaveCore/FlightweaveCore.Build.cs rules)
  string(REGEX MATCH "FLIGHTWEAVE_MAX_AGENTS=[0-9]+" max_agents "${rules}")
  string(REGEX MATCH "FLIGHTWEAVE_MAX_GROUPS=[0-9]+" max_groups "${rules}")
  if(NOT max_agents OR NOT max_groups)
    message(FATAL_ERROR "FlightweaveCore.Build.cs no longer states the capacities")
  endif()
  target_compile_definitions(plugin_core PUBLIC FLIGHTWEAVE_API=DLLEXPORT ${max_agents} ${max_groups})
  target_compile_options(plugin_core PRIVATE ${warnings} ${strict})
  if(MSVC)
    target_compile_definitions(plugin_core PRIVATE _HAS_EXCEPTIONS=0)  # as Unreal does
  endif()

  # Catch2 needs exceptions; the packaged core above is still compiled without them.
  find_package(Catch2 3 QUIET)
  if(NOT Catch2_FOUND)
    include(FetchContent)
    set(FLIGHTWEAVE_CATCH2_URL
      https://github.com/catchorg/Catch2/archive/refs/tags/v3.16.1.tar.gz
      CACHE STRING "URL of the Catch2 v3.16.1 source archive")
    # Keywords newer than the declared minimum (3.24, 3.25) only where CMake knows them; an
    # older one reads them as part of URL_HASH and stops. As in tests/CMakeLists.txt.
    set(catch2_options "")
    if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.24)
      list(APPEND catch2_options DOWNLOAD_EXTRACT_TIMESTAMP ON)
    endif()
    if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.25)
      list(APPEND catch2_options SYSTEM)
    endif()
    FetchContent_Declare(Catch2
      URL ${FLIGHTWEAVE_CATCH2_URL}
      URL_HASH SHA256=d16bd1b8b2364918bd472cb216394acb93bde6784890df0d91bccfb3f28d777d
      ${catch2_options})
    if(MSVC)
      set(saved_flags "${CMAKE_CXX_FLAGS}")
      set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} /EHsc")
    endif()
    FetchContent_MakeAvailable(Catch2)
    if(MSVC)
      set(CMAKE_CXX_FLAGS "${saved_flags}")
    endif()
    if(CMAKE_VERSION VERSION_LESS 3.25)
      get_target_property(catch2_includes Catch2 INTERFACE_INCLUDE_DIRECTORIES)
      set_target_properties(Catch2 PROPERTIES
        INTERFACE_SYSTEM_INCLUDE_DIRECTORIES "${catch2_includes}")
    endif()
    list(APPEND CMAKE_MODULE_PATH ${Catch2_SOURCE_DIR}/extras)
  endif()
  enable_testing()
  include(Catch)

  add_executable(flightweave_unreal_tests ${unreal_test_sources})
  target_link_libraries(flightweave_unreal_tests PRIVATE plugin_core Catch2::Catch2WithMain)
  target_compile_options(flightweave_unreal_tests PRIVATE ${warnings})
  if(MSVC)
    target_compile_options(flightweave_unreal_tests PRIVATE /EHsc)
  endif()
else()
  # Inside the top-level build: Catch2 and the warning flags come from there.
  add_executable(flightweave_unreal_tests ${unreal_test_sources})
  target_include_directories(flightweave_unreal_tests PRIVATE
    ${REPO}/unreal/Flightweave/Source/FlightweaveRuntime/Public)
  target_link_libraries(flightweave_unreal_tests PRIVATE
    flightweave::flightweave flightweave_warnings Catch2::Catch2WithMain)
  find_package(Python3 QUIET COMPONENTS Interpreter)
endif()

catch_discover_tests(flightweave_unreal_tests TEST_PREFIX "unreal: ")
if(Python3_FOUND)
  add_test(NAME "unreal: Packaging again keeps raised capacities" COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test_package.py ${REPO}/tools/package_unreal.py)
endif()
