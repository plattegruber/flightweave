# Catch2 v3: an installed copy if the consumer has one, else the pinned download.
find_package(Catch2 3 QUIET)
if(NOT Catch2_FOUND)
  include(FetchContent)
  # Where the pinned archive comes from; a file:// URL of the same archive builds offline.
  set(FLIGHTWEAVE_CATCH2_URL https://github.com/catchorg/Catch2/archive/refs/tags/v3.16.1.tar.gz
    CACHE STRING "URL of the Catch2 v3.16.1 source archive")
  # DOWNLOAD_EXTRACT_TIMESTAMP came with CMake 3.24 and SYSTEM with 3.25. An older CMake
  # reads an unknown keyword as one more value of URL_HASH and stops, so each is given only
  # where it is known (the declared minimum is 3.21).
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
  # The test framework needs exceptions; the library under test is still built without.
  if(MSVC)
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} /EHsc")
  endif()
  FetchContent_MakeAvailable(Catch2)
  if(CMAKE_VERSION VERSION_LESS 3.25)
    # What SYSTEM does: Catch2's headers are not held to this project's warning flags.
    get_target_property(catch2_includes Catch2 INTERFACE_INCLUDE_DIRECTORIES)
    set_target_properties(Catch2 PROPERTIES
      INTERFACE_SYSTEM_INCLUDE_DIRECTORIES "${catch2_includes}")
  endif()
  list(APPEND CMAKE_MODULE_PATH ${Catch2_SOURCE_DIR}/extras)
elseif(MSVC)
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} /EHsc")
endif()
include(Catch)

# Every tests/test_*.cpp is one translation unit of the test program.
file(GLOB test_sources CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/test_*.cpp)
if(test_sources)
  add_executable(flightweave_tests ${test_sources})
  target_link_libraries(flightweave_tests PRIVATE
    flightweave::flightweave flightweave_warnings Catch2::Catch2WithMain)
  if(TARGET flightweave_host)
    target_link_libraries(flightweave_tests PRIVATE flightweave_host)
  endif()
  # Some tests look at the internal modules directly.
  target_include_directories(flightweave_tests PRIVATE ${PROJECT_SOURCE_DIR}/core/src)
  target_compile_definitions(flightweave_tests PRIVATE
    FLIGHTWEAVE_FIXTURE_DIR="${PROJECT_SOURCE_DIR}/fixtures")
  # Some tests work a value out themselves and compare it with the core's bit for bit, so they
  # must round as the core does. Clang fuses a * b + c by default where the machine can (Apple
  # silicon), and the core is built without that.
  if(NOT MSVC)
    target_compile_options(flightweave_tests PRIVATE -ffp-contract=off)
  endif()
  catch_discover_tests(flightweave_tests)
endif()

# No heap allocation inside step(). Its own program: it replaces the global operator new and
# operator delete to count what happens while flightweave::step is on the stack, and flies
# the 30-drone school (baseline, crossing, crossing with the debug sink) on the reference host.
if(TARGET flightweave_host)
  add_executable(flightweave_no_allocation no_allocation.cpp)
  target_link_libraries(flightweave_no_allocation PRIVATE flightweave_host flightweave_warnings)
  target_compile_definitions(flightweave_no_allocation PRIVATE
    FLIGHTWEAVE_FIXTURE_DIR="${PROJECT_SOURCE_DIR}/fixtures")
  if(MSVC)
    target_compile_options(flightweave_no_allocation PRIVATE /EHsc)
  endif()
  add_test(NAME no_allocation.step_school COMMAND flightweave_no_allocation)
  set_tests_properties(no_allocation.step_school PROPERTIES TIMEOUT 600)
endif()

# The crowded benchmark scenes, flown and judged (crowded_flight.cpp), the swept clearance kept.
#
# Each of these is ONE pinned flight, not a promise for its agent count. The scene is chaotic:
# moved by a millimetre it is another flight, and of nine counts at eight shifts each some
# still end with a member shut in between berths that are held (docs/benchmark.md, "Failure
# found", has the distribution). Hence three kinds of test:
#   arrives_*   flights in which members used to strand, before the route round taken berths
#               or (the shifted ones) with it but before the stand-off: all arrive.
#   honest_*    flights in which members still strand: each must say so (Blocked, host_assist,
#               the agent in its way) and have stopped, and clearance must hold.
#   exchange_*  the same flights with the host's remedy, handing berths on: all arrive.
# If a change to the core moves a flight from one kind to the other, fly the distribution again
# (crowded_flight N --honest --shift S) before touching the list.
#
# The label "slow" marks the scenes of 120 agents and more (under a minute each in a Release
# build; ctest -LE slow leaves them out). The timeouts are for a sanitizer build on a slow
# machine.
if(TARGET flightweave_host)
  add_executable(flightweave_crowded_flight crowded_flight.cpp
    ${PROJECT_SOURCE_DIR}/bench/scenarios.cpp)
  target_include_directories(flightweave_crowded_flight PRIVATE ${PROJECT_SOURCE_DIR}/bench)
  target_link_libraries(flightweave_crowded_flight PRIVATE flightweave_host flightweave_warnings)
  if(MSVC)
    target_compile_options(flightweave_crowded_flight PRIVATE /EHsc)
  endif()
  function(crowded_test name labels timeout)
    add_test(NAME crowded.${name} COMMAND flightweave_crowded_flight ${ARGN})
    set_tests_properties(crowded.${name} PROPERTIES LABELS "${labels}" TIMEOUT ${timeout})
  endfunction()
  crowded_test(arrives_86 crowded 1800 86)
  crowded_test(arrives_88 crowded 1800 88)
  crowded_test(arrives_88_shifted crowded 1800 88 --shift 0.001)
  crowded_test(honest_86_shifted crowded 1800 86 --honest --shift -0.01)
  crowded_test(exchange_86_shifted crowded 1800 86 --exchange --shift -0.01)
  # Order independence where the route is at work, and in the shifted flight the stand-off and
  # the squeeze as well: flown again with the snapshot arrays shuffled every tick.
  crowded_test(shuffled_88 crowded 1800 88 --shuffle)
  crowded_test(shuffled_88_shifted crowded 1800 88 --shuffle --shift 0.001)
  # An agent that is backing out of a stand-off is sent somewhere else: it goes there.
  crowded_test(retarget_88_shifted crowded 1800 88 --retarget --shift 0.001)
  foreach(count 120 200 256)
    crowded_test(arrives_${count} "crowded;slow" 3600 ${count})
  endforeach()
  crowded_test(arrives_256_shifted "crowded;slow" 3600 256 --shift 0.01)
  crowded_test(honest_140 "crowded;slow" 3600 140 --honest)
  crowded_test(honest_240 "crowded;slow" 3600 240 --honest)
  crowded_test(exchange_140 "crowded;slow" 3600 140 --exchange)
endif()

# No result changes (state_hashes.cpp): Memory, orders and decisions of every tick of a broad
# set of scenes, hashed and compared with values pinned in the source. An optimisation of the
# core must pass; a change that is meant to alter decisions records new pins, after the
# acceptance cases and the crowded distribution have been flown. Off x86-64 GCC and Clang the
# scenes are flown and reported as skipped (exit code 77): the library promises identical bits
# for one build only.
if(TARGET flightweave_host)
  add_executable(flightweave_state_hashes state_hashes.cpp
    ${PROJECT_SOURCE_DIR}/bench/scenarios.cpp)
  target_include_directories(flightweave_state_hashes PRIVATE ${PROJECT_SOURCE_DIR}/bench)
  target_link_libraries(flightweave_state_hashes PRIVATE flightweave_host flightweave_warnings)
  target_compile_definitions(flightweave_state_hashes PRIVATE
    FLIGHTWEAVE_FIXTURE_DIR="${PROJECT_SOURCE_DIR}/fixtures")
  if(MSVC)
    target_compile_options(flightweave_state_hashes PRIVATE /EHsc)
  endif()
  foreach(set acceptance crowds mixed slow)
    add_test(NAME state_hashes.${set} COMMAND flightweave_state_hashes --set ${set})
    set_tests_properties(state_hashes.${set} PROPERTIES
      LABELS "state_hashes" TIMEOUT 3600 SKIP_RETURN_CODE 77)
  endforeach()
  set_tests_properties(state_hashes.slow PROPERTIES LABELS "state_hashes;slow")
endif()

# The certified way out of a corridor (core/src/retreat.h) against densely sampled truth, with
# everything done that it allows for (retreat_property.cpp). honest and calm must find nothing. In
# the others the certificate is told something better than the truth, and must be found out: they
# test the test.
add_executable(flightweave_retreat_property retreat_property.cpp)
target_include_directories(flightweave_retreat_property PRIVATE ${PROJECT_SOURCE_DIR}/core/src)
target_link_libraries(flightweave_retreat_property PRIVATE
  flightweave::flightweave flightweave_warnings)
if(NOT MSVC)
  target_compile_options(flightweave_retreat_property PRIVATE -ffp-contract=off)
endif()
add_test(NAME retreat_property.honest COMMAND flightweave_retreat_property --cases 5000)
add_test(NAME retreat_property.calm COMMAND flightweave_retreat_property --cases 5000 --calm)
foreach(belief less-uncertainty no-tilt prompt-pilot no-spin wider-funnel stronger-brake
    brake-as-push steady-brake)
  add_test(NAME retreat_property.finds_${belief}
    COMMAND flightweave_retreat_property --cases 4000 --belief ${belief})
endforeach()
# The same of whole approaches, orders cut at random moments.
add_test(NAME retreat_property.flights COMMAND flightweave_retreat_property --flights 400)
add_test(NAME retreat_property.flights_uneven
  COMMAND flightweave_retreat_property --flights 400 --uneven)
add_test(NAME retreat_property.flights_uneven_with_gaps
  COMMAND flightweave_retreat_property --flights 400 --from 10000 --uneven --lost 0.15)
add_test(NAME retreat_property.flights_with_gaps
  COMMAND flightweave_retreat_property --flights 400 --lost 0.15)
add_test(NAME retreat_property.flights_mostly_gaps
  COMMAND flightweave_retreat_property --flights 300 --from 50000 --lost 0.55)
add_test(NAME retreat_property.finds_push
  COMMAND flightweave_retreat_property --flights 60 --push 1.5)
add_test(NAME retreat_property.finds_delay
  COMMAND flightweave_retreat_property --flights 60 --delay 0.3)

# The JetSelect example has its own test program, built with it
# (-DFLIGHTWEAVE_BUILD_JETSELECT_EXAMPLE=ON): the drone loader, the rigid-body integration
# and the pilot. It is the only test code that links jetselect.
if(TARGET flightweave_jetselect_host)
  file(GLOB jetselect_test_sources CONFIGURE_DEPENDS
    ${PROJECT_SOURCE_DIR}/examples/jetselect/tests/test_*.cpp)
  if(jetselect_test_sources)
    add_executable(flightweave_jetselect_tests ${jetselect_test_sources})
    target_link_libraries(flightweave_jetselect_tests PRIVATE
      flightweave_jetselect_host flightweave_warnings Catch2::Catch2WithMain)
    target_compile_definitions(flightweave_jetselect_tests PRIVATE
      FLIGHTWEAVE_FIXTURE_DIR="${PROJECT_SOURCE_DIR}/fixtures")
    catch_discover_tests(flightweave_jetselect_tests)
  endif()
endif()

# The engine-free half of the Unreal integration example has its own tests (and its own CMake
# project, which CI also builds alone, from the packaged plugin). Here they join this build.
option(FLIGHTWEAVE_BUILD_UNREAL_TESTS "Build the engine-free tests of the Unreal example" ON)
if(FLIGHTWEAVE_BUILD_UNREAL_TESTS AND EXISTS ${PROJECT_SOURCE_DIR}/unreal/tests/CMakeLists.txt)
  add_subdirectory(${PROJECT_SOURCE_DIR}/unreal/tests ${PROJECT_BINARY_DIR}/unreal-tests)
endif()
