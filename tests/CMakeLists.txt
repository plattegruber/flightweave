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

# The crowded benchmark scenes, flown and judged (crowded_flight.cpp): every agent arrives and
# holds, and the swept clearance is kept. 86 and 88 are the counts at which late members
# used to strand in front of a school whose berths were taken. The larger scenes take longer
# and carry the label "slow" (ctest -LE slow leaves them out). At 140 a pair still ends in a
# pocket of the school: there the run must say so (Blocked, host_assist), and the host's
# remedy, handing the berths on, must bring everyone home.
if(TARGET flightweave_host)
  add_executable(flightweave_crowded_flight crowded_flight.cpp
    ${PROJECT_SOURCE_DIR}/bench/scenarios.cpp)
  target_include_directories(flightweave_crowded_flight PRIVATE ${PROJECT_SOURCE_DIR}/bench)
  target_link_libraries(flightweave_crowded_flight PRIVATE flightweave_host flightweave_warnings)
  if(MSVC)
    target_compile_options(flightweave_crowded_flight PRIVATE /EHsc)
  endif()
  foreach(count 86 88)
    add_test(NAME crowded.arrives_${count} COMMAND flightweave_crowded_flight ${count})
    set_tests_properties(crowded.arrives_${count} PROPERTIES LABELS crowded TIMEOUT 600)
  endforeach()
  # Order independence where the route round taken berths is at work: the same flight with
  # the snapshot arrays shuffled every tick.
  add_test(NAME crowded.shuffled_88 COMMAND flightweave_crowded_flight 88 --shuffle)
  set_tests_properties(crowded.shuffled_88 PROPERTIES LABELS crowded TIMEOUT 900)
  foreach(count 120 200 256)
    add_test(NAME crowded.arrives_${count} COMMAND flightweave_crowded_flight ${count})
    set_tests_properties(crowded.arrives_${count} PROPERTIES LABELS "crowded;slow" TIMEOUT 1800)
  endforeach()
  add_test(NAME crowded.honest_140 COMMAND flightweave_crowded_flight 140 --honest)
  add_test(NAME crowded.exchange_140 COMMAND flightweave_crowded_flight 140 --exchange)
  set_tests_properties(crowded.honest_140 crowded.exchange_140 PROPERTIES
    LABELS "crowded;slow" TIMEOUT 1800)
endif()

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
