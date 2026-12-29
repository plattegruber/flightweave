# Catch2 v3: an installed copy if the consumer has one, else the pinned download.
find_package(Catch2 3 QUIET)
if(NOT Catch2_FOUND)
  include(FetchContent)
  FetchContent_Declare(Catch2
    URL https://github.com/catchorg/Catch2/archive/refs/tags/v3.16.1.tar.gz
    URL_HASH SHA256=d16bd1b8b2364918bd472cb216394acb93bde6784890df0d91bccfb3f28d777d
    DOWNLOAD_EXTRACT_TIMESTAMP ON
    SYSTEM)
  # The test framework needs exceptions; the library under test is still built without.
  if(MSVC)
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} /EHsc")
  endif()
  FetchContent_MakeAvailable(Catch2)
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

# The engine-free half of the Unreal integration example has its own tests (and its own CMake
# project, which CI also builds alone, from the packaged plugin). Here they join this build.
option(FLIGHTWEAVE_BUILD_UNREAL_TESTS "Build the engine-free tests of the Unreal example" ON)
if(FLIGHTWEAVE_BUILD_UNREAL_TESTS AND EXISTS ${PROJECT_SOURCE_DIR}/unreal/tests/CMakeLists.txt)
  add_subdirectory(${PROJECT_SOURCE_DIR}/unreal/tests ${PROJECT_BINARY_DIR}/unreal-tests)
endif()
