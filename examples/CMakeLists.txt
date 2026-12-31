# The smallest complete use of the public API: two drones, one step() per tick, a pilot that
# follows reference(). It needs nothing but the library, and it is the code the README shows.
add_executable(flightweave_minimal 01_minimal.cpp)
target_link_libraries(flightweave_minimal PRIVATE flightweave::flightweave flightweave_warnings)
if(MSVC)
  target_compile_options(flightweave_minimal PRIVATE /EHsc)
endif()
if(FLIGHTWEAVE_BUILD_TESTS)
  add_test(NAME examples.minimal COMMAND flightweave_minimal)
endif()

# Headless examples. flightweave_school runs fixtures/school.json (or any scenario of that
# layout) on the reference host and exits non-zero when an acceptance assertion fails.
if(TARGET flightweave_host)
  add_executable(flightweave_school school.cpp)
  target_link_libraries(flightweave_school PRIVATE flightweave_host flightweave_warnings)
  target_compile_definitions(flightweave_school PRIVATE
    FLIGHTWEAVE_SCHOOL_FIXTURE="${PROJECT_SOURCE_DIR}/fixtures/school.json")
  if(MSVC)
    target_compile_options(flightweave_school PRIVATE /EHsc)
    # std::fopen for the debug log: MSVC calls it deprecated (C4996), an error under /WX.
    target_compile_definitions(flightweave_school PRIVATE _CRT_SECURE_NO_WARNINGS)
  endif()

  # A first run in a fresh checkout names a trace in a directory that does not exist yet
  # (the README's out/school.csv). The example makes the directory.
  set(fresh_dir ${CMAKE_CURRENT_BINARY_DIR}/fresh-trace)
  add_test(NAME examples.trace_fresh_directory.clean
    COMMAND ${CMAKE_COMMAND} -E rm -rf ${fresh_dir})
  add_test(NAME examples.trace_fresh_directory
    COMMAND flightweave_school --builtin head-on
            --trace ${fresh_dir}/nested/trace.csv
            --debug ${fresh_dir}/debug/steps.csv
            --summary-json ${fresh_dir}/summary/run.json)
  set_tests_properties(examples.trace_fresh_directory.clean PROPERTIES
    FIXTURES_SETUP fresh_trace_dir)
  set_tests_properties(examples.trace_fresh_directory PROPERTIES
    FIXTURES_REQUIRED fresh_trace_dir)

  # The acceptance runs, labelled 'acceptance' (ctest -L acceptance; ctest -LE acceptance
  # leaves them out). They drive the real library, never the stand-in coordinator, and fail
  # when the runner exits non-zero, which it does when any acceptance assertion of any run
  # it made fails.
  #
  # A01 is registered always: the baseline alone, and the crossing run. '--shift auto' also
  # flies the baseline, sweeps the intruder through its realised paths, and adds a run with
  # the intruder's schedule shifted to intercept them if the nominal schedule would have
  # passed clear, so the crossing case cannot pass by the intruder missing the school.
  add_test(NAME acceptance.a01_school_baseline COMMAND flightweave_school)
  add_test(NAME acceptance.a01_school_crossing
    COMMAND flightweave_school --crossing --shift auto)
  set_tests_properties(acceptance.a01_school_baseline acceptance.a01_school_crossing
    PROPERTIES LABELS acceptance TIMEOUT 600)

  # A02 to A05: one test per case. Each is a battery of flights with its own assertions
  # (host/include/flightweave_host/cases.h); the runner prints every run's summary and every
  # assertion, and exits non-zero if any failed. a02 and a05 fly fixtures/school.json.
  add_test(NAME acceptance.a02_weak_member COMMAND flightweave_school --case a02)
  add_test(NAME acceptance.a03_encounters COMMAND flightweave_school --case a03)
  add_test(NAME acceptance.a04_membership_moving_home COMMAND flightweave_school --case a04)
  add_test(NAME acceptance.a05_replay_bad_inputs COMMAND flightweave_school --case a05)
  set_tests_properties(
    acceptance.a02_weak_member acceptance.a03_encounters
    acceptance.a04_membership_moving_home acceptance.a05_replay_bad_inputs
    PROPERTIES LABELS acceptance TIMEOUT 900)

  # B01 and B02, release B: docking at a turning body, and a crew of four with one seat shut
  # (host/include/flightweave_host/docking_scenes.h). B01 also cuts the orders off at every tick.
  add_test(NAME acceptance.b01_rotating_socket COMMAND flightweave_school --case b01)
  add_test(NAME acceptance.b02_assignment_contention COMMAND flightweave_school --case b02)
  set_tests_properties(acceptance.b01_rotating_socket acceptance.b02_assignment_contention
    PROPERTIES LABELS acceptance TIMEOUT 600)

  # The command for long runs of the random docking crowd, kept working on three seeds; the crowd
  # itself is judged by tests/test_docking_trials.cpp.
  add_test(NAME examples.crowd_docking COMMAND flightweave_school --crowd-docking 2 3)
  add_test(NAME examples.crowd_docking.usage COMMAND flightweave_school --crowd-docking 0)
  set_tests_properties(examples.crowd_docking.usage PROPERTIES WILL_FAIL TRUE)
endif()

# The JetSelect-driven repeat of A01 (rigid bodies, real nozzle forces). Needs jetselect.
if(FLIGHTWEAVE_BUILD_JETSELECT_EXAMPLE AND TARGET flightweave_host AND TARGET jetselect::jetselect)
  add_subdirectory(jetselect)
endif()
