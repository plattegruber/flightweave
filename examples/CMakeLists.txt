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

  # The other cases are registered on request until each has been accepted on its own:
  # configure with -DFLIGHTWEAVE_REGISTER_ACCEPTANCE=ON.
  option(FLIGHTWEAVE_REGISTER_ACCEPTANCE
    "Register the A02, A03 and A05 flightweave_school runs with ctest (label: acceptance)" OFF)
  if(FLIGHTWEAVE_REGISTER_ACCEPTANCE)
    add_test(NAME acceptance.a02_weak_member
      COMMAND flightweave_school --weak 107:0.5 --deadline 150)
    add_test(NAME acceptance.a03_head_on COMMAND flightweave_school --builtin head-on)
    add_test(NAME acceptance.a03_ballistic COMMAND flightweave_school --builtin ballistic)
    add_test(NAME acceptance.a03_vertical COMMAND flightweave_school --builtin vertical)
    add_test(NAME acceptance.a03_unavoidable COMMAND flightweave_school --builtin unavoidable)
    add_test(NAME acceptance.a05_replay
      COMMAND flightweave_school --replay 12 --render-hz 144)
    set_tests_properties(
      acceptance.a02_weak_member acceptance.a03_head_on
      acceptance.a03_ballistic acceptance.a03_vertical acceptance.a03_unavoidable
      acceptance.a05_replay
      PROPERTIES LABELS acceptance TIMEOUT 600)
  endif()
endif()

# The JetSelect-driven repeat of A01 (rigid bodies, real nozzle forces). Needs jetselect.
if(FLIGHTWEAVE_BUILD_JETSELECT_EXAMPLE AND TARGET flightweave_host AND TARGET jetselect::jetselect)
  add_subdirectory(jetselect)
endif()
