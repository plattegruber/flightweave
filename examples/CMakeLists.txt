# Headless examples. flightweave_school runs fixtures/school.json (or any scenario of that
# layout) on the reference host and exits non-zero when an acceptance assertion fails.
if(TARGET flightweave_host)
  add_executable(flightweave_school school.cpp)
  target_link_libraries(flightweave_school PRIVATE flightweave_host flightweave_warnings)
  target_compile_definitions(flightweave_school PRIVATE
    FLIGHTWEAVE_SCHOOL_FIXTURE="${PROJECT_SOURCE_DIR}/fixtures/school.json")
  if(MSVC)
    target_compile_options(flightweave_school PRIVATE /EHsc)
  endif()

  # The acceptance runs, labelled 'acceptance' (ctest -L acceptance). They drive the real
  # library, never the stand-in coordinator, so they are only registered once the core is
  # complete: configure with -DFLIGHTWEAVE_REGISTER_ACCEPTANCE=ON.
  option(FLIGHTWEAVE_REGISTER_ACCEPTANCE
    "Register the flightweave_school acceptance runs with ctest (label: acceptance)" OFF)
  if(FLIGHTWEAVE_REGISTER_ACCEPTANCE)
    add_test(NAME acceptance.a01_school
      COMMAND flightweave_school --crossing --shift auto)
    add_test(NAME acceptance.a02_weak_member
      COMMAND flightweave_school --weak 107:0.5 --deadline 150)
    add_test(NAME acceptance.a03_head_on COMMAND flightweave_school --builtin head-on)
    add_test(NAME acceptance.a03_ballistic COMMAND flightweave_school --builtin ballistic)
    add_test(NAME acceptance.a03_vertical COMMAND flightweave_school --builtin vertical)
    add_test(NAME acceptance.a03_unavoidable COMMAND flightweave_school --builtin unavoidable)
    add_test(NAME acceptance.a05_replay
      COMMAND flightweave_school --replay 12 --render-hz 144)
    set_tests_properties(
      acceptance.a01_school acceptance.a02_weak_member acceptance.a03_head_on
      acceptance.a03_ballistic acceptance.a03_vertical acceptance.a03_unavoidable
      acceptance.a05_replay
      PROPERTIES LABELS acceptance TIMEOUT 600)
  endif()
endif()
