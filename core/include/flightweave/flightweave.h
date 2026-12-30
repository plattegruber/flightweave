// flightweave: coordinated guidance for independently piloted spacecraft.
//
// The host supplies one snapshot of every agent, group and contact; step() returns one order
// per agent; a pilot executes it. See docs/design.md for the algorithm and its assumptions.
#pragma once

#include "flightweave/assign.h"
#include "flightweave/config.h"
#include "flightweave/debug.h"
#include "flightweave/docking.h"
#include "flightweave/guidance.h"
#include "flightweave/math.h"
#include "flightweave/memory.h"
#include "flightweave/pilot.h"
#include "flightweave/report.h"
#include "flightweave/settings.h"
#include "flightweave/snapshot.h"
#include "flightweave/status.h"
#include "flightweave/step.h"
#include "flightweave/style.h"
#include "flightweave/types.h"
#include "flightweave/validate.h"
#include "flightweave/workspace.h"
