#!/usr/bin/env python3
"""Put together a self-contained Unreal plugin.

    python3 tools/package_unreal.py <YourProject>/Plugins

writes <YourProject>/Plugins/Flightweave, with the core library copied into the FlightweaveCore
module. Run it again to update. Needs Python 3.8 or newer. The core is never copied by hand and
never edited there.

flightweave::Memory holds up to 256 agents in 32 groups. For more, add --max-agents 1024 or
--max-groups 64, say. Later runs keep the numbers.
"""

import argparse
import re
import shutil
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
MARKER = ".packaged-by-flightweave"

# The library knows nothing of Unreal, but there its export macro expands to DLLEXPORT and
# DLLIMPORT, which Unreal defines in this header. Everything in the library includes config.h.
CONFIG_LINE = "#pragma once\n"
CONFIG_ADDITION = CONFIG_LINE + """
// Added by tools/package_unreal.py.
#include "HAL/Platform.h"
"""

LIMITS = {
    "agents": re.compile(r"FLIGHTWEAVE_MAX_AGENTS=(\d+)"),
    "groups": re.compile(r"FLIGHTWEAVE_MAX_GROUPS=(\d+)"),
}


def limits(core: Path):
    """The capacities a FlightweaveCore folder is built for, as far as it says."""
    rules = core / "FlightweaveCore.Build.cs"
    text = rules.read_text(encoding="utf-8") if rules.exists() else ""
    found = {name: pattern.search(text) for name, pattern in LIMITS.items()}
    return {name: int(match.group(1)) for name, match in found.items() if match}


def core_files():
    headers = sorted((REPO / "core/include/flightweave").glob("*.h"))
    sources = sorted((REPO / "core/src").glob("*.cpp"))
    internal = sorted((REPO / "core/src").glob("*.h"))
    if not headers or not sources:
        sys.exit(f"No core library found under {REPO / 'core'}")
    return headers, sources, internal


def write(path: Path, text: str):
    # Path.write_text only learned about newline in Python 3.10.
    with open(path, "w", encoding="utf-8", newline="\n") as file:
        file.write(text)


def package(plugins: Path, max_agents=None, max_groups=None) -> Path:
    headers, sources, internal = core_files()
    config = (REPO / "core/include/flightweave/config.h").read_text(encoding="utf-8")
    if config.count(CONFIG_LINE) != 1:
        sys.exit("core/include/flightweave/config.h no longer has a single #pragma once line")

    target = plugins / "Flightweave"
    core = target / "Source/FlightweaveCore"
    # What this project was packaged with before still holds.
    wanted = limits(core)
    if max_agents:
        wanted["agents"] = max_agents
    if max_groups:
        wanted["groups"] = max_groups
    if target.exists():
        if not (target / MARKER).exists():
            sys.exit(f"{target} exists but was not made by this script. Move it away first.")
        # Keep Binaries and Intermediate, so that rebuilding is quick.
        shutil.rmtree(target / "Source", ignore_errors=True)
    # First, so that running it again repairs whatever an interrupted run leaves behind.
    target.mkdir(parents=True, exist_ok=True)
    write(target / MARKER, "Made by tools/package_unreal.py, which may overwrite it.\n")
    shutil.copytree(
        REPO / "unreal/Flightweave",
        target,
        dirs_exist_ok=True,
        ignore=shutil.ignore_patterns("Binaries", "Intermediate"),
    )

    rules = core / "FlightweaveCore.Build.cs"
    text = rules.read_text(encoding="utf-8")
    for name, number in wanted.items():
        macro = LIMITS[name].pattern.split("=")[0]
        text = LIMITS[name].sub(f"{macro}={number}", text)
    write(rules, text)

    public = core / "Public/flightweave"
    private = core / "Private/Core"
    public.mkdir(parents=True)
    private.mkdir(parents=True)
    for header in headers:
        shutil.copy(header, public)
    for file in sources + internal:
        shutil.copy(file, private)

    write(public / "config.h", config.replace(CONFIG_LINE, CONFIG_ADDITION))

    if (REPO / "LICENSE").exists():
        shutil.copy(REPO / "LICENSE", target)
    return target


def positive(text: str) -> int:
    number = int(text)
    if number < 1:
        raise argparse.ArgumentTypeError("must be at least 1")
    return number


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("output", type=Path, help="where to put the Flightweave folder, usually <YourProject>/Plugins")
    parser.add_argument("--max-agents", type=positive, metavar="N", help="the most agents a world may have")
    parser.add_argument("--max-groups", type=positive, metavar="N", help="the most groups a world may have")
    args = parser.parse_args()
    target = package(args.output, args.max_agents, args.max_groups)
    built = limits(target / "Source/FlightweaveCore")
    print(f"Wrote {target}, for up to {built['agents']} agents in {built['groups']} groups")


if __name__ == "__main__":
    main()
