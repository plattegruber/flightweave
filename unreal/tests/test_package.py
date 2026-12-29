"""Packaging twice must keep raised capacities, and must refuse a folder it did not make."""
import subprocess
import sys
import tempfile
from pathlib import Path

script = sys.argv[1]
with tempfile.TemporaryDirectory() as plugins:
    rules = Path(plugins) / "Flightweave/Source/FlightweaveCore/FlightweaveCore.Build.cs"
    subprocess.run([sys.executable, script, plugins, "--max-agents", "1024"], check=True)
    assert "FLIGHTWEAVE_MAX_AGENTS=1024" in rules.read_text(encoding="utf-8")
    subprocess.run([sys.executable, script, plugins], check=True)
    text = rules.read_text(encoding="utf-8")
    assert "FLIGHTWEAVE_MAX_AGENTS=1024" in text, "a later run lost the raised agent limit"
    assert "FLIGHTWEAVE_MAX_GROUPS=32" in text
    core = Path(plugins) / "Flightweave/Source/FlightweaveCore"
    assert (core / "Public/flightweave/step.h").exists()
    assert '#include "HAL/Platform.h"' in (core / "Public/flightweave/config.h").read_text(encoding="utf-8")
    assert (core / "Private/Core/step.cpp").exists()

with tempfile.TemporaryDirectory() as plugins:
    (Path(plugins) / "Flightweave").mkdir()
    refused = subprocess.run([sys.executable, script, plugins], capture_output=True)
    assert refused.returncode != 0, "overwrote a folder it did not make"
