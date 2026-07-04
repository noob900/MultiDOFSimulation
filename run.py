#!/usr/bin/env python3
"""Interactive launcher. Run: `python run.py` from the repo root."""
from __future__ import annotations

import subprocess
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent
VENV_PY = REPO_ROOT / ".venv" / "bin" / "python"

ENTRIES = [
    (
        "Robot 6DOF path planning + animated HTML (main)",
        "Slicing/Robot6DOFPathplanning.py",
        "Loads Kuka KR10 URDF + STL, solves IK, writes Robot6DOFPathplanning.html.",
    ),
    (
        "Kinematics sandbox (Swift viewer)",
        "Slicing/rtb_swift_kinematics_sandbox.py",
        "Interactive roboticstoolbox scene in a browser Swift window.",
    ),
    (
        "CNC toolpath experiment",
        "Slicing/CNCtoolpath.py",
        "Toolpath generation over an STL.",
    ),
    (
        "Mesh visualization (needs pybullet — disabled on macOS)",
        "Slicing/meshvisual.py",
        "PyBullet-based mesh viewer. Won't work in the default macOS venv.",
    ),
]


def choose() -> int:
    print("\nMultiDOFSimulation — pick a script:\n")
    for i, (title, path, blurb) in enumerate(ENTRIES, start=1):
        print(f"  {i}. {title}")
        print(f"     {path}")
        print(f"     {blurb}\n")
    print("  q. quit\n")
    while True:
        choice = input("> ").strip().lower()
        if choice in {"q", "quit", "exit"}:
            sys.exit(0)
        if choice.isdigit() and 1 <= int(choice) <= len(ENTRIES):
            return int(choice) - 1
        print(f"Enter 1-{len(ENTRIES)} or q.")


def main() -> None:
    if not VENV_PY.exists():
        sys.exit(
            f"[run.py] .venv not found at {VENV_PY}\n"
            "Set it up first:\n"
            "  ./setup.sh\n"
            "or see README.md."
        )

    idx = choose()
    _, rel_path, _ = ENTRIES[idx]
    script = REPO_ROOT / rel_path
    if not script.exists():
        sys.exit(f"[run.py] script not found: {script}")

    print(f"\n[run.py] launching {rel_path}\n")
    result = subprocess.run([str(VENV_PY), str(script)], cwd=script.parent)
    sys.exit(result.returncode)


if __name__ == "__main__":
    main()
