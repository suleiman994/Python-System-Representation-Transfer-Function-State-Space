"""Run all Phase 4 simulations."""

from pathlib import Path
import subprocess
import sys


def main() -> None:
    root = Path(__file__).resolve().parent
    subprocess.run(
        [
            sys.executable,
            str(root / "experiments" / "system_representations.py"),
        ],
        cwd=root,
        check=True,
    )


if __name__ == "__main__":
    main()
