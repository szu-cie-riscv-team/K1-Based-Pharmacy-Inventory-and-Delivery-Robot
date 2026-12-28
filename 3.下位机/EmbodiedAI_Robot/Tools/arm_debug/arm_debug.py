"""Run from the repository: python Tools/arm_debug/arm_debug.py --help."""

import sys

sys.dont_write_bytecode = True

from arm_debugger.cli import main  # noqa: E402

if __name__ == "__main__":
    raise SystemExit(main())
