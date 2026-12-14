"""Runs the ``brom`` command as ``python -m brom_drake`` (see :mod:`brom_drake.cli`)."""

import sys

from brom_drake.cli import main

# Guarded so that tools which import every module (such as the docs
# generator) can import this one without running the command.
if __name__ == "__main__":
    sys.exit(main())
