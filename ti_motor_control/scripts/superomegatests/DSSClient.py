"""Compatibility import for the motor toolkit DSS client."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from ti_motor._dss import DSSClient

__all__ = ["DSSClient"]
