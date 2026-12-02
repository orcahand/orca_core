"""Python controls for the TIDA-010992 M1 motor through TI DSS."""

from .controller import MotorController
from .ram import open_ram_motor

__all__ = ["MotorController", "open_ram_motor"]
