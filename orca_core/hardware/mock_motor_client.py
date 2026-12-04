# ==============================================================================
# Copyright (c) 2025 ORCA
#
# This file is part of ORCA and is licensed under the MIT License.
# You may use, copy, modify, and distribute this file under the terms of the MIT License.
# See the LICENSE file at the root of this repository for full license information.
# ==============================================================================

"""Shared base for the in-memory motor clients.

A mock describes its family by naming the real client class in ``real_client``;
the family's capability attributes are copied from it, so a mock hand behaves
like the family it stands in for.
"""

import logging
import random
from typing import ClassVar, Sequence

import numpy as np

from .motor_client import MotorClient, MotorRead, ServoGains, ServoProfile

# Capability attributes a mock takes from its real client, so none is retyped.
FAMILY_ATTRIBUTES = (
    "motor_type",
    "factory_default_id",
    "factory_default_baudrate",
    "baud_rate_map",
    "requires_unpowered_hotplug",
    "supports_multi_turn",
    "supports_pwm_cap",
    "supported_modes",
    "position_range_rad",
    "waits_for_motion",
    "arrival_tolerance_rad",
    "servo_gain_max",
    "profile_velocity_max_rad_s",
    "profile_acceleration_max_rad_s2",
    "profile_ceiling_source",
    "no_load_speed_rad_s",
    "default_profile_velocity_fraction",
    "default_profile_acceleration_rad_s2",
    "max_operating_temp_c",
    "hardware_error_bits",
    "config_registers",
    "current_scale_ma",
    "max_current_ma",
    "default_max_current_ma",
    "default_calibration_current_ma",
    "slack_test_current_ma",
    "sweep_hold_current_ma",
    "sweep_pose_current_ma",
    "sweep_current_ma",
)


class MockPortHandler:
    """Stands in for the SDK port handler the exit cleanup inspects."""

    def __init__(self, port: str):
        self.port_name = port
        self.is_open = False
        self.is_using = False


class MockMotorClient(MotorClient):
    """State and behaviour common to every in-memory motor client."""

    real_client: ClassVar[type]
    """The real client class this mock stands in for."""

    supports_reboot: ClassVar[bool] = True

    default_stop_mask: ClassVar[int] = 0
    """Which error bits de-energize a motor of this family, as its hardware
    ships. Read off real hands; the two families differ, and a mock that
    flattened them would hide the asymmetry the policy exists to handle."""

    default_shutdown_temp_c: ClassVar[float] = 80.0
    """Temperature a motor of this family stops itself at."""

    default_operating_mode: ClassVar[int]
    """Operating-mode value a motor of this family powers up in."""

    default_servo_gains: ClassVar[ServoGains]
    """Gains a motor of this family powers up with."""

    default_servo_profile: ClassVar[ServoProfile]
    """Trajectory limits a motor of this family powers up with."""

    # A plain attribute, so tests can force a stale read by assigning to it.
    last_read_ok = True

    def __init_subclass__(cls, **kwargs):
        super().__init_subclass__(**kwargs)
        real = cls.__dict__.get("real_client")
        if real is None:
            return
        for name in FAMILY_ATTRIBUTES:
            if name not in cls.__dict__:
                setattr(cls, name, getattr(real, name))

    def __init__(self,
                 motor_ids: Sequence[int],
                 port: str = '/dev/ttyUSB0',
                 baudrate: int = 1000000):
        """Initializes a new mock client.

        Args:
            motor_ids: All motor IDs being used by the client.
            port: The serial port the real client would talk to.
            baudrate: The baudrate the real client would communicate at.
        """
        self.motor_ids = list(motor_ids)
        self.port_name = port
        self.baudrate = baudrate
        self.port_handler = MockPortHandler(port)

        self._connected = False
        self._torque_enabled = {mid: False for mid in self.motor_ids}
        self._operating_mode = {mid: self.default_operating_mode for mid in self.motor_ids}
        self._pos = {mid: 0.0 for mid in self.motor_ids}
        self._vel = {mid: 0.0 for mid in self.motor_ids}
        self._cur = {mid: 0.0 for mid in self.motor_ids}
        # Goal current: at power-up a real motor holds its own current limit there.
        self._goal_cur = {mid: self.max_current_ma for mid in self.motor_ids}
        # Fault simulation, shared by every family's mock so recovery code is
        # exercised the same way whichever one a test picks.
        #
        # Simulated latched Hardware Error Status per motor; reboot_motor()
        # clears an entry and counts the restart.
        self.latched_errors: dict = {}
        self.reboot_count: dict = {}
        # Which error bits stop a motor, and the temperature it stops itself
        # at. Both default to the figures read off real hardware; a test
        # overrides either per motor.
        self.stop_mask: dict = {}
        self.temperature_limits: dict = {}
        # Motors clamped to zero goal current. The same attribute the ABC
        # reads, so motors_unable_to_move() sees them as it would on real
        # hardware.
        self._held_off: set = set()
        # Per-motor goal-current ceilings a test may script, in mA; None = no current register.
        self.current_ceilings_ma: dict = {}
        self._servo_gains = {int(mid): self.default_servo_gains for mid in self.motor_ids}
        self._servo_profiles = {int(mid): self.default_servo_profile for mid in self.motor_ids}
        self._config_values: dict = {}

    @property
    def is_connected(self) -> bool:
        return self._connected

    def connect(self) -> None:
        """Connects to the simulated motors and registers for exit cleanup, leaving motor state as-is."""
        if self._connected:
            raise RuntimeError('Client is already connected.')

        logging.info('Succeeded to open port: %s', self.port_name)

        self._connected = True
        self.port_handler.is_open = True

        self._register_open()

    def disconnect(self) -> None:
        """Disconnects and deregisters, then re-raises any torque-disable failure, as the real clients do."""
        if not self._connected:
            return

        try:
            self.set_torque_enabled(self.motor_ids, False, retries=0)
        finally:
            self._connected = False
            self.port_handler.is_open = False
            self.OPEN_CLIENTS.discard(self)

    def disconnect_fixed_lock_order(self) -> None:
        """Same as :meth:`disconnect`; a mock has no in-use flag to wait out."""
        self.disconnect()

    def read_config_register(self, motor_id: int, key: str) -> "int | None":
        self._config_register(key)
        if key == "operating_mode" and int(motor_id) in self._operating_mode:
            return self._operating_mode[int(motor_id)]      # the mode the motor runs in
        return self._config_values.setdefault(int(motor_id), {}).get(key)

    def write_config_register(self, motor_id: int, key: str, value: int) -> "int | None":
        """Store ``value`` as the register would hold it and return that, as the real clients read back."""
        entry = self._config_register(key)
        entry.check(value)
        store = self._config_values.setdefault(int(motor_id), {})
        store[key] = entry.from_raw(entry.to_raw(int(value)))
        if key == "id":
            self._config_values[int(value)] = store
        return store[key]

    def set_torque_enabled(self,
                           motor_ids: Sequence[int],
                           enabled: bool,
                           retries: int = 3,
                           retry_interval: float = 0.25) -> "list[int]":
        """Sets whether torque is enabled for the motors.

        Returns:
            A list of motor IDs that could not be set (unknown IDs, matching
            a real client's silent motors).
        """
        self.check_connected()
        failed_ids = []
        for mid in motor_ids:
            if mid not in self._torque_enabled:
                failed_ids.append(mid)
                continue
            self._torque_enabled[mid] = enabled
        if failed_ids:
            logging.error('Could not set torque %s for IDs: %s',
                          'enabled' if enabled else 'disabled', str(failed_ids))
        return failed_ids

    def read_position_velocity_current(self) -> MotorRead:
        """Returns the simulated positions, velocities, and currents."""
        self.check_connected()

        return MotorRead(
            position=np.array([self._pos[mid] for mid in self.motor_ids]),
            velocity=np.array([self._vel[mid] for mid in self.motor_ids]),
            current=np.array([self._cur[mid] for mid in self.motor_ids]),
        )

    def read_hardware_error(self, motor_id: int) -> "int | None":
        """A responding motor answers whatever ``latched_errors`` holds for it
        (fault-free by default); any other ID is silent."""
        self.check_connected()
        if motor_id not in self.responding_motor_ids():
            return None
        return int(self.latched_errors.get(int(motor_id), 0))

    def read_stop_mask(self) -> "dict[int, int | None]":
        """Which error bits stop each motor, defaulting to this family's own
        shipped mask so a test exercises the asymmetry rather than a fiction."""
        self.check_connected()
        default = self.default_stop_mask
        return {int(mid): int(self.stop_mask.get(int(mid), default))
                for mid in self.motor_ids}

    def read_temperature_limits(self) -> "dict[int, float | None]":
        """The temperature each motor shuts itself down at."""
        self.check_connected()
        return {int(mid): float(self.temperature_limits.get(
            int(mid), self.default_shutdown_temp_c))
            for mid in self.motor_ids}

    @property
    def held_off(self) -> set:
        """Motors currently clamped, for tests to assert on."""
        return self._held_off

    def hold_motor_off(self, motor_id: int) -> bool:
        self.check_connected()
        self._held_off.add(int(motor_id))
        return True

    def release_motor(self, motor_id: int) -> bool:
        self.check_connected()
        self._held_off.discard(int(motor_id))
        return True

    def reboot_motor(self, motor_id: int) -> None:
        """Clear this motor's simulated latch and count the restart."""
        self.check_connected()
        self.latched_errors.pop(int(motor_id), None)
        self.reboot_count[int(motor_id)] = (
            self.reboot_count.get(int(motor_id), 0) + 1)

    def read_temperature(self) -> np.ndarray:
        """Reads and returns the simulated temperatures."""
        self.check_connected()
        return np.array([random.uniform(40, 60) for _ in self.motor_ids])

    def wait_for_motion_complete(self, timeout: float = 5.0,
                                 poll_interval: float = 0.02) -> None:
        """Returns at once, since a mock write lands immediately."""
        self.check_connected()

    def _write_clamped_positions(self, motor_ids: Sequence[int],
                                 positions: np.ndarray,
                                 low: float, high: float) -> None:
        """Store goal positions clamped to ``low``..``high``, skipping unknown IDs."""
        assert len(motor_ids) == len(positions)
        self.check_connected()

        for mid, position in zip(motor_ids, positions):
            if mid not in self._pos:
                logging.error('Write ignored for unknown motor ID %d', mid)
                continue
            self._pos[mid] = float(np.clip(position, low, high))

    def write_desired_current(self, motor_ids: Sequence[int],
                              currents: np.ndarray) -> None:
        """Stores each motor's goal-current limit."""
        self.check_connected()

        for mid, raw in self._goal_current_plan(motor_ids, currents).items():
            if mid not in self._cur:
                logging.error('Write ignored for unknown motor ID %d', mid)
                continue
            self._cur[mid] = raw * self.current_scale_ma
            self._goal_cur[mid] = raw * self.current_scale_ma

    def _current_ceiling_ma(self, motor_id: int) -> "float | None":
        return self.current_ceilings_ma.get(motor_id, self.max_current_ma)

    def read_goal_currents(
        self, motor_ids: "Sequence[int] | None" = None
    ) -> "dict[int, float | None]":
        self.check_connected()
        requested = list(self.motor_ids if motor_ids is None else motor_ids)
        return {mid: self._goal_cur.get(mid) for mid in requested}

    def read_servo_gains(self, motor_ids: Sequence[int]):
        self.check_connected()
        return {int(mid): self._servo_gains.get(int(mid)) for mid in motor_ids}

    def read_servo_profile(self, motor_ids: Sequence[int]):
        self.check_connected()
        return {int(mid): self._servo_profiles.get(int(mid)) for mid in motor_ids}
