# ==============================================================================
# Copyright (c) 2025 ORCA
#
# This file is part of ORCA and is licensed under the MIT License.
# You may use, copy, modify, and distribute this file under the terms of the MIT License.
# See the LICENSE file at the root of this repository for full license information.
# ==============================================================================

import copy
import dataclasses
import logging
import math
import os
import threading
import time
import warnings
from datetime import datetime, timezone
from threading import RLock
from typing import Dict, List, Optional, Union

import numpy as np

from . import board_store, board_sync, calibration_store, hand_store, hand_units, joint_map
from .hand_units import BOARD, COMPUTER, MOTOR, RANGES, TOUCH, UNITS
from .base_hand import BaseHand
from .calibration import (
    FINGERPRINT,
    CalibrationResult,
    JointEncoderCal,
    _mismatched_joints,
    in_force,
    joint_fingerprints,
    result_from_mapping,
)
from .hand_config import HandConfigValidationError, OrcaHandConfig, load_config
from .hardware.motor_factory import create_mock_motor_client, create_motor_client
from .hardware.motor_client import (
    MotionTimeoutError,
    MotorClient,
    MotorRead,
    ServoGains,
    ServoProfile,
)
from .hardware.motor_faults import (
    DISABLE_TORQUE,
    ENABLE_TORQUE,
    HOLD_OFF,
    LOG,
    NOTIFY,
    REBOOT,
    RELEASE,
    MotorFaultPolicy,
    MotorObservation,
)
from .hardware.motor_resolution import trial_probe
from .hardware.joint_encoder_client import sample_anchor_count_from_client
from .hardware.sensing.constants import (
    AUTO_ENC_NUM_JOINTS,
    ENCODER_JOINTS_ALL,
    JOINT_TO_ENCODER_SLOT,
    joint_encoder_polarity_for_side,
)
from .hardware.sensing.encoder_protocol import anchor_count_for_joint_angle, encoder_to_joint_angle
from .hand_store import write_doc
from .maintenance.calibration_routine import run_calibration
from .maintenance.tensioning import TENSION_EXTRA_DEG, TENSION_OFFSET_DEG, run_jitter, run_tension
from .utils.utils import (
    auto_detect_port,
    find_single_usb_serial_port,
    get_and_choose_port,
    write_bytes_atomic,
)

from .constants import (
    CALIBRATED,
    DYNAMIXEL,
    HARDWARE_VERSION,
    MODE_MAP,
    MOTOR_BAUD_RATES,
    MOTOR_LIMITS_DICT,
    MIN_MOTOR_TRAVEL_RAD,
    MOTOR_PORT_CLOSE_SETTLE_S,
    MOTOR_TORQUE_DISABLE_SETTLE_S,
    WRIST_MODE_VALUE,
    CURRENT_BASED_POSITION,
    CURRENT,
    WRIST,
    NUM_STEPS,
    STEP_SIZE,
    normalize_hardware_version,
)

from .joint_position import OrcaJointPositions

# Motor-rad per joint-deg used to synthesise mock motor calibration. Sized so
# the widest bundled joint ROM stays inside the mock motors' simulated travel.
MOCK_JOINT_TO_MOTOR_RATIO = 0.007

LEGACY_KEY = "legacy_files"
"""hand.yaml key: older per-hand files found when the folder was created, until dismissed."""

# joint_ranges_info while the model's ranges are in force.
_MODEL_RANGES_INFO = {"source": "model", "measured_at": None, "joints": [],
                      "stored_on": None, "path": None}

# How encoder-measured joint travel is laid onto the config ROM (see
# effective_joint_roms_dict). "anchor" pins the flex hardstop to the config
# upper and moves only the lower endpoint; "centered" splits the measured
# excess/deficit equally onto both endpoints. Persisted in calibration.yaml.
ROM_FRAME_KEY = "rom_frame"
ROM_FRAME_ANCHOR = "anchor"
ROM_FRAME_CENTERED = "centered"
ROM_FRAMES = (ROM_FRAME_ANCHOR, ROM_FRAME_CENTERED)

logger = logging.getLogger(__name__)


class _ModesReadAborted(Exception):
    """A read of the motors' modes stopped between round trips (see _abort_mode_reads)."""


class OrcaHand(BaseHand):
    """ORCA hand class.

    Extends :class:`~orca_core.BaseHand` with a full lifecycle for a physical
    hand: connection management, torque control, multi-mode motor control,
    (automatic) calibration, and background task execution.

    The recommended usage pattern is:

    >>> from orca_core import OrcaHand, OrcaJointPositions
    >>> hand = OrcaHand()
    >>> hand.connect()
    >>> hand.init_joints()  # enables torque, calibrates if needed
    >>> hand.set_joint_positions(OrcaJointPositions({"index_mcp": 0.5}))
    >>> hand.disconnect()

    Args:
        config_path: Path to a ``config.yaml`` file. Defaults to the bundled
            model when ``None``.
    """

    config_cls = OrcaHandConfig

    # Whether calibration state reaches calibration.yaml (the calibrate()
    # default and the stale-flag demote). Mock classes flip it off.
    _persist_calibration = True

    # Waits that let real serial hardware settle. Mock classes zero them.
    _torque_disable_settle_s = MOTOR_TORQUE_DISABLE_SETTLE_S
    _port_close_settle_s = MOTOR_PORT_CLOSE_SETTLE_S

    def __init__(
        self,
        config_path: str | None = None,
        calibration_path: str | None = None,
        model_version: str | None = None,
        model_name: str | None = None,
        config: OrcaHandConfig | None = None,
    ):
        super().__init__(
            config_path=config_path,
            config=config,
            calibration_path=calibration_path,
            model_version=model_version,
            model_name=model_name,
        )

        self._wrap_offsets_dict: Dict[int, float] = None
        self._motor_client: MotorClient = None
        # Whether this hand is energized, so fault recovery restores what the
        # operator had instead of energizing a hand they deliberately relaxed.
        self._torque_enabled: bool = False
        # The torque each motor was last asked for (by anyone but fault recovery), acknowledged or
        # not: a recovery gives a motor its torque back only when it is wanted on.
        self._torque_wanted: Dict[int, bool] = {}
        self._torque_wish_lock = threading.Lock()
        self._recovering = threading.local()        # .on: this thread runs fault actions (poll_faults)
        # Fault handling is opt-in: built on the first poll_faults() call, so
        # a caller that never asks never gets an automatic reboot.
        self._fault_policy = None
        self._stop_masks: dict = {}
        # Motors held off by disabling torque because they have no current
        # register to clamp. Releasing them means re-enabling torque, not
        # restoring a ceiling they never had.
        self._fault_torque_held: set = set()
        self._temperature_limits: dict = {}
        self._motor_lock: RLock = RLock()
        self._uncalibrated_warned: set = set()
        self._single_turn_wrist_warned: bool = False
        self._unlimitable_motors_warned: bool = False

        self._task_thread: threading.Thread = None
        self._task_stop_event = threading.Event()
        self._lock = threading.Lock()
        self._current_task = None

        self._rom_frame = ROM_FRAME_ANCHOR
        # Ranges measured on this hand (joint_ranges.yaml, else its board's), where they
        # are kept, and what joint_ranges_info reports once they are in force.
        self._joint_ranges: dict = {}
        self._joint_ranges_origin: dict = {}
        self._joint_ranges_info: dict = _MODEL_RANGES_INFO
        # The joint map measured with those ranges (joint_map.JointMap), None: their straight lines.
        self._joint_map = None
        # Each joint's motor share as last sent (motor writes only): what a joint not commanded holds
        # while the map solves the others; a joint never sent a target is taken at rest.
        self._commanded_shares: dict = {}
        # With a joint map: each map motor's mode, goal current and current limit (mA) as read back
        # (None: no answer); only a current-capped one may be sent past its travel (_current_capped_joints).
        self._motor_modes: dict = {}
        self._goal_currents: dict = {}
        self._current_limits: dict = {}
        self._mode_read_problem: str | None = "not read yet"
        self._modes_read_at = -math.inf
        self._modes_stale = True
        self._modes_reader: threading.Thread | None = None
        self._modes_generation = 0
        # Until when a coupled partial command is refused at once after a failed seed read.
        self._seed_refuse_until = 0.0
        # The hand whose board was asked what it holds this session (not a copy last read).
        self._board_asked_for: str | None = None
        # Where what is known of the board's store comes from (board_store_source).
        self._board_store_source: dict | None = None
        self._measured_range_joints: frozenset = frozenset()
        self._hand_id: str | None = None
        self._board_hand_id: str | None = None
        # The board id (BID) the hand's board reported at connect: what its store is written to.
        self._board_id: str | None = None
        # The firmware version the hand's board reported at connect (None: no board, or not said).
        self._board_firmware_version: int | None = None
        # (port, BoardContact) already read by detection, so connect need not ask again.
        self._board_hint = None
        # config.port holds the device a connect resolved; what was configured
        # before it (e.g. "auto") is what a reconnect resolves again.
        self._configured_port: str | None = None
        self._resolved_port: str | None = None
        self._board_store = None
        # Per unit (motor, touch, ranges): which version is in force and the dates of both.
        self._units: dict = {}
        # The touch zero in force (this computer's or the board's).
        self._touch_zero: dict = {}
        # The board's motor calibration while it is the one in force (nothing copied).
        self._motor_board_doc: dict | None = None
        # Hardware version: what the board reported, what the operator chose for
        # this session (never saved), and a pin written into config.yaml.
        self._board_hardware_version: int | None = None
        self._hardware_version_override: int | None = None
        self._pinned_hardware_version = self._yaml_hardware_version_pin()
        self._explicit_calibration = self._names_own_calibration_file(self.config)
        if self.config.hand_dir:
            # A config taken from a hand that already knew its folder (an
            # operation building a fresh hand) stays on that folder.
            self._hand_id = os.path.basename(os.path.normpath(self.config.hand_dir))
        self._load_calibration(self.config.calibration_path or None)
        self._settle_identity_at_construction()
        self._sanity_check()
        if self.config.calibration_path:
            self.is_calibrated(verbose=True)

    @staticmethod
    def _names_own_calibration_file(config: OrcaHandConfig) -> bool:
        """Whether ``config`` names a calibration file other than its hand folder's."""
        path = config.calibration_path
        if not path:
            return False
        own = config.hand_dir and os.path.join(config.hand_dir, hand_store.CALIBRATION_FILE)
        return not own or os.path.abspath(path) != os.path.abspath(own)

    def _settle_identity_at_construction(self) -> None:
        """A physical hand learns which hand it is at connect; mocks override."""

    # ------------------------------------------------------------------
    # Identity and the hand's folder
    # ------------------------------------------------------------------

    @property
    def hand_id(self) -> str | None:
        """What this hand's files are filed under: the board's serial, else its
        board id, else ``noboard-<model>``. ``None`` until it has connected."""
        return self._hand_id

    @property
    def board_hand_id(self) -> str | None:
        """The id the hand's own board reported at connect; ``None`` without a board."""
        return self._board_hand_id

    @property
    def board_id(self) -> str | None:
        """The board id (``BID``, upper case) the hand's board reported at
        connect: the board a write of its store is addressed to. ``None``
        without a board, or when its firmware does not say."""
        return self._board_id

    @property
    def hand_dir(self) -> str | None:
        """This hand's folder (see :mod:`orca_core.hand_store`); ``None`` until known."""
        return self.config.hand_dir or None

    @property
    def legacy_files(self) -> list[str]:
        """Per-hand files an older orca_core kept beside this hand's config,
        found when this hand's folder was first created here. They are not
        read, copied or touched. Kept in ``hand.yaml`` until
        :meth:`dismiss_legacy_files`, so whichever front-end comes along first
        can say once that the hand needs calibrating again."""
        if not self.hand_dir:
            return []
        return list(hand_store.read_hand(self.hand_dir).get(LEGACY_KEY) or [])

    def dismiss_legacy_files(self) -> None:
        """The notice about :attr:`legacy_files` was shown; stop listing them."""
        if self.hand_dir and self.legacy_files:
            hand_store.update_hand(self.hand_dir, **{LEGACY_KEY: []})

    @property
    def nickname(self) -> str | None:
        """A display name for this physical hand, kept in its ``hand.yaml``."""
        if not self.hand_dir:
            return None
        return hand_store.read_hand(self.hand_dir).get("nickname")

    def set_nickname(self, nickname: str | None) -> str | None:
        """Name this physical hand for display (``None`` or blank clears it).

        Raises:
            RuntimeError: the hand does not know its folder yet (connect first).
            HandStoreError: the name is longer than 64 or has control characters.
        """
        if not self.hand_dir:
            raise RuntimeError("connect the hand first: its folder is not known yet")
        return hand_store.set_nickname(self.hand_dir, nickname).get("nickname")

    # ------------------------------------------------------------------
    # The calibration kept on the hand's own board
    # ------------------------------------------------------------------

    def _take_board_store(self, folder: str, blob: bytes | None, unread: bool = False) -> None:
        """Keep what the board held at connect (and a copy of it, ``board.bin``).
        Nothing is copied from it: per unit, the newest chosen version is in
        force (:mod:`orca_core.hand_units`), the board's applied from its store.

        ``unread``: the board holds a store that could not be read now (or one
        this orca_core cannot decode): the copy last read (``board.bin``) stands
        for it, every unit of it, as the last known."""
        self._board_store = None
        self._board_asked_for = self._hand_id
        self._board_store_source = {"source": "connect", "copy_from": None}
        if not blob:
            if unread:
                self._keep_last_board_store(folder)
            return
        try:
            store = board_store.unpack(blob)
        except board_store.BoardStoreError as exc:
            logger.warning("the calibration store on this hand's board cannot be read "
                           "by this orca_core (%s); it is not used", exc)
            self._keep_last_board_store(folder)
            return
        self._board_store = store
        self._write_board_cache(folder, blob)

    def _keep_last_board_store(self, folder: str) -> None:
        last = self._last_board_store(folder)
        self._board_store = last
        self._board_store_source = {"source": "unreadable",
                                    "copy_from": self._board_copy_date(folder) if last else None}
        if last is not None:
            logger.info("what this hand's board holds is taken from the copy of its store last "
                        "read, in %s", folder)

    @staticmethod
    def _write_board_cache(folder: str, blob: bytes) -> None:
        cache = os.path.join(folder, hand_store.BOARD_STORE_FILE)
        try:
            with open(cache, "rb") as file:
                if file.read() == blob:
                    return
        except OSError:
            pass
        try:
            write_bytes_atomic(cache, blob)
        except OSError as exc:
            logger.debug("could not keep the board's store in %s: %s", cache, exc)

    def _remember_board_store(self, blob: bytes) -> None:
        """The board now holds ``blob`` (it was just written)."""
        self._board_store = board_store.unpack(blob)
        self._board_store_source = {"source": "written", "copy_from": None}
        if self.hand_dir:
            self._write_board_cache(self.hand_dir, blob)
            self._use_folder(self.hand_dir, reload=True)

    def _board_choices(self) -> dict:
        """The board versions chosen on this computer (hand.yaml)."""
        if not self.hand_dir:
            return {}
        choices = hand_store.read_hand(self.hand_dir).get(hand_units.BOARD_CHOICES_KEY)
        return choices if isinstance(choices, dict) else {}

    def _board_versions(self) -> dict:
        """Per unit, the dates of the board's version (``None``: it holds none)."""
        return hand_units.board_versions(self._board_store, self._board_choices())

    def _board_rival(self, unit: str) -> str | None:
        """When the board's version of ``unit`` was chosen: what this computer's must beat."""
        board = (self._units.get(unit) or {}).get("board")
        return board.chosen_at if board is not None else None

    def _read_touch_zero(self) -> None:
        """Which touch zero is in force: this computer's or the board's (a snapshot,
        renewed whenever this hand writes one of its files)."""
        path = self._calibration_file()
        migrate = hand_units.older_zero_pending(path or None)
        if migrate:
            # A zero orca_core 0.14 wrote into calibration.yaml becomes a version of its own now,
            # dated by that file as first read (the file's date moves with any later write); the
            # mirror is renewed below. A local move: nothing is copied from the board.
            try:
                hand_units.settle_touch(path)
            except (OSError, calibration_store.NewerCalibrationError) as exc:
                migrate = False
                logger.warning("could not move the touch zero orca_core 0.14 wrote into %s out of it (%s); "
                               "it is used, dated by that file, this session", path, exc)
        zero, computer, _ = hand_units.read_touch_zero(path or None)
        board = self._board_versions()[TOUCH] if path else None
        in_force = hand_units.winner(computer, board)
        if in_force == BOARD:
            zero = dict(hand_units.board_contents(self._board_store)[TOUCH] or {})
        self._touch_zero = zero if in_force else {}
        self._units = {**self._units, TOUCH: {"in_force": in_force, "computer": computer, "board": board}}
        if migrate and in_force is not None:
            try:
                hand_units.mirror_touch(path, self._touch_zero)
            except (OSError, calibration_store.NewerCalibrationError) as exc:
                logger.warning("could not renew the copy of the touch zero in %s (%s)", path, exc)

    def _mirror_touch_zero(self) -> None:
        """calibration.yaml's touch keys mirror the zero in force (for orca_core 0.14)."""
        self._read_touch_zero()
        path = self._calibration_file()
        if path and self._units[TOUCH]["in_force"] is not None:
            hand_units.mirror_touch(path, self._touch_zero)

    def touch_zero_in_force(self) -> dict:
        """The tactile zero in force: ``{"zero": {sensor_offsets, resultant_offsets,
        taxel_noise_gates}, "in_force": "computer" | "board" | None, "path"}`` --
        this computer's ``touch_zero.yaml`` or the board's, whichever was chosen
        later (a cleared zero is a choice too: nothing). Never talks to the board."""
        path = self._calibration_file() or None
        return {"zero": copy.deepcopy(self._touch_zero), "in_force": (self._units.get(TOUCH) or {}).get("in_force"),
                "path": hand_units.touch_zero_path(path) if path else None}

    def keep_touch_zero(self, zero: dict | None) -> str:
        """Make ``zero`` (``sensor_offsets``, ``resultant_offsets``,
        ``taxel_noise_gates``; ``None``: cleared) this hand's touch zero, measured
        and chosen now (after the board's, whatever its date), in its
        ``touch_zero.yaml``; the one it replaces is kept as
        ``touch_zero.previous.yaml``. Returns the file written.

        Raises:
            RuntimeError: the hand's folder is not known yet.
            NewerCalibrationError: a newer orca_core wrote the zero's file.
        """
        path = self._calibration_file()
        if not path:
            raise RuntimeError("this hand's folder is not known yet, so a zero could not be kept: "
                               "connect it with its motors powered once, then zero again")
        calibration_store.check_writable(hand_units.touch_zero_path(path))
        written = hand_units.write_touch_zero(
            path, zero, how=hand_units.HOW_MEASURED if zero else hand_units.HOW_CLEARED,
            beat=self._board_rival(TOUCH))
        self._mirror_touch_zero()
        return written

    @property
    def units_info(self) -> dict:
        """Per unit (``motor``, ``touch``, ``ranges``): ``in_force`` (``"computer"``,
        ``"board"`` or ``None`` with neither), the dates of this computer's and
        the board's version (``{"measured_at", "chosen_at", "how"}``, ``None``
        where there is none), and ``board_source``: where the board's comes from
        (:attr:`board_store_source`: read at connect, written, the copy last
        read, or that copy for a store unreadable at connect). Never talks to
        the board."""
        source = (self.board_store_source or {}).get("source")
        out = {}
        for unit in UNITS:
            u = self._units.get(unit) or {}
            out[unit] = {**hand_units.describe(u.get("computer"), u.get("board"), u.get("in_force")),
                         "board_source": source if u.get("board") is not None else None}
        return out

    def choose_version(self, unit: str, version: str) -> dict:
        """Make this computer's (``"computer"``) or the board's (``"board"``)
        version of ``unit`` the one in force: it is chosen now (a second after
        the other one when that is dated ahead), so it wins at every connect
        until another is chosen. The board's is applied from its store, never
        copied. It is put in force now, or, while the joint loop runs (which
        keeps the map it started with), at the next connect. Returns
        :attr:`units_info`.

        Raises:
            ValueError: an unknown unit or version.
            RuntimeError: there is no such version, the hand's folder is not
                known, or a task is running.
        """
        if self.task_running:
            raise RuntimeError("choose_version() while a task is running is not supported; stop the task first")
        if unit not in UNITS or version not in (COMPUTER, BOARD):
            raise ValueError(f"choose {COMPUTER!r} or {BOARD!r} for one of {UNITS}")
        if not self.hand_dir:
            raise RuntimeError("connect the hand first: its folder is not known yet")
        units = self.units_info
        if version == BOARD:
            choice = hand_units.board_choice(self._board_store, unit)
            choice["at"] = hand_units.later_than((units[unit]["computer"] or {}).get("chosen_at"))
            hand_store.update_hand(self.hand_dir, **{
                hand_units.BOARD_CHOICES_KEY: {**self._board_choices(), unit: choice}})
        elif units[unit]["computer"] is None:
            raise RuntimeError(f"this computer holds no {hand_units.LABELS[unit]} for the hand")
        else:
            beat = (units[unit]["board"] or {}).get("chosen_at")
            if unit == MOTOR:
                calibration_store.choose(self._calibration_file(), hand_units.HOW_KEPT, beat=beat)
            elif unit == TOUCH:
                hand_units.choose_touch_zero(self._calibration_file(), hand_units.HOW_KEPT, beat=beat)
            else:
                hand_units.choose_joint_ranges(self.hand_dir, hand_units.HOW_KEPT, at=hand_units.later_than(beat))
        logger.info("the %s in force for this hand is now %s's", hand_units.LABELS[unit],
                    "the board" if version == BOARD else "this computer")
        if unit == TOUCH:
            self._mirror_touch_zero()
        try:
            self._refuse_routine_while_loop_runs("choose_version")
        except RuntimeError:
            return self.units_info              # in force at the next connect
        self._use_folder(self.hand_dir, reload=True)
        return self.units_info

    # orca_core 0.14's board-calibration offer, for its callers (orca_ui main): mapped onto the units above.

    def board_calibration_newer(self) -> dict | None:
        """Deprecated: see :attr:`units_info`. ``{"board": {"sequence", "calibrated_at"},
        "computer": {...}}`` while the board's motor calibration is in force over one this
        computer holds by its date alone (not chosen here), else ``None``. Never talks to the board."""
        warnings.warn("OrcaHand.board_calibration_newer() is deprecated: use units_info",
                      DeprecationWarning, stacklevel=2)
        return self._board_motor_offer()

    def keep_computer_calibration(self) -> dict | None:
        """Deprecated: ``choose_version("motor", "computer")``, for the board calibration
        :meth:`board_calibration_newer` reports. Returns that pair of stamps (``None``: none)."""
        warnings.warn('OrcaHand.keep_computer_calibration() is deprecated: use choose_version("motor", "computer")',
                      DeprecationWarning, stacklevel=2)
        stamps = self._board_motor_offer()
        if stamps is not None:
            self.choose_version(MOTOR, COMPUTER)
        return stamps

    def adopt_board_calibration(self) -> dict:
        """Deprecated: ``choose_version("motor", "board")``. The board's motor calibration is in
        force from now (applied from its store, not copied). Returns :attr:`calibration_info`.

        Raises:
            RuntimeError: the board held no calibration at connect, or a task or the joint loop is running.
        """
        warnings.warn('OrcaHand.adopt_board_calibration() is deprecated: use choose_version("motor", "board")',
                      DeprecationWarning, stacklevel=2)
        self._refuse_while_busy("adopt_board_calibration")
        self.choose_version(MOTOR, BOARD)
        return self.calibration_info

    def _board_motor_offer(self) -> dict | None:
        motor = self._units.get(MOTOR) or {}
        board = motor.get("board")
        if motor.get("in_force") != BOARD or motor.get("computer") is None or board is None \
                or board.how == hand_units.HOW_BOARD:
            return None
        computer = calibration_store.read_document(self._calibration_file() or None)
        return {"board": calibration_store.stamp_of(self._motor_board_doc or {}),
                "computer": calibration_store.stamp_of(computer)}

    @property
    def board_store_known(self) -> bool:
        """Whether this session knows what the hand's board holds: the board was
        asked at connect (or written since), or the copy last read
        (``board.bin``) was taken in its place. Never talks to the board."""
        return self._board_store is not None or (
            self._board_asked_for is not None and self._board_asked_for == self._hand_id)

    @property
    def board_store_source(self) -> dict | None:
        """Where :attr:`board_joint_ranges` comes from, for saying how sure it is:
        ``{"source": ..., "copy_from": ...}`` with source ``"connect"`` (the board
        was read at this connect), ``"written"`` (this session wrote it since),
        ``"copy"`` (the copy last read, ``board.bin``, from ``copy_from``: the
        board was not asked) or ``"unreadable"`` (the board's store could not be
        read at connect; the ranges are the copy's from ``copy_from``, or none
        without one). ``None`` when nothing is known. Never talks to the board."""
        if not self.board_store_known:
            return None
        return dict(self._board_store_source) if self._board_store_source else None

    @property
    def board_joint_ranges(self) -> dict | None:
        """The joint ranges (store section 16) the hand's board held when last
        read: at connect, or after this session wrote it. ``None`` when it holds
        none, or nothing is known (:attr:`board_store_known`). Never talks to
        the board, so it never takes the port from the connected hand."""
        ranges = self._board_store.joint_ranges if self._board_store is not None else None
        return copy.deepcopy(ranges) if ranges else None

    # ------------------------------------------------------------------
    # Hardware version
    # ------------------------------------------------------------------

    @property
    def hardware_version(self) -> int | None:
        """The hardware version in force (200 = v2.0.0, 210 = v2.1.0, 211 = v2.1.1),
        ``None`` while unknown: the session override, else what the board
        reported, else a pin in config.yaml."""
        return self.config.hardware_version

    @property
    def board_hardware_version(self) -> int | None:
        """The version the hand's board reported; ``None`` without a board."""
        return self._board_hardware_version

    @property
    def board_firmware_version(self) -> int | None:
        """The firmware version the hand's board reported at connect; ``None``
        without a board, or when its firmware does not say."""
        return self._board_firmware_version

    @property
    def hardware_version_override(self) -> int | None:
        """The version chosen for this session with :meth:`set_hardware_version`."""
        return self._hardware_version_override

    def set_hardware_version(self, version: int | None) -> int | None:
        """Use ``version`` for this hand for this session only; ``None`` goes back
        to the board's (or config.yaml's). Never written anywhere, and cleared
        when a different hand connects. Returns the version in force.

        Raises:
            ValueError: ``version`` is not a non-negative whole number.
            RuntimeError: a task or the joint loop is running.
        """
        self._refuse_while_busy("set_hardware_version")
        if version is not None and (
            isinstance(version, bool) or not isinstance(version, int) or version < 0
        ):
            raise ValueError(f"a hardware version is a non-negative whole number, got {version!r}")
        self._hardware_version_override = normalize_hardware_version(version)
        self._apply_hardware_version()
        return self.hardware_version

    def _yaml_hardware_version_pin(self) -> int | None:
        config_path = self.config.config_path or ""
        raw = load_config(config_path).get(HARDWARE_VERSION) if os.path.isfile(config_path) else None
        if isinstance(raw, int) and not isinstance(raw, bool):
            return normalize_hardware_version(raw)
        return None

    def _apply_hardware_version(self) -> None:
        """Put the version in force: override, else the board's, else config.yaml's pin.

        The board's version belongs to this physical hand and config.yaml's to
        every hand loaded from it, so a pin only speaks for a hand with no board.
        """
        board = self._board_hardware_version
        pinned = self._pinned_hardware_version
        version = next((v for v in (self._hardware_version_override, board, pinned)
                        if v is not None), None)
        if version == self.config.hardware_version:
            return
        if self._hardware_version_override is None and pinned is not None \
                and board is not None and board != pinned:
            logger.warning(
                "config.yaml pins hardware_version=%r but this hand's board reports %r; "
                "the board's is used (a pin only applies to a hand with no board).",
                pinned, board)
        self._rebuild_config(version)

    def _rebuild_config(self, version: int | None) -> None:
        """Put ``version``'s map and ranges in force, rebuilt from the config's
        base (never layered on the config in force), with the ranges measured
        on this hand on top. Ranges that are gone from this hand's file, or
        belonged to a hand connected earlier, are no longer in force."""
        # Ranges put in force by a caller (with_measured_ranges) stay; those
        # this hand's file put in force last time are replaced by its ranges now.
        kept = {joint: rom for joint, rom in self.config.measured_joint_roms_dict.items()
                if joint not in self._measured_range_joints}
        base = dataclasses.replace(self.config, measured_joint_roms_dict={})._without_hardware_version()
        config = base.with_hardware_version(version) if version is not None else base
        measured = {**kept, **self._joint_ranges}
        self._measured_range_joints = frozenset(self._joint_ranges)
        self.config = config.with_measured_ranges(measured) if measured else config
        # One assignment, so a reader never sees one hand's joints with another's origin.
        self._joint_ranges_info = (
            {"source": "measured", **self._joint_ranges_origin,
             "joints": sorted(self._joint_ranges), **self._map_info()}
            if self._joint_ranges else _MODEL_RANGES_INFO)

    # ------------------------------------------------------------------
    # Joint ranges measured on this hand
    # ------------------------------------------------------------------

    @property
    def joint_ranges_info(self) -> dict:
        """Where this hand's joint ranges come from. ``source`` is ``"model"``
        (the model's ranges; every other field empty) or ``"measured"`` (on this
        hand, at ``measured_at``, for ``joints``). ``stored_on`` says where
        measured ranges are kept: ``"file"``, the ``joint_ranges.yaml`` at
        ``path``, or ``"board"``, the hand's board store, in force while there
        is no such file (``path`` is then ``None``). When a joint map was
        measured with the ranges (:attr:`joint_map`), ``map`` is its kind
        (``"coupled-hinge"``), ``map_shape`` the shared shape it was fitted
        with and ``map_joints`` the joints it maps; without one these keys are
        absent and motor positions map to angles along the ranges' lines.
        ``map_approximate`` (:attr:`map_approximate_joints`), present only while
        a motor cannot be read, names the joints whose angles are approximate."""
        info = self._joint_ranges_info
        approximate = self.map_approximate_joints if "map_joints" in info else {}
        return {**info, "joints": list(info["joints"]),
                **({"map_joints": list(info["map_joints"])} if "map_joints" in info else {}),
                **({"map_approximate": approximate} if approximate else {})}

    @property
    def joint_map(self):
        """The joint map in force (:class:`orca_core.joint_map.JointMap`),
        measured with the joint ranges in force; ``None`` when the hand maps
        motor positions to angles along the ranges' straight lines."""
        return self._joint_map

    def _map_info(self) -> dict:
        jm = self._joint_map
        if jm is None:
            return {}
        return {"map": joint_map.KIND, "map_shape": jm.shape, "map_joints": list(jm.joints)}

    @property
    def map_approximate_joints(self) -> dict:
        """Joints whose angle through the joint map is approximate, each with the joints it is
        coupled to whose motor cannot say where it is (absent from the bus, or not calibrated):
        those are taken at rest, wherever they really sit. Empty when every motor reads."""
        jm = self._joint_map
        if jm is None or self._motor_client is None:
            return {}
        unknown = self._map_unknowable()
        out = {}
        for j in jm.joints:
            if j in unknown:
                continue
            i = jm.index[j]
            partners = sorted(p for p in unknown
                              if jm.lin[i, jm.index[p]] != 0.0 or jm.hinge[i, jm.index[p]] != 0.0)
            if partners:
                out[j] = partners
        return out

    def _read_joint_ranges(self, folder: str) -> None:
        """The ranges in force: ``joint_ranges.yaml`` in ``folder`` or the
        board's, whichever was chosen later (a tie: the file's). The board's are
        applied from its store, never written to a file."""
        path = os.path.join(folder, hand_store.JOINT_RANGES_FILE)
        file_doc = hand_store.read_joint_ranges(folder, self.config.joint_ids)
        held = self.board_joint_ranges
        board_doc = hand_store.applicable_joint_ranges(
            held, self.config.joint_ids, "this hand's board store",
            unknown_joints_level=logging.DEBUG) if held else {}
        computer = hand_units.file_version(file_doc, "measured_at", path) if file_doc else None
        board = self._board_versions()[RANGES] if board_doc else None
        in_force = hand_units.winner(computer, board)
        self._units = {**self._units, RANGES: {"in_force": in_force, "computer": computer, "board": board}}
        doc, origin = file_doc, {"stored_on": "file", "path": path}
        if in_force == BOARD:
            doc, origin = board_doc, {"stored_on": "board", "path": None}
        version = board if in_force == BOARD else computer
        self._joint_ranges = doc.get("joint_roms") or {}
        self._joint_map = joint_map.from_ranges_doc(
            doc, self.config.joint_ids, path if in_force != BOARD else "this hand's board store") \
            if doc else None
        self._commanded_shares = {}
        self._modes_stale = True
        self._joint_ranges_origin = (
            {"measured_at": doc.get("measured_at"),
             "chosen_at": version.chosen_at if version else None, **origin} if doc else {})

    def _model_name(self) -> str:
        config_path = self.config.config_path or ""
        if config_path:
            return os.path.basename(os.path.dirname(os.path.abspath(config_path)))
        return str(getattr(self.config, "type", "") or "hand")

    def _contact_board(self, port: str) -> "board_sync.BoardContact":
        hint = self._board_hint
        if hint is not None and hint[0] == port and hint[1].info is None \
                and not board_sync.is_board_port(port):
            # Detection already found a plain adapter here: no board to ask.
            return hint[1]
        return board_sync.contact_board(port, cached_store=self._cached_board_store)

    @staticmethod
    def _cached_board_store(info) -> bytes | None:
        hand_id = hand_store.resolve_hand_id(info.serial, info.board_id)
        if hand_id is None:
            return None
        try:
            return (hand_store.hand_dir(hand_id) / hand_store.BOARD_STORE_FILE).read_bytes()
        except OSError:
            return None

    def _settle_identity(self, contact: "board_sync.BoardContact") -> None:
        """Decide which physical hand this is and point its files at its folder.

        Raises:
            ConnectionError: a controller board is there but never said which
                hand it is; guessing would file this hand's files elsewhere.
                Or its board reports the other side than this hand's model:
                that model's map would drive it wrong.
        """
        if contact.silent_board:
            raise ConnectionError(
                "the hand's controller board did not report its identity, so its files "
                "cannot be told apart from another hand's; reconnect the hand (unplug "
                "it and plug it back in if this repeats)")
        info = contact.info
        sides = ("left", "right")
        if info is not None and info.side in sides and self.config.type in sides \
                and info.side != self.config.type:
            raise ConnectionError(
                f"the board on this port reports a {info.side} hand, but {self._model_name()} "
                f"is a {self.config.type} hand's model; load a {info.side} model")
        serial = info.serial if info is not None else None
        board_id = info.board_id if info is not None else None
        from_board = hand_store.resolve_hand_id(serial, board_id, contact.usb_serial)
        hand_id = from_board or hand_store.no_board_hand_id(self._model_name())
        try:
            folder, created = hand_store.open_hand_folder(
                hand_id, serial=serial, board_id=board_id)
            hand_store.record_contact(
                folder, hand_id, model=self._model_name(), serial=serial, board_id=board_id)
        except OSError as exc:
            logger.warning("cannot use the hand folder for %s under %s (%s); this hand's "
                           "files will not be kept and it reads as uncalibrated",
                           hand_id, hand_store.orca_home(), exc)
            folder = None
        if self._hand_id is not None and hand_id != self._hand_id:
            # A different hand: versions known for the last one are not this one's.
            self._hardware_version_override = None
            self._board_hardware_version = None
        self._hand_id, self._board_hand_id = hand_id, from_board
        self._board_id = board_id.upper() if board_id else None
        self._board_firmware_version = info.fw_version if info is not None else None
        if info is not None:
            self._board_hardware_version = normalize_hardware_version(info.hw_version)
        self._apply_hardware_version()
        if folder is None:
            self._use_no_folder()
            return
        if created:
            config_dir = os.path.dirname(self.config.config_path or "")
            legacy = hand_store.find_legacy_files(config_dir)
            if legacy:
                hand_store.update_hand(folder, **{LEGACY_KEY: legacy})
                logger.warning(
                    "found per-hand files from an older orca_core beside %s (%s); they are "
                    "not used: this hand's files now live in %s, so calibrate it again",
                    config_dir, ", ".join(os.path.basename(p) for p in legacy), folder)
        self._take_board_store(str(folder), contact.store, unread=contact.store_unread)
        # The folder is the source of truth: another hand object (an operation's
        # fresh hand) may have calibrated this hand since it was last read.
        self._use_folder(str(folder), reload=True)

    def _settle_identity_without_motors(self) -> None:
        """Settle which hand this is without opening the motor bus: the board
        answers on the motor port whether or not the motors have power.

        Raises:
            ConnectionError: a controller board there never said which hand it is.
        """
        port = self.config.port
        if port == "auto":
            port = auto_detect_port(self.config.motor_type) or find_single_usb_serial_port()
        self._settle_identity(self._contact_board(port) if port else board_sync.NO_BOARD)

    def _use_stored_hand(self, hand_id: str) -> str:
        """Take the files of the hand filed under ``hand_id`` without connecting:
        its joint ranges and calibration, under the hardware version its board
        reported when last read (unless this session chose one). What its board
        holds is the copy last read (``board.bin``), unless this session asked
        that hand's board itself. Returns the folder."""
        folder = str(hand_store.hand_dir(hand_id))
        if self._board_asked_for != hand_id:
            self._board_store = self._last_board_store(folder)
            self._board_store_source = ({"source": "copy", "copy_from": self._board_copy_date(folder)}
                                        if self._board_store else None)
        self._hand_id = hand_id
        if self._board_hardware_version is None and self._board_store is not None:
            self._board_hardware_version = normalize_hardware_version(
                self._board_store.identity.hw_version)
        self._apply_hardware_version()
        self._use_folder(folder, reload=True)
        return folder

    @staticmethod
    def _board_copy_date(folder: str) -> str | None:
        """When the copy of the board's store (``board.bin``) was last written."""
        try:
            mtime = os.path.getmtime(os.path.join(folder, hand_store.BOARD_STORE_FILE))
        except OSError:
            return None
        return datetime.fromtimestamp(mtime, timezone.utc).astimezone().isoformat(timespec="seconds")

    @staticmethod
    def _last_board_store(folder: str) -> "board_store.BoardStore | None":
        """The board store last read for this hand (``board.bin``), if readable."""
        try:
            with open(os.path.join(folder, hand_store.BOARD_STORE_FILE), "rb") as file:
                return board_store.unpack(file.read())
        except (OSError, board_store.BoardStoreError):
            return None

    def _use_folder(self, folder: str, reload: bool = False) -> None:
        """Read and write this hand's files in ``folder`` from now on."""
        calibration = (self.config.calibration_path if self._explicit_calibration
                       else os.path.join(folder, hand_store.CALIBRATION_FILE))
        moved = folder != self.config.hand_dir or calibration != self.config.calibration_path
        self.config = dataclasses.replace(self.config, hand_dir=folder, calibration_path=calibration)
        self._read_joint_ranges(folder)
        self._rebuild_config(self.config.hardware_version)
        if (moved or reload) and not self._explicit_calibration:
            self._load_calibration(calibration)
            self._sanity_check()
        self._read_touch_zero()

    def _use_no_folder(self) -> None:
        """This hand has no folder: nothing read from a folder earlier stays in
        force, and only a calibration file the caller named is kept."""
        calibration = self.config.calibration_path if self._explicit_calibration else ""
        self.config = dataclasses.replace(self.config, hand_dir="", calibration_path=calibration)
        self._board_store = None
        self._board_asked_for = None
        self._board_store_source = None
        self._joint_ranges, self._joint_ranges_origin = {}, {}
        self._joint_map, self._commanded_shares = None, {}
        self._rebuild_config(self.config.hardware_version)
        if not self._explicit_calibration:
            self._load_calibration(None)
        self._read_touch_zero()

    def __del__(self):
        # Best-effort release of every link the subclass opened; a hand whose
        # __init__ raised can lack the attributes disconnect() touches.
        try:
            self.disconnect()
        except Exception:
            pass

    # ------------------------------------------------------------------
    # Calibration state — thin views onto self.calibration
    # ------------------------------------------------------------------

    @property
    def config(self) -> OrcaHandConfig:
        """The hand's configuration. Replacing it with one whose joint map or
        ranges differ re-derives the calibration in force from what was measured."""
        return self._config

    @config.setter
    def config(self, value: OrcaHandConfig) -> None:
        self._config = value
        if getattr(self, "_stored_calibration", None) is not None and (
            self._derivation_key(value) != self._derived_for
        ):
            self._derive_calibration()

    @property
    def calibration(self) -> CalibrationResult:
        """The current :class:`~orca_core.calibration.CalibrationResult`."""
        return self._calibration

    @calibration.setter
    def calibration(self, value: CalibrationResult) -> None:
        # Taken as measured under the config in force now, except limits this
        # config dropped and ``value`` leaves untouched: those stay as stored.
        fingerprint = joint_fingerprints(self.config)
        stored = value
        kept = self._dropped_limits_left_alone(value, fingerprint)
        if kept:
            fingerprint.update({joint: self._stored_fingerprint[joint] for joint in kept})
            limits = {**value.motor_limits_dict, **dict(kept.values())}
            stored = dataclasses.replace(value, motor_limits_dict=limits)
            stored = dataclasses.replace(stored, calibrated=value.calibrated or all(
                stored._motor_has_limits(m) for m in limits))
        self._stored_calibration = stored
        self._stored_fingerprint = fingerprint
        self._derived_for = self._derivation_key(self.config)
        self._calibration = value
        # Re-arm the warn-once set so a recalibration re-reports motors that
        # are still missing calibration data.
        self._uncalibrated_warned.clear()

    def _dropped_limits_left_alone(self, value: CalibrationResult, fingerprint: dict) -> dict:
        """``{joint: (motor_id, stored limits)}`` for joints the config in force
        dropped (measured against another motor or direction) whose limits
        ``value`` leaves as the dropped view had them: a calibration of other
        joints neither erases them nor labels them as taken under this config."""
        stored = getattr(self, "_stored_calibration", None)
        in_force_now = getattr(self, "_calibration", None)
        if stored is None or in_force_now is None:
            return {}
        kept = {}
        for joint in _mismatched_joints(self._stored_fingerprint, fingerprint):
            motor_id = self.config.joint_to_motor_map.get(joint)
            limits = stored.motor_limits_dict.get(motor_id)
            if joint not in self._stored_fingerprint or not limits or None in limits:
                continue
            if list(value.motor_limits_dict.get(motor_id) or [None, None]) != list(
                    in_force_now.motor_limits_dict.get(motor_id) or [None, None]):
                continue  # measured again
            kept[joint] = (motor_id, list(limits))
        return kept

    def _derivation_key(self, config: OrcaHandConfig):
        """What the calibration in force depends on besides the measurements."""
        return (
            tuple(sorted(config.joint_to_motor_map.items())),
            tuple(sorted(config.joint_inversion_dict.items())),
            tuple(sorted((j, tuple(r)) for j, r in config.joint_roms_dict.items())),
            tuple(sorted(config.measured_joint_roms_dict)),
        )

    def _derive_calibration(self) -> None:
        """Rebuild the calibration in force from the stored measurements: ratios
        from the limits and the ranges in force, and joints whose motor or
        directions changed since they were measured dropped."""
        result, dropped = in_force(
            self._stored_calibration, self._stored_fingerprint, self.config,
            prefer_config=self.config.measured_joint_roms_dict,
        )
        if dropped:
            logger.warning(
                "calibration of %s was taken with a different motor mapping or "
                "calibration sequence than this config's; those joints read as "
                "uncalibrated until they are calibrated again", ", ".join(dropped))
        self._derived_for = self._derivation_key(self.config)
        self._calibration = result
        self._uncalibrated_warned.clear()
        # Wrap offsets were judged against the limits in force before; the next
        # motor conversion detects them again against these.
        self._wrap_offsets_dict = None

    def _load_calibration(self, path: str | None) -> None:
        """Make the calibration in force the stored calibration, and derive the
        one in force from it: the document at ``path`` (none: empty), or the
        board's when it was chosen later (never for a calibration file the
        caller named). A document whose values are not a calibration's is set
        aside like an unreadable one."""
        doc = calibration_store.read_document(path)
        doc = {k: v for k, v in doc.items()
               if k not in hand_units.TOUCH_ZERO_KEYS and k != hand_units.MIRROR_KEY}
        computer = calibration_store.version_of(doc) if doc.get(MOTOR_LIMITS_DICT) else None
        board, board_doc = None, None
        if path and not self._explicit_calibration and self._board_store is not None:
            board_doc = hand_units.board_contents(self._board_store)[MOTOR]
            board = self._board_versions()[MOTOR] if board_doc else None
        in_force = hand_units.winner(computer, board)
        self._units = {**self._units, MOTOR: {"in_force": in_force, "computer": computer, "board": board}}
        self._motor_board_doc = None
        if in_force == BOARD:
            try:
                self._take_calibration_document({**board_doc, calibration_store.SOURCE: "board"})
                self._motor_board_doc = dict(board_doc)
                return
            except (AttributeError, KeyError, TypeError, ValueError, OverflowError) as exc:
                logger.warning("the calibration on this hand's board is not one (%s); this "
                               "computer's is used", exc)
                self._units = {**self._units, MOTOR: {"in_force": COMPUTER if computer else None,
                                                      "computer": computer, "board": None}}
        try:
            self._take_calibration_document(doc)
        except (AttributeError, KeyError, TypeError, ValueError, OverflowError) as exc:
            hand_store._set_aside(path, f"not a calibration: {exc}")
            self._units = {**self._units, MOTOR: {"in_force": None, "computer": None, "board": None}}
            self._take_calibration_document({})

    def _copy_board_calibration(self, path: str, keep_dates: bool = False) -> None:
        """The board's calibration in force becomes this computer's file, to be
        changed (chosen now; ``keep_dates``: with the board's dates, as the one
        a new calibration keeps to go back to); the computer's own becomes the
        previous."""
        board = (self._units.get(MOTOR) or {}).get("board")
        dated = keep_dates and board is not None and board.chosen_at
        calibration_store.adopt(path, self._motor_board_doc, source="board",
                                how=(board.how or hand_units.HOW_BOARD) if dated else hand_units.HOW_CHANGED,
                                chosen_at=board.chosen_at if dated else
                                hand_units.later_than(board.chosen_at if board is not None else None),
                                keep_sequence=True)
        logger.info("the calibration in force, the board's, is now kept in %s", path)
        self._motor_board_doc = None

    def _note_calibration_file(self, doc: dict) -> None:
        """This computer's file now holds ``doc``, the calibration in force."""
        self._calibration_doc_stamp = calibration_store.stamp_of(doc)
        board = (self._units.get(MOTOR) or {}).get("board")
        self._units = {**self._units, MOTOR: {"in_force": COMPUTER, "board": board,
                                              "computer": calibration_store.version_of(doc)}}
        self._motor_board_doc = None

    def _take_calibration_document(self, doc: dict) -> None:
        self._calibration_doc_stamp = calibration_store.stamp_of(doc)
        frame = doc.get(ROM_FRAME_KEY)
        self._rom_frame = frame if frame in ROM_FRAMES else ROM_FRAME_ANCHOR
        self._stored_calibration = result_from_mapping(doc, self.config.motor_ids)
        fingerprint = doc.get(FINGERPRINT)
        self._stored_fingerprint = fingerprint if isinstance(fingerprint, dict) else None
        self._derive_calibration()

    def _calibration_file(self, create: bool = False) -> str:
        """The calibration file this hand reads and writes (``""`` while not
        known). ``create`` settles the folder of a hand that never connected,
        so a write always has somewhere to go.

        Raises:
            OSError: with ``create``, when there is nowhere to write it (the
                hand folder could not be made under ORCA_HOME, or the file's
                folder is not writable).
        """
        if create and not self.config.calibration_path and not self.is_connected():
            # A connected hand already tried its own folder; never re-file it as board-less.
            self._settle_identity(board_sync.NO_BOARD)
        path = self.config.calibration_path
        if create:
            if path:
                hand_store._refuse_packaged(path)
            folder = os.path.dirname(os.path.abspath(path)) if path else ""
            existing = folder
            while existing and not os.path.isdir(existing) and os.path.dirname(existing) != existing:
                existing = os.path.dirname(existing)  # the write makes the folders below it
            if not path or not os.access(existing, os.W_OK):
                raise OSError(
                    "this hand's calibration has nowhere to be kept: "
                    f"{folder or 'no hand folder could be made under ' + str(hand_store.orca_home())}"
                    " is not writable. Point ORCA_HOME at a writable folder (or pass a "
                    "writable calibration_path) and reconnect.")
        return path

    def _save_calibration(
        self,
        result: CalibrationResult,
        *,
        include_encoder: bool,
        start_run: bool = False,
        stamp: bool = False,
        in_progress: bool | None = None,
    ) -> str:
        """Write ``result``'s measurements to this hand's calibration file and
        return its path. ``start_run`` marks a new calibration: the replaced
        file becomes the previous one and the sequence goes up. ``stamp`` sets
        ``calibrated_at`` to now (a calibration run's later writes).
        ``in_progress`` marks a run's writes before its last."""
        path = self._calibration_file(create=True)
        fingerprint = joint_fingerprints(self.config)
        if result is self._calibration:
            # The hand's own: written with the dropped limits it left alone.
            result, fingerprint = self._stored_calibration, self._stored_fingerprint
        if self._motor_board_doc is not None:
            # The board's is in force: it is copied here first, so a new calibration
            # builds on it (its frame, its anchors) and keeps it as the one to go back to,
            # and a change to it is made on the copy.
            self._copy_board_calibration(path, keep_dates=start_run)
        doc = calibration_store.save(
            path, result, include_encoder=include_encoder,
            fingerprint=fingerprint,
            start_run=start_run, stamp=stamp, in_progress=in_progress,
            beat=self._board_rival(MOTOR),
        )
        self._note_calibration_file(doc)
        self._mirror_touch_zero()
        return path

    @property
    def calibration_info(self) -> dict:
        """What the console shows about this hand's calibration.

        ``path`` (the file read and written, ``None`` until the hand knows
        where its files are), ``sequence`` (calibrations of this hand on this
        computer), ``calibrated_at`` (UTC ISO, ``None`` if never), and
        ``previous``: the ``{sequence, calibrated_at}`` that
        :meth:`restore_previous_calibration` would bring back, or ``None``.
        ``stored_on``: where the calibration in force is kept, ``"file"``
        (``path``) or ``"board"`` (the hand's board, chosen later than this
        computer's file; nothing copied), ``None`` with none; ``chosen_at``:
        when it was last chosen (:mod:`orca_core.hand_units`).
        """
        path = self._calibration_file() or None
        previous = calibration_store.previous_stamp(path) if path else None
        motor = self._units.get(MOTOR) or {}
        in_force = motor.get("in_force")
        version = motor.get("board") if in_force == BOARD else motor.get("computer")
        return {"path": path, **self._calibration_doc_stamp, "previous": previous,
                "stored_on": {COMPUTER: "file", BOARD: "board"}.get(in_force),
                "chosen_at": version.chosen_at if version is not None else None}

    def restore_previous_calibration(self) -> dict:
        """Put the previous calibration back in force (and keep the one it
        replaces as the previous, so restoring again undoes this).

        Returns :attr:`calibration_info` afterwards.

        Raises:
            FileNotFoundError: no previous calibration is kept for this hand.
            RuntimeError: a task or the joint loop is running.
        """
        self._refuse_while_busy("restore_previous_calibration")
        path = self._calibration_file()
        if not path:
            raise FileNotFoundError("this hand has no calibration file yet")
        calibration_store.restore_previous(path)
        self._load_calibration(path)
        self._sanity_check()
        self._mirror_touch_zero()
        logger.info("previous calibration restored in %s", path)
        return self.calibration_info

    @property
    def motor_limits_dict(self) -> Dict[int, list]:
        return self.calibration.motor_limits_dict

    @property
    def joint_to_motor_ratios_dict(self) -> Dict[int, float]:
        return self.calibration.joint_to_motor_ratios_dict

    @property
    def effective_joint_roms_dict(self) -> Dict[str, list]:
        """Config ROMs overlaid with this hand's encoder-measured ROMs.

        The joint↔motor map is calibrated and evaluated in these degrees, so
        that on an encoder-equipped hand a commanded degree and a measured
        degree are the same unit. Joints without a measured ROM — every joint
        on a hand without encoders — fall back to the config nominal.

        This is the map's frame of reference, not a command limit: config ROMs
        remain the clamp applied by :meth:`OrcaHandConfig.clamp_joint_positions`
        and the denominator of :meth:`pose_from_fractions`. Ranges measured on
        the hand (:meth:`OrcaHandConfig.with_measured_ranges`) win over both.
        """
        measured = self.calibration.joint_roms_measured_dict
        if not measured:
            return self.config.joint_roms_dict
        roms = dict(self.config.joint_roms_dict)
        centered = self._rom_frame == ROM_FRAME_CENTERED
        for joint, rom in measured.items():
            if joint not in roms or joint in self.config.measured_joint_roms_dict:
                continue
            if centered:
                # Same measured span, but the excess/deficit vs the config
                # nominal is split equally onto both endpoints instead of
                # all landing on the lower one.
                lower, upper = roms[joint]
                half = ((rom[1] - rom[0]) - (upper - lower)) / 2.0
                roms[joint] = [lower - half, upper + half]
            else:
                roms[joint] = list(rom)
        return roms

    @property
    def rom_frame(self) -> str:
        """How measured joint travel is laid onto the config ROM: ``"anchor"``
        (flex hardstop pinned to the config upper) or ``"centered"`` (the
        measured-vs-config delta split equally onto both endpoints)."""
        return self._rom_frame

    def set_rom_frame(self, mode: str, persist: bool | None = None) -> None:
        """Switch the ROM frame for the joint↔motor map and encoder decode.

        Takes effect immediately for open-loop estimates and encoder decoding;
        a running joint-feedback loop keeps its snapshot until reconnect.
        Persisted to ``calibration.yaml`` so the choice survives restarts.
        """
        if mode not in ROM_FRAMES:
            raise ValueError(
                f"unknown rom frame {mode!r}; expected one of {ROM_FRAMES}"
            )
        self._rom_frame = mode
        if persist is None:
            persist = self._persist_calibration
        if persist:
            self._update_calibration_file({ROM_FRAME_KEY: mode})

    def _update_calibration_file(self, values: dict) -> None:
        """Set top-level keys of this hand's calibration file, atomically (the
        board's in force is copied here first: :meth:`_copy_board_calibration`)."""
        path = self._calibration_file(create=True)
        calibration_store.check_writable(path)
        if self._motor_board_doc is not None:
            self._copy_board_calibration(path)
        doc = calibration_store.read_document(path)
        doc.update(values)
        calibration_store.write(path, doc)
        self._note_calibration_file(doc)
        self._mirror_touch_zero()

    @property
    def calibrated(self) -> bool:
        return self.calibration.calibrated

    @property
    def wrist_calibrated(self) -> bool:
        return self.calibration.wrist_calibrated

    @property
    def absent_motor_ids(self) -> list[int]:
        """Configured motors that did not answer when the bus was opened."""
        client = self._motor_client
        return list(client.absent_motor_ids()) if client is not None else []

    @property
    def absent_joints(self) -> list[str]:
        """Joints whose motor did not answer, in the hand's joint order."""
        absent = set(self.absent_motor_ids)
        return [j for j in self.config.joint_ids
                if self.config.joint_to_motor_map.get(j) in absent]

    @property
    def motor_client(self) -> MotorClient | None:
        """The connected motor client, or ``None`` while disconnected.

        Advanced use only: reads and writes that race the hand's own bus
        traffic must go through the hand's lock-fenced methods instead.
        """
        return self._motor_client

    @property
    def last_read_ok(self) -> bool:
        """Whether the most recent motor read returned fresh data.

        ``False`` means the bus answered nothing and the last
        :meth:`get_motor_pos` / :meth:`get_motor_current` returned the client's
        stale cache. Qualifies only the single most recent read: check it right
        after the read it describes, before another can run.
        """
        return self._motor_client.last_read_ok

    def _create_motor_client(self) -> MotorClient:
        return create_motor_client(
            self.config.motor_type,
            self.config.motor_ids,
            self.config.port,
            self.config.baudrate,
        )

    def _trial_probe(self, port: str) -> "tuple[str | None, int | None]":
        """Probe ``port`` for a responding (motor_type, baudrate) combination."""
        return trial_probe(self.config, port)

    def _resolve_motor_driver(self, port: str) -> bool:
        """Resolve and verify ``motor_type``/``baudrate`` for ``port``.

        Values pinned in yaml fix that probe axis; with both pinned the probe
        still verifies the single combination against the bus. Returns False
        when no motor family responded.
        """
        motor_type, baudrate = self._trial_probe(port)
        if motor_type is None or baudrate is None:
            return False
        self.config = dataclasses.replace(
            self.config, motor_type=motor_type, baudrate=baudrate
        )
        # The control mode could only be checked against the union of families
        # until now; recheck against the one actually on the bus.
        self.config.validate_control_mode()
        return True

    def _connect_on_port(self, port: str, base_config: "OrcaHandConfig" = None) -> None:
        """Resolve the motor driver for ``port`` and open the client on it.

        Resolution starts from ``base_config`` (the yaml-pinned values), so a
        failed probe on an earlier port never leaks motor_type/baudrate into
        this attempt. Raises on failure so callers can run their recovery
        cascade.
        """
        self.config = dataclasses.replace(base_config or self.config, port=port)
        if not self._resolve_motor_driver(port):
            raise ConnectionError(
                f"no motor responded on {port} (check power and wiring)"
            )
        # Before the motor client takes the port: the one window to ask the
        # board which hand this is.
        self._settle_identity(self._contact_board(port))
        self._motor_client = self._create_motor_client()
        # The family is known now, so a config that says "default" gets its
        # current limits before anything reads them.
        self.config = self.config.with_family_currents(type(self._motor_client))
        self._unlimitable_motors_warned = False
        self._motor_modes = {}
        self._goal_currents = {}
        self._current_limits = {}
        self._mode_read_problem = "not read yet"
        self._modes_read_at = -math.inf
        self._modes_stale = True
        self._commanded_shares = {}
        self._seed_refuse_until = 0.0
        with self._motor_lock:
            self._motor_client.connect()
        absent = self.absent_joints
        if absent:
            logger.warning(
                "no motor answered for %s (motor IDs %s); maintenance routines "
                "leave these joints out", absent, self.absent_motor_ids)
        self._read_motor_modes()          # map motors only; nothing without a map

    def _try_port(
        self, port: str, base_config: "OrcaHandConfig"
    ) -> "Exception | None":
        """Attempt a connect on ``port``, returning the error on failure.

        On failure the opened client is closed and the config restored to
        ``base_config``, so every attempt in the cascade starts clean and a
        failed one can never leak an open (advisory-locked) port.
        """
        settled = self._identity_state()
        try:
            self._connect_on_port(port, base_config)
            return None
        except Exception as e:
            self._discard_motor_client()
            # Identity may have been settled before the failure: put back the
            # hand, folder and calibration this hand had before the attempt.
            self._restore_identity_state(settled)
            self.config = base_config
            return e

    # Everything a connect derives from which hand it is talking to.
    _IDENTITY_STATE = (
        "_hand_id", "_board_hand_id", "_board_id", "_board_firmware_version", "_board_store",
        "_board_hardware_version", "_hardware_version_override",
        "_joint_ranges", "_joint_ranges_origin", "_joint_ranges_info", "_joint_map",
        "_measured_range_joints", "_board_asked_for", "_board_store_source", "_touch_zero",
        "_stored_calibration", "_stored_fingerprint", "_derived_for", "_calibration",
        "_calibration_doc_stamp", "_rom_frame", "_wrap_offsets_dict", "_config",
        "_units", "_motor_board_doc",
    )

    def _identity_state(self) -> dict:
        return {name: getattr(self, name, None) for name in self._IDENTITY_STATE}

    def _restore_identity_state(self, state: dict) -> None:
        for name, value in state.items():
            setattr(self, name, value)

    def _discard_motor_client(self) -> None:
        """Drop the motor client, best-effort closing it first so a failed
        connect can't leak an open (and advisory-locked) serial port."""
        client, self._motor_client = self._motor_client, None
        if client is None:
            return
        try:
            client.disconnect()
        except Exception:
            pass
        else:
            time.sleep(self._port_close_settle_s)

    def connect(
        self, interactive: bool = True, engage_feedback: bool = True
    ) -> tuple[bool, str]:
        """Open connection to the motor bus.

        Resolves (port, motor_type, baudrate) at connect time: the values in
        ``config.yaml`` win when present; ``port: auto`` is auto-detected via
        the controller board's identity or the USB vendor ID (interactive
        picker as a last resort) and a missing motor_type/baudrate is found by
        pinging each candidate family from
        :data:`~orca_core.constants.MOTOR_BAUD_RATES`. Nothing resolved here is
        written back, so every connect re-probes what the yaml leaves unset.

        A port that was named (``port:`` in config.yaml, ``--motor-port``, a
        board pinned by a front-end) is the only one tried: if no motor answers
        there the connect fails, rather than auto-detection quietly finding a
        different hand.

        Idempotent: calling ``connect()`` on an already-connected hand is a
        no-op that returns success. Call :meth:`disconnect` first to force a
        fresh connection.

        Args:
            interactive: When ``False``, skip the terminal port picker that
                otherwise runs as a last resort for ``port: auto``, so headless
                callers (servers, GUIs) get a clean failure instead of a
                blocking prompt.
            engage_feedback: Accepted for signature parity with the
                joint-feedback hands; this hand has no loop to engage, so the
                value is ignored.

        Returns:
            A ``(success, message)`` tuple where *success* is ``True`` on a
            successful connection.
        """
        if self.is_connected():
            return True, "Already connected"

        existing_config = self.config
        first_port = self.config.port
        if self._resolved_port is not None and first_port == self._resolved_port:
            first_port = self._configured_port
        configured_port = first_port
        # A port detection found (load_hand) may still give way to the picker;
        # one somebody named never does.
        detected = self._board_hint is not None and self._board_hint[0] == first_port
        named = first_port != "auto" and not detected

        unresolved = None
        if first_port == "auto":
            found = auto_detect_port(self.config.motor_type) or find_single_usb_serial_port()
            if found is None:
                # Opening the literal "auto" reports a missing-file error that
                # reads like a config typo; name the real failure instead.
                unresolved = (
                    "no motor bus detected: no controller board answered "
                    "ORCA_ID? and no single known USB adapter is attached "
                    "(a port held open by another process cannot be probed)"
                )
            else:
                first_port = found

        error = unresolved or self._try_port(first_port, existing_config)
        if error is None:
            self._remember_ports(configured_port)
            return True, (
                f"Connection successful ({self.config.motor_type} @ "
                f"{self.config.port}, {self.config.baudrate} baud)"
            )
        if isinstance(error, HandConfigValidationError):
            # The motors answered; config.yaml is what is wrong. Trying other
            # ports cannot fix that.
            return False, f"config.yaml is not valid for the motors on {first_port}: {error}"
        logger.warning("Connection failed on %s: %s", first_port, error)
        if named:
            return False, (
                f"Connection failed on the pinned port {first_port}: {error}. A pinned "
                "port is never swapped for another, which could be a different hand; "
                "check its power and cable, or set port: auto to detect it."
            )
        # A detected port can vanish when its board re-enumerates under another
        # name; looking again finds it, also for a headless caller.
        again = unresolved is None and auto_detect_port(self.config.motor_type)
        if again and again != first_port:
            error = self._try_port(again, existing_config)
            if error is None:
                self._remember_ports(configured_port)
                return True, f"Connection successful with auto-detected port {again}"
            logger.warning("Connection failed on %s: %s", again, error)

        if not interactive:
            return False, f"Connection failed on {first_port}: {str(error)}"
        print("Please select a port from available devices:")
        chosen_port = get_and_choose_port()
        if chosen_port is None:
            return False, "Connection failed: No port selected"

        error = self._try_port(chosen_port, existing_config)
        if error is None:
            self._remember_ports(configured_port)
            return True, f"Connection successful with port {chosen_port}"
        return False, f"Connection failed with selected port: {str(error)}"

    def _remember_ports(self, configured: str) -> None:
        self._configured_port, self._resolved_port = configured, self.config.port

    def disconnect(self) -> tuple[bool, str]:
        """Disable torque (best-effort) and close the serial connection.

        The client is always closed and discarded, even when the torque
        disable fails, so :meth:`is_connected` reports ``False`` afterwards
        and a fresh :meth:`connect` starts from a clean state. Idempotent:
        calling it on an already-disconnected hand succeeds without touching
        the bus.

        Returns:
            A ``(success, message)`` tuple; *success* is ``False`` when the
            torque disable did not complete (the port is closed regardless).
        """
        if not self.is_connected():
            return True, "Disconnected successfully"
        self._abort_mode_reads()
        reader = self._modes_reader
        if reader is not None and reader is not threading.current_thread():
            reader.join(timeout=1.0)                # stops within one round trip
        failure = None
        with self._motor_lock:
            try:
                failed_ids = self.disable_torque()
                if failed_ids:
                    failure = (
                        f"torque disable was not acknowledged by motor IDs {failed_ids}"
                    )
                time.sleep(self._torque_disable_settle_s)
            except Exception as e:
                failure = f"torque disable failed: {e}"
            finally:
                self._discard_motor_client()
        if failure is not None:
            return False, f"Disconnected, but {failure}"
        return True, "Disconnected successfully"

    def is_connected(self) -> bool:
        """Return ``True`` if the motor client is connected.

        Returns:
            Connection status as a boolean.
        """
        return self._motor_client is not None and self._motor_client.is_connected

    def enable_torque(self, motor_ids: List[int] = None) -> List[int]:
        """Enable torque on the specified motors.

        Args:
            motor_ids: List of motor IDs to enable. Defaults to all motors.

        Returns:
            The motor IDs that did not acknowledge the change after the
            client's retries; an empty list means every motor acked.
            Failures are also logged, so best-effort callers may ignore
            the return value.
        """
        return self._set_torque(motor_ids, True)

    def disable_torque(self, motor_ids: List[int] = None) -> List[int]:
        """Disable torque on the specified motors.

        Args:
            motor_ids: List of motor IDs to disable. Defaults to all motors.

        Returns:
            The motor IDs that did not acknowledge the change after the
            client's retries; an empty list means every motor acked.
            Failures are also logged, so best-effort callers may ignore
            the return value.
        """
        return self._set_torque(motor_ids, False)

    def _set_torque(self, motor_ids: Optional[List[int]], enabled: bool) -> List[int]:
        """Switch torque on or off for ``motor_ids`` (all motors when ``None``); return the motors that did not ack."""
        motor_ids = self.config.motor_ids if motor_ids is None else motor_ids
        if not enabled:
            self._abort_mode_reads()                # a torque-off never waits on that read
        # The wish first: a write that raises still leaves what was asked (see below).
        if not getattr(self._recovering, "on", False):
            with self._torque_wish_lock:
                for motor_id in motor_ids:
                    self._torque_wanted[int(motor_id)] = enabled

        with self._motor_lock:
            failed_ids = list(self._motor_client.set_torque_enabled(motor_ids, enabled))
        # Remembered so fault recovery restores what the operator had rather
        # than energizing a hand they deliberately relaxed: per motor, what it
        # was asked for (poll_faults runs a recovery's enable only for a motor
        # wanted on; its own toggles are not a wish). The fault policy keeps
        # whether each faulted motor had torque, so a motor that recovers after
        # the hand went off and on again is not left limp. The hand-level flag:
        # enabling counts if any motor took it; disabling only once the whole
        # hand is off.
        if enabled:
            if len(failed_ids) < len(list(motor_ids)):
                self._torque_enabled = True
        elif not failed_ids and set(motor_ids) >= set(self.config.motor_ids):
            self._torque_enabled = False
        if failed_ids:
            logger.warning(
                "Torque %s not acknowledged by motor IDs: %s",
                "enable" if enabled else "disable",
                failed_ids,
            )
        return failed_ids

    def set_max_current(self, current: Union[float, List[float]]):
        """Set every motor's goal-current limit, in mA.

        In current-based position mode this bounds what the servo's position
        controller may draw. Each family writes it to its own goal-current
        register, quantized and clamped to the motor's hardware ceiling, which
        orca_core reads at connect and never writes. A motor whose model has no
        current register cannot be limited: it is named once per connect and
        left alone.

        Args:
            current: One value for all motors, or a per-motor list, in mA.

        Raises:
            ValueError: If a value is negative or non-finite, or a list does
                not have one entry per motor.
        """
        motor_ids = self.config.motor_ids
        if isinstance(current, (list, tuple, np.ndarray)):
            if len(current) != len(motor_ids):
                raise ValueError(
                    "Number of currents do not match the number of motors."
                )
            currents = [float(value) for value in current]
        else:
            currents = [float(current)] * len(motor_ids)
        if any(not math.isfinite(value) or value < 0 for value in currents):
            raise ValueError("Current limits must be non-negative finite values in mA.")

        # A read of the motors' modes in flight would save the goal currents from before this
        # write and call them fresh: stop it first, and one started before the lock was taken after.
        self._abort_mode_reads()
        with self._motor_lock:
            self._warn_unlimitable_motors_once()
            self._motor_client.write_desired_current(motor_ids, np.array(currents))
            self._abort_mode_reads()
            if self._joint_map is not None:
                # What the motors hold now, not what was asked: read back at once, or, within
                # _MODES_MIN_INTERVAL_S of the last read (a routine stepping the ceiling),
                # marked stale and read again when the joint loop next needs it.
                if time.monotonic() - self._modes_read_at >= self._MODES_MIN_INTERVAL_S:
                    self._read_motor_modes()
                else:
                    self._modes_stale = True

    def _warn_unlimitable_motors_once(self) -> None:
        """Name, once per connect, the motors whose model has no current register."""
        if self._unlimitable_motors_warned:
            return
        self._unlimitable_motors_warned = True
        unlimitable = [
            motor_id for motor_id, ceiling in self._motor_client.read_current_limits().items()
            if ceiling is None
        ]
        if unlimitable:
            logger.warning(
                "No current limit on %s: the motor has no current register, so "
                "set_max_current leaves it alone.",
                ", ".join(
                    f"{self.config.motor_to_joint_dict.get(motor_id, 'motor')} (motor {motor_id})"
                    for motor_id in unlimitable
                ),
            )

    def _unknown_motor_ids(self, motor_ids) -> List[int]:
        """The IDs in ``motor_ids`` that are not configured on this hand, in input order."""
        return [motor_id for motor_id in motor_ids if motor_id not in self.config.motor_ids]

    def get_servo_gains(self) -> "dict[int, ServoGains | None]":
        """Read every motor's own position-PID and feedforward gains.

        These are the servo's internal gains, not the host outer-loop PI that
        :meth:`OrcaHandJointFeedback.get_pid_gains` returns. Motors whose
        family does not expose them report ``None``.
        """
        with self._motor_lock:
            return self._motor_client.read_servo_gains(self.config.motor_ids)

    def set_servo_gains(self, gains: "dict[int, ServoGains]") -> None:
        """Set servo gains per motor, leaving ``None`` fields untouched.

        RAM registers, so they do not survive a power cycle: re-apply them
        whenever the hand is brought up. The client replays them itself after
        a motor reboot.
        """
        unknown = self._unknown_motor_ids(gains)
        if unknown:
            raise ValueError(f"unknown motor id(s): {sorted(unknown)}")
        with self._motor_lock:
            self._motor_client.write_servo_gains(gains)

    def get_servo_profile(self) -> "dict[int, ServoProfile | None]":
        """Read each motor's trajectory limits (SI units, 0.0 = disabled)."""
        with self._motor_lock:
            return self._motor_client.read_servo_profile(self.config.motor_ids)

    def set_servo_profile(self, profiles: "dict[int, ServoProfile]") -> None:
        """Set trajectory limits per motor, leaving ``None`` fields untouched.

        A non-zero limit rate-limits *streamed* targets as well as
        point-to-point moves, so it shapes teleop and replay too. RAM
        registers: re-apply on bring-up.
        """
        unknown = self._unknown_motor_ids(profiles)
        if unknown:
            raise ValueError(f"unknown motor id(s): {sorted(unknown)}")
        with self._motor_lock:
            self._motor_client.write_servo_profile(profiles)

    def set_control_mode(self, mode: str, motor_ids: List[int] = None):
        """Switch the operating mode of the specified motors.

        On motor families that offer multi-turn position control, the wrist
        motor is kept in ``multi_turn_position`` mode (4) when *mode* would
        otherwise be ``current_based_position`` (5) or ``current`` (0),
        because those modes are incompatible with the wrist joint's range of
        motion. Single-turn families take the requested mode for the wrist too.

        Args:
            mode: One of ``"current"``, ``"velocity"``, ``"position"``,
                ``"multi_turn_position"``, or ``"current_based_position"``.
            motor_ids: Motors to reconfigure. Defaults to all motors.

        Raises:
            ValueError: If *mode* is not recognised, is unsupported by the
                connected motor family, or *motor_ids* contains unknown IDs.
        """
        mode_value = MODE_MAP.get(mode)
        if mode_value is None:
            raise ValueError("Invalid control mode.")
        if mode not in self._motor_client.supported_modes:
            raise ValueError(
                f"{self.config.motor_type} motors do not support control mode "
                f"{mode!r}; supported: {sorted(self._motor_client.supported_modes)}."
            )

        # Holds the lock for the whole torque-off/mode-write/torque-on sequence
        # so it can't interleave with other bus traffic. A read of the motors' modes in flight
        # would save the modes from before this change: stop it first.
        self._abort_mode_reads()
        with self._motor_lock:
            if motor_ids is None:
                motor_ids = self.config.motor_ids
            elif self._unknown_motor_ids(motor_ids):
                raise ValueError("Invalid motor IDs.")

            if mode_value in (MODE_MAP[CURRENT_BASED_POSITION], MODE_MAP[CURRENT]):
                wrist_motor_id = self.config.joint_to_motor_map.get("wrist")
                if wrist_motor_id is not None and not self._motor_client.supports_multi_turn:
                    self._warn_single_turn_wrist(mode)
                elif wrist_motor_id is not None:
                    motor_ids_without_wrist = [
                        motor_id for motor_id in motor_ids if motor_id != wrist_motor_id
                    ]
                    try:
                        self._motor_client.set_operating_mode(
                            motor_ids_without_wrist, mode_value
                        )

                        if wrist_motor_id in motor_ids:
                            self._motor_client.set_operating_mode(
                                [wrist_motor_id], WRIST_MODE_VALUE
                            )
                    finally:
                        # A motor that did not ack the torque-off is skipped by the
                        # client without an error: record what each one now holds.
                        self._read_motor_modes(motor_ids)

                    return

            try:
                self._motor_client.set_operating_mode(motor_ids, mode_value)
            finally:
                self._read_motor_modes(motor_ids)

    _CAP_FRACTION = 0.8
    _MODES_YIELD_S = 0.001
    _MODES_MIN_INTERVAL_S = 0.5

    def _map_motor_ids(self) -> list:
        jm = self._joint_map
        if jm is None:
            return []
        absent = set(self.absent_motor_ids)
        ids = [self.config.joint_to_motor_map.get(j) for j in jm.joints]
        return [m for m in ids if m is not None and m not in absent]

    def _read_motor_modes(self, motor_ids=None) -> None:
        """Read back each map motor's operating mode, goal current and own current limit from
        the bus: the truth whoever set them (an EEPROM mode left by calibration, a console that
        never sets one, a motor that skipped a change). ``motor_ids``: a subset to refresh. A
        motor that does not answer is recorded as unknown (not capped); a failed full read keeps
        its reason for the joint loop to log. Nothing at all without a joint map."""
        client = self._motor_client
        mapped = self._map_motor_ids()
        if client is None or not mapped:
            return
        full = motor_ids is None or set(mapped) <= set(motor_ids)
        ids = mapped if full else [m for m in motor_ids if m in set(mapped)]
        if not ids:
            return
        # The motor lock is taken per round trip, never for the whole read, so the joint loop's
        # writes and a torque-off wait at most one transaction; an abort (disconnect, torque
        # off, the loop pausing its writes) stops the read between round trips.
        generation = self._modes_generation
        in_background = threading.current_thread() is self._modes_reader
        modes, currents, limits, problem = {}, {}, {}, None
        try:
            for m in ids:
                for store, read in ((modes, lambda: client.read_config_register(m, "operating_mode")),
                                    (currents, lambda: client.read_goal_currents([m]).get(m)),
                                    (limits, lambda: client.read_motor_current_limits([m]).get(m))):
                    if generation != self._modes_generation or not self.is_connected():
                        problem = "the read of the motors' modes was interrupted"
                        raise _ModesReadAborted
                    with self._motor_lock:
                        store[m] = read()
                    if in_background:
                        # Let a waiting writer (the joint loop, a torque-off) take the lock
                        # between round trips: a lock is not fair, and this thread would take it
                        # straight back. A caller in the foreground may hold it already (it is
                        # re-entrant): no sleep there.
                        time.sleep(self._MODES_YIELD_S)
        except _ModesReadAborted:
            pass
        except Exception as exc:                        # noqa: BLE001 - kept as the reason
            logger.debug("reading the motors' modes failed", exc_info=True)
            problem = f"the motors' modes could not be read ({exc})"
        with self._motor_lock:
            if generation != self._modes_generation:
                problem = problem or "the read of the motors' modes was interrupted"
            self._motor_modes.update({m: modes.get(m) for m in ids})
            self._goal_currents.update({m: currents.get(m) for m in ids})
            self._current_limits.update({m: limits.get(m) for m in ids})
            if problem is not None:
                self._modes_stale = True              # read again when next needed
                if full:
                    self._mode_read_problem = problem
            elif full:
                silent = [m for m in ids if None in (self._motor_modes.get(m), self._goal_currents.get(m),
                                                     self._current_limits.get(m))]
                self._mode_read_problem = (
                    f"motors {silent} did not report their mode, goal current and current limit"
                    if silent else None)
                self._modes_read_at = time.monotonic()
                self._modes_stale = False

    def _abort_mode_reads(self) -> None:
        """Stop a read of the motors' modes in flight (the background one above all) at its next
        round trip: on disconnect, torque off, and when the joint loop pauses its writes."""
        self._modes_generation += 1

    def _mode_write_done(self, stale: bool = True) -> None:
        """A write that changed what a motor holds is done: a read of the motors' modes started since
        the abort before it (the joint loop starts one while the record is stale) may hold what was
        there before, so it is stopped too, and the record is ``stale`` until read again."""
        with self._motor_lock:
            self._abort_mode_reads()
            if stale:
                self._modes_stale = True

    def _ensure_motor_modes(self) -> None:
        """Read the map motors' modes now if the record is stale (at the joint loop's start)."""
        if self._modes_stale and self._joint_map is not None:
            self._read_motor_modes()

    def _current_capped_joints(self) -> set:
        """Joints whose motor holds, as read back from the bus, a current-capped position mode
        (the client's ``current_capped_modes``) with a goal current at most ``_CAP_FRACTION`` of
        the motor's own current limit (at power-up the goal current equals that limit, which
        caps nothing): the only ones the joint loop may send past their travel. While the record
        is stale none is, and it is read again in the background (never on the loop's cycle)."""
        if self._modes_stale:
            self._read_modes_in_background()
            return set()
        capped = getattr(self._motor_client, "current_capped_modes", frozenset())
        # A goal current above what stalls a finger caps nothing that matters (the client's
        # capped_goal_current_max_ma; none: its own limit alone decides).
        stall_cap = getattr(self._motor_client, "capped_goal_current_max_ma", None) or math.inf
        out = set()
        for m in self._map_motor_ids():
            goal, limit = self._goal_currents.get(m), self._current_limits.get(m)
            if (self._motor_modes.get(m) in capped and goal is not None and limit is not None
                    and goal <= min(self._CAP_FRACTION * limit, stall_cap)):
                out.add(self.config.motor_to_joint_dict[m])
        return out

    def _read_modes_in_background(self) -> None:
        reader = self._modes_reader
        if self._joint_map is None or not self.is_connected() or (reader is not None and reader.is_alive()):
            return
        if time.monotonic() - self._modes_read_at < self._MODES_MIN_INTERVAL_S:
            return
        self._modes_reader = threading.Thread(target=self._read_motor_modes, name="ReadMotorModes",
                                              daemon=True)
        self._modes_reader.start()

    def _uncapped_reason(self, joints) -> str:
        """Why ``joints`` are not current-capped, in a sentence for the log."""
        if self._mode_read_problem:
            return self._mode_read_problem
        bound = getattr(self._motor_client, "capped_goal_current_max_ma", None)
        return ("their motors do not hold a current-capped position mode with a goal current "
                f"at most {self._CAP_FRACTION:.0%} of their own limit"
                + (f" and at most {bound:.0f} mA (finger stall)" if bound else "")
                + f" (modes {self._motor_modes}, goal currents {self._goal_currents}, "
                f"limits {self._current_limits})")

    def _warn_single_turn_wrist(self, mode: str) -> None:
        """Warn once that the wrist stays in ``mode`` for lack of multi-turn."""
        if self._single_turn_wrist_warned:
            return
        self._single_turn_wrist_warned = True
        rom = self.config.joint_roms_dict.get(WRIST)
        span = f"{rom[0]}..{rom[1]} deg" if rom else "its configured ROM"
        logger.warning(
            "%s motors have no multi-turn mode: the wrist stays in %r. Its ROM "
            "(%s) is only reachable within one turn of the motor's zero.",
            self.config.motor_type, mode, span,
        )

    def get_motor_pos(self, as_dict: bool = False) -> Union[np.ndarray, dict]:
        """Read raw motor positions from the bus.

        Args:
            as_dict: When ``True`` returns a ``dict`` keyed by motor ID.
                Defaults to ``False`` (returns an array ordered by
                :attr:`motor_ids`).

        Returns:
            Motor positions in radians as an array or dict.

        Note:
            One bus round trip per motor; :meth:`get_motor_state` returns
            velocity or current too for the same single transaction.
        """
        with self._motor_lock:
            motor_pos = self._motor_client.read_position_velocity_current().position
            return self._per_motor(motor_pos, as_dict)

    def get_motor_current(self, as_dict: bool = False) -> Union[np.ndarray, dict]:
        """Read the present current drawn by each motor.

        Args:
            as_dict: When ``True`` returns a ``dict`` keyed by motor ID.

        Returns:
            Motor currents (mA) as an array, or dict.

        Note:
            One bus round trip per motor; :meth:`get_motor_state` returns
            position or velocity too for the same single transaction.
        """
        with self._motor_lock:
            motor_current = self._motor_client.read_position_velocity_current().current
            return self._per_motor(motor_current, as_dict)

    def get_motor_state(self) -> MotorRead:
        """Read position, velocity, and current in a single bus transaction.

        The per-quantity accessors each cost a full round trip to every motor,
        so wanting two of them should be one snapshot rather than two calls.

        Returns:
            A :class:`~orca_core.hardware.motor_client.MotorRead`: positions
            (radians), velocities, and currents (mA), each an array ordered by
            :attr:`~orca_core.OrcaHandConfig.motor_ids`.
        """
        with self._motor_lock:
            return self._motor_client.read_position_velocity_current()

    def wait_for_motion(self, timeout: float = 5.0) -> None:
        """Block until every motor has settled at its commanded position.

        Settled means both that the servo has dropped its moving flag and
        that it is within tolerance of the goal, because neither alone is
        enough: the flag clears below a threshold that is still a real speed,
        and position alone cannot tell arrival from passing through.

        Whole-chain, so a motor that arrives first waits for the rest. A
        recorded motion is implicitly synchronous.

        Args:
            timeout: Max seconds to wait.

        Raises:
            MotionTimeoutError: If motors fail to settle within ``timeout``.
        """
        if not self._motor_client.waits_for_motion:
            return
        # Deliberately unlocked: the client serializes its own bus access per
        # poll, so holding the motor lock for the whole wait would only stall
        # the joint loop for up to ``timeout``.
        self._motor_client.wait_for_motion_complete(timeout=timeout)

    def _settle_neutral_move(self) -> None:
        """Let a slow motor family arrive at neutral before the caller moves on.

        A motor blocked short of its goal never reports settled, so a timeout
        is logged rather than raised: the hand is still usable where it is.
        """
        try:
            self.wait_for_motion()
        except MotionTimeoutError as exc:
            logger.warning("%s; continuing with motors still short of neutral.", exc)

    def poll_faults(self, config=None) -> list:
        """Act on whatever the motors are reporting, once.

        Opt-in and caller-driven on purpose. Core decides what a fault means
        and performs the recovery, but a background thread reaching for the
        bus would contend with whatever a caller is already doing and could
        reboot a motor in the middle of a calibration - where a reboot resets
        RAM and invalidates the routine's assumptions. So the caller chooses
        the moment; a console calls this from the loop it already runs.

        Returns the actions taken, so a front-end can report them to an
        operator without having to work out what happened.
        """
        client = self._motor_client
        if client is None:
            return []

        if self._fault_policy is None:
            self._fault_policy = MotorFaultPolicy(client, config)
            # EEPROM, so read once: a motor's stop mask and shutdown
            # temperature do not change under us.
            self._stop_masks = client.read_stop_mask()
            self._temperature_limits = client.read_temperature_limits()
        elif config is not None:
            # Thresholds are an operator setting, so a later call may change
            # them. The per-motor counts deliberately survive the change: a
            # motor that has already been rebooted five times has, whatever
            # the budget is now set to.
            self._fault_policy.config = config

        try:
            errors = client.read_hardware_errors(self.config.motor_ids)
        except Exception:
            logger.debug("fault poll: error read failed", exc_info=True)
            return []
        try:
            temps = self.get_motor_temp(as_dict=True)
        except Exception:
            temps = {}

        joint_of = self.config.motor_to_joint_dict
        observations = [
            MotorObservation(
                motor_id=int(motor_id),
                raw_error=errors.get(int(motor_id)),
                stop_mask=self._stop_masks.get(int(motor_id)),
                joint=joint_of.get(int(motor_id)),
                temperature_c=temps.get(int(motor_id)),
                temperature_limit_c=self._temperature_limits.get(int(motor_id)),
                torque_enabled=self._wants_torque(motor_id),
            )
            for motor_id in self.config.motor_ids
        ]

        actions = self._fault_policy.observe(observations)
        self._recovering.on = True                    # its own torque toggles are not a wish
        try:
            self._run_fault_actions(actions, client)
        finally:
            self._recovering.on = False
        return actions

    def _wants_torque(self, motor_id: int) -> bool:
        """Whether ``motor_id``'s torque was last asked on (by anyone but fault recovery)."""
        return self._torque_wanted.get(int(motor_id), False)

    def _enable_if_wanted(self, motor_id: int) -> None:
        """A recovery's enable, only into a motor wanted on. The wish is read and the enable written
        under the wish lock, so an operator's off lands before (no enable) or after it (off again),
        never between the check and the write. The enable itself records no wish (_recovering).
        The motor lock is taken first (re-entrant; disconnect's order: motor lock, then the wish
        lock inside its torque off), so the two never wait on each other."""
        with self._motor_lock, self._torque_wish_lock:
            if self._wants_torque(motor_id):
                self.enable_torque([motor_id])

    def _run_fault_actions(self, actions, client) -> None:
        joint_of = self.config.motor_to_joint_dict
        for action in actions:
            joint = joint_of.get(action.motor_id)
            who = f"motor {action.motor_id}" + (f" ({joint})" if joint else "")
            if action.kind in (LOG, NOTIFY):
                log = logger.warning if action.prominent else logger.info
                log("%s %s", who, action.reason)
                continue
            try:
                if action.kind in (REBOOT, HOLD_OFF, RELEASE):
                    # Each changes what a motor holds (its RAM; its goal current): a read of
                    # the motors' modes in flight would save what it held before.
                    self._abort_mode_reads()
                if action.kind == REBOOT:
                    client.reboot_motor(action.motor_id)
                    self._mode_write_done(stale=False)
                    self._read_motor_modes([action.motor_id])
                elif action.kind == DISABLE_TORQUE:
                    self.disable_torque([action.motor_id])
                elif action.kind == ENABLE_TORQUE:
                    # Only into a motor wanted on: never after the operator turned it (or the
                    # whole hand) off, whatever else was turned on since.
                    self._enable_if_wanted(action.motor_id)
                elif action.kind == HOLD_OFF:
                    # A zero ceiling persists; a torque disable does not on a
                    # family that re-energizes itself, so it is the fallback
                    # for motors with no current register.
                    self._modes_stale = True        # its goal current changes: read again
                    held = client.hold_motor_off(action.motor_id)
                    self._mode_write_done()
                    if held:
                        self._fault_torque_held.discard(action.motor_id)
                    else:
                        self.disable_torque([action.motor_id])
                        self._fault_torque_held.add(action.motor_id)
                elif action.kind == RELEASE:
                    # Undo whichever hold was used. A motor held by the
                    # fallback has no ceiling to restore, so releasing it
                    # means giving its torque back - without this it stays
                    # dead after the hand has recovered.
                    self._modes_stale = True        # its goal current changes: read again
                    client.release_motor(action.motor_id)
                    self._mode_write_done()
                    if action.motor_id in self._fault_torque_held:
                        self._fault_torque_held.discard(action.motor_id)
                        self._enable_if_wanted(action.motor_id)
            except Exception:
                logger.exception("%s: %s failed", who, action.kind)

    def clear_fault_record(self, motor_id: int) -> None:
        """Forget one motor's reboot history, after a manual reboot.

        Without this a motor left latched for exceeding its threshold stays
        abandoned for the rest of the session, however many times someone
        fixes the cause and restarts it.
        """
        policy = self._fault_policy
        if policy is not None:
            policy.forget_motor(motor_id)
        self._fault_torque_held.discard(int(motor_id))

    @property
    def fault_records(self) -> dict:
        """Per-motor fault history, empty until :meth:`poll_faults` has run."""
        policy = self._fault_policy
        return dict(policy.records) if policy is not None else {}

    def get_motor_temp(self, as_dict: bool = False) -> Union[np.ndarray, dict]:
        """Read the present temperature of each motor.

        Args:
            as_dict: When ``True`` returns a ``dict`` keyed by motor ID.

        Returns:
            Motor temperatures in °C as an array or dict.
        """
        with self._motor_lock:
            motor_temp = self._motor_client.read_temperature()
            return self._per_motor(motor_temp, as_dict)

    def _per_motor(self, values, as_dict: bool):
        """``values`` as read, or keyed by motor ID when ``as_dict``."""
        return dict(zip(self.config.motor_ids, values)) if as_dict else values

    def _get_joint_positions(self) -> OrcaJointPositions:
        motor_pos = self.get_motor_pos()
        return OrcaJointPositions.from_dict(self._motor_to_joint_pos(motor_pos))


    def write_motor_pos(self, motor_ids: List[int], positions) -> None:
        """Write motor-position targets for an explicit subset of motors.

        Thin wrapper used by hot-path callers (e.g. the joint-loop thread)
        that already have an aligned ``(motor_ids, positions)`` pair and
        want to bypass the dict/list/array normalisation done by
        :meth:`_set_motor_pos`. Acquires the motor lock.
        """
        with self._motor_lock:
            self._motor_client.write_desired_pos(motor_ids, positions)
            self._note_motor_targets(dict(zip(motor_ids, positions)))

    def _map_unknowable(self) -> set:
        """Map joints whose motor cannot say where it is: not calibrated, or absent from the bus
        (its slot reads the reader's cache, never a reading). Taken at rest wherever needed."""
        jm = self._joint_map
        if jm is None:
            return set()
        absent = set(self.absent_motor_ids)
        out = set()
        for j in jm.joints:
            m = self.config.joint_to_motor_map.get(j)
            if m is None or m in absent or not self.calibration._motor_ready(m):
                out.add(j)
        return out

    _SEED_REFUSE_S = 0.2

    def _seed_commanded_shares(self, commanded=None, retries: int = 1, retry_interval: float = 0.0,
                               throttle: bool = True) -> None:
        """Before a command through the map: take each joint whose motor has not been sent a
        target yet at its share as read now (where the hand sits), not at rest.

        Only from a read the bus answered (``last_read_ok``, retried ``retries`` times; the
        joint loop's start uses the anchor read's budget). Joints whose motor cannot be read
        (:meth:`_map_unknowable`) are not waited for: they are taken at rest. With ``commanded``
        (the map joints about to be commanded) the read is made only when a joint coupled to one
        of them is unknown, and if it still is after the retries this raises rather than solve
        against a guess; for ``_SEED_REFUSE_S`` after a failed read such a command is refused at
        once, without reading again (``throttle``). Commands that need no unknown partner go
        ahead. Nothing to do without a map or once every joint that can be is known."""
        jm = self._joint_map
        if jm is None:
            return
        unknowable = self._map_unknowable()
        missing = [j for j in jm.joints if j not in self._commanded_shares and j not in unknowable]
        if not missing:
            return
        needed = missing
        if commanded is not None:
            commanded = set(commanded)
            needed = sorted(p for p in missing if p not in commanded and any(
                jm.lin[jm.index[j], jm.index[p]] != 0.0 or jm.hinge[jm.index[j], jm.index[p]] != 0.0
                for j in commanded if j in jm.index))
            if not needed:
                return
        problem = "the bus did not answer"
        if commanded is not None and throttle and time.monotonic() < self._seed_refuse_until:
            problem = "the last read failed moments ago; not read again yet"
        else:
            for attempt in range(retries):
                try:
                    with self._motor_lock:
                        read = self.get_motor_pos(as_dict=True)
                        ok = bool(self._motor_client.last_read_ok)
                except Exception as exc:                        # noqa: BLE001 - reported below
                    read, ok, problem = None, False, str(exc)
                if ok:
                    motors = {self.config.joint_to_motor_map[j] for j in missing}
                    self._note_motor_targets({m: read[m] for m in motors if m in read})
                    return
                if attempt + 1 < retries and retry_interval > 0:
                    time.sleep(retry_interval)
            self._seed_refuse_until = time.monotonic() + self._SEED_REFUSE_S
        if commanded is None:
            return
        raise RuntimeError(
            f"motor position read failed ({problem}): the joint map needs where "
            f"{', '.join(needed)} sit to command {', '.join(sorted(commanded))}. Retry; if it "
            "persists, check the motors' power supply and the bus cable, then reconnect.")

    def _note_motor_targets(self, targets: dict) -> None:
        """Record the motor share each written target (motor id -> position) puts its joint at:
        every path that moves a motor goes through here, so a joint the map does not command
        next holds where it was last sent, whoever sent it. Nothing to do without a map."""
        jm = self._joint_map
        if jm is None:
            return
        if self._wrap_offsets_dict is None:
            self._compute_wrap_offsets_dict()      # once, before the first translation; RLock
        noted = {}
        roms = self.effective_joint_roms_dict
        absent = set(self.absent_motor_ids)
        for motor_id, pos in targets.items():
            joint = self.config.motor_to_joint_dict.get(motor_id)
            if joint not in jm.index or pos is None or not math.isfinite(float(pos)) \
                    or motor_id in absent or not self.calibration._motor_ready(motor_id):
                continue
            # As _motor_to_joint_pos reads a motor: degrees along the range, then its share.
            d = (float(pos) - self._wrap_offsets_dict.get(motor_id, 0.0) - self.motor_limits_dict[motor_id][0]) \
                / self.calibration.joint_to_motor_ratios_dict[motor_id]
            lo, hi = roms[joint]
            t = d / (hi - lo)
            noted[joint] = 1.0 - t if self.config.joint_inversion_dict.get(joint, False) else t
        if noted:
            self._commanded_shares = {**self._commanded_shares, **noted}

    def init_joints(self, force_calibrate: bool = False, move_to_neutral: bool = True):
        """Prepare the hand for operation.

        Enables torque, sets the configured control mode and Goal Current,
        runs calibration if needed, computes wrap offsets, and optionally
        moves to the neutral position.

        ``connect()`` leaves actuation untouched, so a hand that is connected
        but never initialized runs at whatever Goal Current its motors powered
        up with.

        Args:
            force_calibrate: Force a fresh calibration even if the hand is
                already calibrated (default ``False``).
            move_to_neutral: Move to the configured neutral pose at the end
                of initialization (default ``True``). Set to ``False`` when
                the caller will immediately command a different pose.
        """
        self.enable_torque()
        self.set_control_mode(self.config.control_mode)
        self.set_max_current(self.config.max_current)

        if not self.calibrated or force_calibrate:
            self.calibrate()
            # Calibration drives in current_based_position and leaves torque
            # off on every motor but the last step's.
            if self.config.control_mode != CURRENT_BASED_POSITION:
                self.set_control_mode(self.config.control_mode)
            self.enable_torque()

        self._compute_wrap_offsets_dict()

        if move_to_neutral:
            self.set_neutral_position()

    def is_calibrated(
        self, verbose: bool = False, use_joint_feedback: bool | None = None
    ) -> bool:
        """Check whether all joints have been fully calibrated.

        Args:
            verbose: When ``True``, prints a warning for each uncalibrated
                motor instead of returning early.
            use_joint_feedback: When ``True``, also require every encoder-backed
                joint to have a :class:`~orca_core.calibration.JointEncoderCal`
                entry. ``None`` defers to ``self.config.joint_feedback_enabled``.
        """
        if use_joint_feedback is None:
            use_joint_feedback = bool(
                getattr(self.config, "joint_feedback_enabled", False)
            )

        overall_calibrated = True
        uncalibrated_messages = []
        motors_with_warnings = set()

        for motor_id in self.motor_limits_dict:
            if not self.calibration._motor_has_limits(motor_id):
                overall_calibrated = False
                if not verbose:
                    return False
                joint_name = self.config.motor_to_joint_dict.get(motor_id, "Unknown")
                uncalibrated_messages.append(
                    f"\033[93mWarning: Motor ID {motor_id} (Joint: {joint_name}) has not been fully calibrated (missing motor limits).\033[0m"
                )
                motors_with_warnings.add(motor_id)

        for motor_id in self.calibration.joint_to_motor_ratios_dict:
            if not self.calibration._motor_has_ratio(motor_id):
                overall_calibrated = False
                if not verbose:
                    return False
                if motor_id not in motors_with_warnings:
                    joint_name = self.config.motor_to_joint_dict.get(
                        motor_id, "Unknown"
                    )
                    uncalibrated_messages.append(
                        f"\033[93mWarning: Motor ID {motor_id} (Joint: {joint_name}) has not been fully calibrated (missing joint-to-motor ratio).\033[0m"
                    )
                    motors_with_warnings.add(motor_id)

        if use_joint_feedback:
            encoder_dict = self.calibration.joint_encoder_calibration_dict
            for joint in self._encoder_backed_joints():
                if joint not in encoder_dict:
                    overall_calibrated = False
                    if not verbose:
                        return False
                    uncalibrated_messages.append(
                        f"\033[93mWarning: Joint {joint} is missing a joint-encoder calibration entry.\033[0m"
                    )

        if verbose:
            for msg in uncalibrated_messages:
                print(msg)

        return overall_calibrated

    @property
    def encoder_backed_joints(self) -> list[str]:
        """Names of the joints whose angle this hand reads from a joint encoder.

        A joint qualifies when it has an encoder slot in the wire protocol, a
        driving motor on this hand, and an entry in
        ``config.joint_encoder_joints`` (the ``["all"]`` sentinel selects
        every slotted, motor-driven joint, wrist included). Empty when the
        config field is unset. Available before ``connect()``.
        """
        return self._encoder_backed_joints()

    def _encoder_backed_joints(self) -> list[str]:
        """Joints with a protocol slot, a driving motor on this hand, and an
        entry in ``config.joint_encoder_joints``. Returns ``[]`` when the
        config field is ``None``. The sentinel ``["all"]`` selects every
        slotted, motor-driven joint, wrist included.
        """
        configured = self.config.joint_encoder_joints
        if configured is None:
            return []

        available = [
            joint
            for joint in JOINT_TO_ENCODER_SLOT
            if joint in self.config.joint_to_motor_map
        ]
        if any(str(j).lower() == ENCODER_JOINTS_ALL for j in configured):
            return available

        configured_set = set(configured)
        return [joint for joint in available if joint in configured_set]

    def _raw_to_joint_angle(self, raw_counts: np.ndarray) -> Dict[str, float]:
        """Convert raw encoder counts ``(AUTO_ENC_NUM_JOINTS,)`` into joint
        angles in degrees, keyed by joint name. Joints without a
        :class:`~orca_core.calibration.JointEncoderCal` entry are omitted.
        Raises ``ValueError`` when this hand's side has no validated encoder
        polarity table, so wrong-signed angles are never returned.
        """
        raw_counts = np.asarray(raw_counts)
        if raw_counts.shape != (AUTO_ENC_NUM_JOINTS,):
            raise ValueError(
                f"raw_counts must have shape ({AUTO_ENC_NUM_JOINTS},), "
                f"got {raw_counts.shape}"
            )

        encoder_dict = self.calibration.joint_encoder_calibration_dict
        if not encoder_dict:
            return {}

        joints = [j for j in encoder_dict if j in JOINT_TO_ENCODER_SLOT]
        if not joints:
            return {}

        polarity_table = joint_encoder_polarity_for_side(self.config.type)
        slots = np.array([JOINT_TO_ENCODER_SLOT[j] for j in joints], dtype=np.int64)
        anchors = np.array([encoder_dict[j].enc_at_anchor_count for j in joints], dtype=np.int64)
        polarities = np.array([polarity_table[j] for j in joints], dtype=np.int64)
        # The anchor is sampled at the flex hardstop; the active ROM frame
        # decides what angle that hardstop is labeled with (config upper in
        # the anchor frame, config upper + half the measured delta when
        # centered), so decode and joint↔motor map agree in either frame.
        effective_roms = self.effective_joint_roms_dict
        anchor_angles = np.array(
            [effective_roms[j][1] for j in joints], dtype=np.float64
        )

        slot_counts = raw_counts[slots]
        angles = encoder_to_joint_angle(slot_counts, anchors, polarities, anchor_angles)
        return {joint: float(angle) for joint, angle in zip(joints, angles)}

    def calibrate(
        self,
        blocking: bool = True,
        force_wrist: bool = False,
        joints: list[str] | None = None,
        joint_encoder_client=None,
        progress_callback=None,
        persist: bool | None = None,
        manual: bool = False,
        prompt_callback=None,
        confirm: bool | None = None,
    ):
        """Run the joint calibration routine.

        Drives each joint to its mechanical limits per ``calibration_sequence``
        and persists motor limits + joint-to-motor ratios to
        ``calibration.yaml`` after every step. A joint whose measured motor
        travel falls short of its ``joint_motor_travel`` baseline is re-driven
        at a higher current before its limits are committed.

        Args:
            blocking: When ``True``, run to completion before returning.
            force_wrist: Recalibrate the wrist even if already calibrated.
            joints: Restrict to calibration steps touching these joint names.
                Joints not visited keep their previously-persisted values.
            joint_encoder_client: With ``self.config.joint_feedback_enabled``
                and an encoder client, the encoder pass also runs and writes a
                ``joint_encoder_calibration:`` block.
            progress_callback: Optional ``callable(dict)`` invoked with
                structured progress events: ``calibration_started``,
                ``step_started``, ``limit_recorded``, ``joint_calibrated``,
                ``encoder_anchor_recorded``, ``encoder_anchor_failed``,
                ``offset_calibration_failed``, ``wrist_skipped``,
                ``travel_checked``, ``travel_baseline_missing``,
                ``travel_excess``, ``travel_retry_started``,
                ``travel_retry_succeeded``, ``travel_retry_exhausted``,
                ``travel_retry_disabled``, ``travel_retry_unavailable``,
                ``step_done``,
                ``calibration_done``, ``calibration_aborted``,
                and ``cleanup_failed``. Called from the calibrating thread;
                must be fast and non-blocking. Exceptions raised by the
                callback are swallowed.
            manual: Capture each hardstop from a pose the operator sets by
                hand rather than driving the motors onto it. Torque stays off
                for the whole run and ``prompt_callback`` is required. Use it
                for a joint whose motor cannot reach its own hardstop.
            prompt_callback: Blocking ``callable(dict) -> str`` used only in
                manual mode; return ``"record"``, ``"skip"`` or ``"abort"``.
            confirm: Count the result only once two attempts agree on every
                motor stop, at most three attempts (``None``: the config's
                ``calibration_confirm``, off unless set). When no two agree,
                the calibration in force before is kept, nothing is written
                and :class:`~orca_core.maintenance.calibration_routine.CalibrationNotConfirmed`
                is raised (from a blocking call; a background one logs it).
                Every driven run opens the fingers before its first thumb step.
            persist: Whether results are written to ``calibration.yaml``
                (in-memory ``self.calibration`` updates either way). ``None``
                (default) defers to the class: real hands persist, ``Mock*``
                hands don't. Pass ``True`` on a mock to deliberately write a
                synthetic calibration file.
        """
        if persist is None:
            persist = self._persist_calibration
        if persist:
            # Before any motor moves: a run whose result cannot be kept is wasted.
            self._calibration_file(create=True)
        self._dispatch_task(
            blocking,
            self._calibrate_and_apply,
            force_wrist=force_wrist,
            joints=joints,
            joint_encoder_client=joint_encoder_client,
            progress_callback=progress_callback,
            persist=persist,
            manual=manual,
            prompt_callback=prompt_callback,
            confirm=confirm,
        )

    def _calibrate_and_apply(self, **kwargs):
        """Run the calibration routine and apply a completed result."""
        result = run_calibration(
            self, should_stop=self._task_stop_event.is_set, **kwargs
        )
        if result is not None:
            self.calibration = result

    def calibrate_joint_encoder_manual(
        self,
        joint: str,
        true_angle_deg: float,
        joint_encoder_client=None,
        persist: bool | None = None,
    ) -> int:
        """Manually re-anchor one joint's encoder calibration at a known pose.

        The joint must currently sit at ``true_angle_deg`` (ground truth
        supplied by the operator, e.g. matched by eye against a rendered
        model). The current encoder count is sampled and a new
        ``enc_at_anchor_count`` is derived such that the encoder decodes this
        pose as ``true_angle_deg``. Only this joint's anchor changes; motor
        limits, ratios, and every other joint are untouched.

        Args:
            joint: An encoder-backed joint name.
            true_angle_deg: The joint's actual angle right now, in degrees,
                within the configured ROM.
            joint_encoder_client: Client to sample from; defaults to the
                hand's own connected encoder client, when it has one.
            persist: Whether the updated anchor is written to
                ``calibration.yaml``. ``None`` defers to the class default
                (real hands persist, ``Mock*`` hands don't).

        Returns:
            The new anchor count.

        Raises:
            ValueError: unknown/non-encoder-backed joint, angle outside the
                ROM, or a hand side without a polarity table.
            RuntimeError: no encoder client available.
            JointEncoderCalibrationError: the encoder stream produced no
                valid samples.
        """
        if persist is None:
            persist = self._persist_calibration
        client = joint_encoder_client or getattr(self, "_encoder_client", None)
        if client is None:
            raise RuntimeError(
                "no joint encoder client available: connect a sensing hand "
                "with feedback, or pass joint_encoder_client explicitly"
            )
        if joint not in self._encoder_backed_joints():
            raise ValueError(
                f"joint {joint!r} is not encoder-backed on this hand "
                f"(encoder-backed: {self._encoder_backed_joints()})"
            )
        polarity = joint_encoder_polarity_for_side(self.config.type)[joint]
        rom_lower, rom_upper = self.config.joint_roms_dict[joint]
        if not (rom_lower <= true_angle_deg <= rom_upper):
            raise ValueError(
                f"true_angle_deg {true_angle_deg:.2f} is outside the "
                f"configured ROM [{rom_lower}, {rom_upper}] of joint {joint!r}"
            )

        count_now = sample_anchor_count_from_client(
            client, slot=JOINT_TO_ENCODER_SLOT[joint]
        )
        # The anchor angle must match what the decode uses — the effective
        # (frame-dependent) ROM upper, not necessarily the config upper.
        anchor = anchor_count_for_joint_angle(
            count_now,
            polarity,
            float(true_angle_deg),
            float(self.effective_joint_roms_dict[joint][1]),
        )

        encoder_cal = dict(self.calibration.joint_encoder_calibration_dict)
        encoder_cal[joint] = JointEncoderCal(enc_at_anchor_count=anchor)
        self.calibration = dataclasses.replace(
            self.calibration, joint_encoder_calibration_dict=encoder_cal
        )
        if persist:
            self._save_calibration(self.calibration, include_encoder=True)
        logger.info(
            "joint %s manually re-anchored: count %d at %.2f deg -> anchor %d",
            joint, count_now, true_angle_deg, anchor,
        )
        return anchor

    def set_neutral_position(self, num_steps: int = NUM_STEPS, step_size: float = STEP_SIZE):
        super().set_neutral_position(num_steps, step_size)
        self._settle_neutral_move()

    def _read_motor_pos_for_offsets(self, retries: int = 5, retry_interval: float = 0.05):
        """Read motor positions for wrap-offset detection, rejecting a read the
        bus never actually answered.

        A dropped status packet leaves ``read_position_velocity_current`` returning its
        zero-initialised cache — every motor reads ``0.0``, below its lower
        limit — and the caller would bake a spurious ``-2π`` wrap offset into
        all 17 motors, corrupting the joint→motor mapping for the whole
        session. Retry while the reader reports the read failed; raise loudly
        rather than proceed on stale cache.
        """
        for _ in range(retries):
            with self._motor_lock:
                motor_pos = self.get_motor_pos()
                read_ok = self._motor_client.last_read_ok
            if read_ok:
                return motor_pos
            time.sleep(retry_interval)
        raise RuntimeError(
            "motor position read failed while computing wrap offsets: the motor "
            "bus returned no status packets. Retry; if it persists, power-cycle "
            "the board."
        )

    def _compute_wrap_offsets_dict(self):
        """Detect per-motor encoder wrap-arounds and store correction offsets.

        Reads current motor positions and checks whether any motor has drifted
        more than 1/4pi beyond its configured limits, which indicates the
        rotary encoder has wrapped around a full revolution. For each such motor
        a ±2pi offset is recorded in `_wrap_offsets_dict` so callers can shift
        the raw reading back into the expected operating range. Motors with no
        configured limits, or whose positions are within tolerance, receive an
        offset of 0.

        Motor families whose position is bounded to a single turn cannot wrap:
        every motor gets a 0 offset there, and an out-of-limits reading is a
        real fault rather than a wrap to correct.
        """
        if self._motor_client.position_range_rad is not None:
            self._wrap_offsets_dict = {
                motor_id: 0.0 for motor_id in self.config.motor_ids
            }
            return

        motor_pos = self._read_motor_pos_for_offsets()

        limits = [
            self.motor_limits_dict[motor_id]
            if self.calibration._motor_has_limits(motor_id) else (None, None)
            for motor_id in self.config.motor_ids
        ]
        lower_limit = np.array([limit[0] for limit in limits])
        higher_limit = np.array([limit[1] for limit in limits])

        offsets = {}
        for idx, motor_id in enumerate(self.config.motor_ids):
            if lower_limit[idx] is None or higher_limit[idx] is None:
                offsets[motor_id] = 0.0
                continue

            # Limits that sit on top of each other are a failed sweep, not a
            # range. Measuring "distance outside the limits" against a single
            # point makes almost any real position look like a wrap, and a
            # spurious 2pi shift corrupts every angle this motor reports. Leave
            # such a motor unshifted; its joint already reads as uncalibrated.
            if abs(higher_limit[idx] - lower_limit[idx]) < MIN_MOTOR_TRAVEL_RAD:
                logger.warning(
                    "motor %d has a degenerate limit pair (%.4f, %.4f); "
                    "skipping wrap detection for it and leaving its position "
                    "unshifted. Re-calibrate this joint.",
                    motor_id, lower_limit[idx], higher_limit[idx],
                )
                offsets[motor_id] = 0.0
                continue

            if motor_pos[idx] < lower_limit[idx] - 0.25 * np.pi:
                print(
                    f"Motor ID {motor_id} is out of bounds: {lower_limit[idx]} < {motor_pos[idx]} < {higher_limit[idx]}"
                )
                offsets[motor_id] = -2 * np.pi
            elif motor_pos[idx] > higher_limit[idx] + 0.25 * np.pi:
                print(
                    f"Motor ID {motor_id} is out of bounds: {lower_limit[idx]} < {motor_pos[idx]} < {higher_limit[idx]}"
                )
                offsets[motor_id] = +2 * np.pi
            else:
                offsets[motor_id] = 0.0

        print(f"Offsets: {offsets}")
        self._wrap_offsets_dict = offsets

    def _clear_wrap_offset(self, motor_id: int) -> None:
        """Zero one motor's wrap offset so its raw position is read unshifted."""
        self._wrap_offsets_dict[motor_id] = 0.0

    def _set_motor_pos(
        self, desired_pos: Union[dict, np.ndarray, list], rel_to_current: bool = False
    ):
        with self._motor_lock:
            if (
                rel_to_current
            ):  # TODO(fracapuano): split in two methods for delta-set or absolute-set
                current_positions = self.get_motor_pos()
                # A stale cache read here would command a violent jump toward
                # its (possibly zero) values; refuse a relative move on it.
                if not self._motor_client.last_read_ok:
                    print(
                        "\033[93mWarning: motor position read failed; skipping "
                        "relative position command (stale base).\033[0m"
                    )
                    return

            if isinstance(desired_pos, dict):
                for motor_id in self._unknown_motor_ids(desired_pos):
                    print(
                        f"Warning: Motor ID {motor_id} in desired_pos dict is not in self.config.motor_ids. Skipping."
                    )
                targets = {
                    motor_id: pos_val
                    for motor_id, pos_val in desired_pos.items()
                    if motor_id in self.config.motor_ids
                }
            elif isinstance(desired_pos, (np.ndarray, list)):
                if len(desired_pos) != len(self.config.motor_ids):
                    raise ValueError(
                        f"Length of desired_pos (list/ndarray) ({len(desired_pos)}) must match the number of configured motor_ids ({len(self.config.motor_ids)})."
                    )
                targets = dict(zip(self.config.motor_ids, desired_pos))
            else:
                raise ValueError("desired_pos must be a dict, np.ndarray, or list.")

            to_write = {
                motor_id: float(pos_val)
                for motor_id, pos_val in targets.items()
                if pos_val is not None and not math.isnan(pos_val)
            }
            if rel_to_current:
                to_write = {
                    motor_id: pos
                    + current_positions[self.config.motor_id_to_idx_dict[motor_id]]
                    for motor_id, pos in to_write.items()
                }

            if not to_write:
                if not isinstance(desired_pos, dict):
                    print(
                        "\033[93mWarning: All positions in desired_pos (list/array) were None. No motor commands sent.\033[0m"
                    )
                return

            self._motor_client.write_desired_pos(
                list(to_write), np.array(list(to_write.values()), dtype=float)
            )
            self._note_motor_targets(to_write)

    def _refuse_routine_while_loop_runs(self, routine: str) -> None:
        """Maintenance routines check this first; only hands with a joint loop refuse."""

    def _refuse_while_busy(self, change: str) -> None:
        """A running task or joint loop keeps the map and calibration it started
        with, so changing them under it is refused."""
        if self.task_running:
            raise RuntimeError(f"{change}() while a task is running is not supported; "
                               "stop the task first")
        self._refuse_routine_while_loop_runs(change)

    def _warn_uncalibrated(self, motor_id: int, joint_name: str, missing: str) -> None:
        """Warn once per motor about missing calibration data (reads can run at loop rate)."""
        if motor_id in self._uncalibrated_warned:
            return
        self._uncalibrated_warned.add(motor_id)
        logger.warning(
            "Motor ID %s (Joint: %s) has not been fully calibrated (missing %s).",
            motor_id, joint_name, missing,
        )

    def _motor_to_joint_pos(self, motor_pos: np.ndarray) -> dict:
        if self._wrap_offsets_dict is None:
            self._compute_wrap_offsets_dict()

        joint_roms = self.effective_joint_roms_dict
        jm = self._joint_map
        shares = {}
        joint_pos = {}
        # An absent motor's slot holds the reader's cache, not a reading: through the map it is
        # taken at rest, so it moves no other joint's angle.
        absent = set(self.absent_motor_ids) if jm is not None else set()
        for idx, pos in enumerate(motor_pos):
            motor_id = self.config.motor_ids[idx]
            joint_name = self.config.motor_to_joint_dict.get(motor_id)
            if not self.calibration._motor_has_limits(motor_id):
                joint_pos[joint_name] = None
                self._warn_uncalibrated(motor_id, joint_name, "motor limits")
            elif not self.calibration._motor_has_ratio(motor_id):
                joint_pos[joint_name] = None
                self._warn_uncalibrated(motor_id, joint_name, "joint-to-motor ratio")
            else:
                wrapped_pos = pos - self._wrap_offsets_dict.get(motor_id, 0.0)
                d = (
                    wrapped_pos - self.motor_limits_dict[motor_id][0]
                ) / self.calibration.joint_to_motor_ratios_dict[motor_id]
                lo, hi = joint_roms[joint_name]
                inverted = self.config.joint_inversion_dict.get(joint_name, False)
                joint_pos[joint_name] = hi - d if inverted else lo + d
                if jm is not None and motor_id in absent:
                    # Its slot is the reader's cache, not a reading: no angle (as for a motor
                    # without calibration), and through the map it is taken at rest.
                    joint_pos[joint_name] = None
                if jm is not None and motor_id not in absent:
                    # The motor's share of its calibrated travel, oriented like the joint.
                    shares[joint_name] = (hi - lo - d if inverted else d) / (hi - lo)
        if jm is not None:
            joint_pos.update(jm.angles_of(shares))
        return joint_pos

    def _joint_to_motor_pos(self, joint_pos: dict) -> np.ndarray:
        """Motor targets for ``joint_pos`` (joint -> degrees; None or absent: not commanded).
        A pure translation: nothing about the hand changes (set_joint_positions records what
        it commands). Through the joint map, joints not named hold the share last sent to their
        motors (set_joint_positions reads it from the motors before the first command)."""
        return self._joint_to_motor_and_shares(joint_pos)[0]

    def _set_joint_positions(self, joint_pos: OrcaJointPositions) -> bool:
        jm = self._joint_map
        if jm is not None:
            commanded = {j for j, v in joint_pos.as_dict().items()
                         if j in jm.index and v is not None and math.isfinite(float(v))}
            self._seed_commanded_shares(commanded)
        motor_pos, _ = self._joint_to_motor_and_shares(joint_pos.as_dict())
        self._set_motor_pos(motor_pos)          # records the shares it sends (_note_motor_targets)
        return True

    def _joint_to_motor_and_shares(self, joint_pos: dict) -> tuple:
        if self._wrap_offsets_dict is None:
            self._compute_wrap_offsets_dict()

        joint_roms = self.effective_joint_roms_dict
        motor_pos = [None] * len(self.config.motor_ids)
        jm = self._joint_map
        absent_ids = set(self.absent_motor_ids) if jm is not None else set()
        mapped = {}
        if jm is not None:
            # A joint whose motor is absent cannot move: it is held at rest in the solve (as
            # when it is not named), not solved free at the angle asked of it.
            absent = set(self.absent_motor_ids)
            targets = {j: float(p) for j, p in joint_pos.items()
                       if p is not None and j in jm.index and math.isfinite(float(p))
                       and self.config.joint_to_motor_map.get(j) not in absent
                       and self.calibration._motor_ready(self.config.joint_to_motor_map.get(j))}
            if targets:
                # Every commanded motor stays within its calibrated travel (shares 0..1): a
                # target the map cannot reach with the other joints where they are is met as
                # nearly as the travel allows. This bounds the wrist too, whose motor runs
                # without a current cap; the clip below says so again.
                mapped = jm.motor_shares(targets, self._commanded_shares)
                mapped = {j: min(1.0, max(0.0, s)) for j, s in mapped.items()}

        for joint_name, pos in joint_pos.items():
            motor_id = self.config.joint_to_motor_map.get(joint_name)
            if motor_id is None:
                continue

            if pos is None:
                motor_pos[self.config.motor_id_to_idx_dict[motor_id]] = None
                continue

            idx = self.config.motor_id_to_idx_dict[motor_id]
            if jm is not None and joint_name in jm.index and motor_id in absent_ids:
                # Absent: the map holds it at rest; nothing is sent to a motor that is not there.
                motor_pos[idx] = None
                continue
            if not self.calibration._motor_ready(motor_id):
                motor_pos[idx] = None
                self._warn_uncalibrated(motor_id, joint_name, "joint-to-motor ratio")
                continue

            lo, hi = joint_roms[joint_name]
            inverted = self.config.joint_inversion_dict.get(joint_name, False)
            if joint_name in mapped:
                # The map's share, as the degrees along the range the ratio scales.
                share = mapped[joint_name]
                d = ((1.0 - share) if inverted else share) * (hi - lo)
            else:
                d = (hi - pos) if inverted else (pos - lo)
            d *= self.calibration.joint_to_motor_ratios_dict[motor_id]
            motor_pos[idx] = (
                self.motor_limits_dict[motor_id][0]
                + d
                + self._wrap_offsets_dict.get(motor_id, 0.0)
            )

        return motor_pos, mapped

    def _sanity_check(self):
        """Demote the calibrated flag when any motor limit is missing.

        The on-disk flag is corrected only on classes that persist
        calibration, and only when ``calibration.yaml`` is one this orca_core
        uses and still claims ``calibrated: true``; constructing a hand never
        creates or rewrites the file otherwise, and mock hands never write at
        all. The correction is best-effort: a file that cannot be written is
        left as it is, since the flag in force is already demoted.
        """
        if all(self.calibration._motor_has_limits(m) for m in self.motor_limits_dict):
            return
        self._calibration = dataclasses.replace(self.calibration, calibrated=False)
        stored = self._stored_calibration
        if all(stored._motor_has_limits(m) for m in stored.motor_limits_dict):
            # Only dropped for this config (a changed mapping): the file is right.
            return
        self._stored_calibration = dataclasses.replace(stored, calibrated=False)
        if not self._persist_calibration or self._motor_board_doc is not None:
            return                      # the board's in force: no file here to correct
        calibration_path = self._calibration_file()
        if not calibration_path or not calibration_store.read_document(
                calibration_path).get(CALIBRATED):
            return
        try:
            self._update_calibration_file({CALIBRATED: False})
        except (OSError, calibration_store.NewerCalibrationError) as exc:
            logger.warning("could not mark %s as not calibrated (%s); it reads as "
                           "uncalibrated here all the same", calibration_path, exc)

    def tension(
        self,
        move_motors: bool = True,
        blocking: bool = True,
        progress_callback=None,
        offset_deg: float = TENSION_OFFSET_DEG,
        pull_more=None,
        extra_deg: float = TENSION_EXTRA_DEG,
    ):
        """Hold motors under current to allow manual tendon tensioning.

        Optionally pre-conditions the tendons with a short back-and-forth
        motion before entering the hold phase. Torque is disabled automatically
        on exit.

        Args:
            move_motors: When ``True``, execute a short flexion/extension cycle
                before holding (default ``True``).
            blocking: When ``True`` (default) blocks until the user interrupts
                with Ctrl-C. When ``False`` runs in a background thread.
            progress_callback: Optional ``callable(dict)`` invoked with
                structured progress events: ``phase`` (with ``phase`` one of
                winding/ramp/holding/released), ``winding_progress``, and
                ``cleanup_failed``. Called from the tensioning thread; must
                be fast and non-blocking. Exceptions raised by the callback
                are swallowed.
            offset_deg: How far the finger motors slowly turn counterclockwise while
                holding, loading the bottom spools; 0 holds them still.
            pull_more: Optional ``callable() -> bool`` polled while holding;
                each True pulls ``extra_deg`` further.
        """
        self._dispatch_task(
            blocking, self._tension, move_motors, progress_callback=progress_callback,
            offset_deg=offset_deg, pull_more=pull_more, extra_deg=extra_deg,
        )

    def jitter(
        self,
        motor_ids: List[int] = None,
        amplitude: float = 5.0,
        frequency: float = 10.0,
        duration: float = 3.0,
        include_wrist: bool = False,
        blocking: bool = True,
    ):
        """Apply a sinusoidal jitter to the motors for tendon seating.

        All motors oscillate around their current position with a sine wave.
        Amplitude is capped at 10° for safety.

        Args:
            motor_ids: Motors to jitter. Defaults to all non-wrist motors (or
                all motors when *include_wrist* is ``True``).
            amplitude: Peak amplitude in degrees; motors swing ±amplitude
                around their start position (default ``5.0``, max ``10.0``).
            frequency: Oscillation frequency in Hz (default ``10.0``).
            duration: Total jitter duration in seconds (default ``3.0``).
            include_wrist: Include the wrist motor when *motor_ids* is
                ``None`` (default ``False``).
            blocking: When ``True`` (default) blocks until jitter completes.
                When ``False`` runs in a background thread.

        Raises:
            ValueError: If *amplitude* exceeds 10°.
        """
        self._dispatch_task(
            blocking, self._jitter, motor_ids, amplitude, frequency, duration, include_wrist
        )

    def _jitter(
        self,
        motor_ids: List[int] = None,
        amplitude: float = 5.0,
        frequency: float = 10.0,
        duration: float = 3.0,
        include_wrist: bool = False,
    ):
        run_jitter(
            self,
            motor_ids=motor_ids,
            amplitude=amplitude,
            frequency=frequency,
            duration=duration,
            include_wrist=include_wrist,
            should_stop=self._task_stop_event.is_set,
        )

    def _tension(self, move_motors: bool = True, progress_callback=None,
                 offset_deg: float = TENSION_OFFSET_DEG, pull_more=None,
                 extra_deg: float = TENSION_EXTRA_DEG):
        run_tension(
            self,
            move_motors=move_motors,
            progress_callback=progress_callback,
            should_stop=self._task_stop_event.is_set,
            offset_deg=offset_deg,
            pull_more=pull_more,
            extra_deg=extra_deg,
        )

    def _dispatch_task(self, blocking, task_fn, *args, **kwargs):
        """Run ``task_fn`` to completion here, or in the background thread."""
        if blocking:
            self._task_stop_event.clear()
            task_fn(*args, **kwargs)
        else:
            self._start_task(task_fn, *args, **kwargs)

    def _run_task(self, task_fn, *args, **kwargs):
        with self._lock:
            self._task_stop_event.clear()
            self._current_task = task_fn.__name__
            try:
                task_fn(*args, **kwargs)
            finally:
                self._current_task = None

    def _start_task(self, task_fn, *args, **kwargs):
        if self._task_thread and self._task_thread.is_alive():
            print(f"Task '{self._current_task}' is already running.")
            return

        self._task_thread = threading.Thread(
            target=self._run_task, args=(task_fn,) + args, kwargs=kwargs
        )
        self._task_thread.start()

    @property
    def task_running(self) -> bool:
        """Whether a background task (calibration, tensioning, jitter) is running."""
        return self._task_thread is not None and self._task_thread.is_alive()

    def stop_task(self, timeout: float | None = None) -> bool:
        """Ask a running background task to stop and wait for it to wind down.

        Args:
            timeout: Seconds to wait for the task to finish. ``None`` waits
                indefinitely; pass a bound when the caller must stay
                responsive (e.g. serving a request).

        Returns:
            ``True`` once no task is running, ``False`` if one is still
            running when *timeout* elapsed.
        """
        if not self.task_running:
            return True
        self._task_stop_event.set()
        self._task_thread.join(timeout)
        stopped = not self._task_thread.is_alive()
        if stopped:
            logger.info("task stopped")
        else:
            logger.warning("task did not stop within %ss", timeout)
        return stopped


class MockMotorResolutionMixin:
    """Swaps the motor bus for an in-memory mock on ``Mock*`` hand classes.

    Supplies the mock motor client and skips connect-time port/driver
    resolution: mock motors don't sit on a real bus, so there is nothing to
    detect or probe (``port: auto`` must not handshake real USB devices).

    It also synthesises the motor calibration a mock can't measure, so the
    bundled models are usable out of the box (see
    :meth:`_install_mock_calibration`). Mock-derived calibration never
    reaches disk: ``_persist_calibration`` defaults ``calibrate()`` to
    in-memory-only so synthesized values can't overwrite a real hand's
    ``calibration.yaml`` (pass ``persist=True`` to opt in deliberately).
    """

    _persist_calibration = False
    _torque_disable_settle_s = 0.0
    _port_close_settle_s = 0.0

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._install_mock_calibration()

    def _settle_identity_at_construction(self) -> None:
        self._settle_identity(board_sync.NO_BOARD)

    def _contact_board(self, port: str) -> "board_sync.BoardContact":
        return board_sync.NO_BOARD

    def _settle_identity(self, contact: "board_sync.BoardContact") -> None:
        """A mock is filed in a temporary folder, never under ``ORCA_HOME``."""
        hand_id = hand_store._mock_hand_id(self._model_name())
        folder = hand_store._mock_hand_dir(hand_id)
        folder.mkdir(parents=True, exist_ok=True)
        if not (folder / hand_store.HAND_FILE).exists():
            hand_store.record_contact(folder, hand_id, model=self._model_name())
        self._hand_id, self._board_hand_id = hand_id, None
        self._board_id = self._board_firmware_version = None
        self._board_store = self._board_asked_for = None
        self._board_store_source = None
        self._use_folder(str(folder))

    def _install_mock_calibration(self) -> None:
        """Fill in motor calibration that a mock has no way to measure.

        ``calibration.yaml`` is a per-hand artifact that a fresh checkout or a
        wheel install doesn't carry, and mock motors have no hardstops to
        sweep. Limits and ratios are derived from the config ROMs so
        joint-motor conversion round-trips exactly. Entries that are already
        calibrated are left untouched. When every motor ends up with limits
        and a ratio, the in-memory ``calibrated`` flag is set so
        ``init_joints()`` doesn't launch a calibration run against simulated
        hardstops; the on-disk file is never modified.
        """
        motor_limits = dict(self.calibration.motor_limits_dict)
        ratios = dict(self.calibration.joint_to_motor_ratios_dict)
        roms = self.config.joint_roms_dict
        changed = False

        for joint, motor_id in self.config.joint_to_motor_map.items():
            rom = roms.get(joint)
            if rom is None:
                continue
            if not self.calibration._motor_has_limits(motor_id):
                # Lower limit of 0 matches the mock motors' rest position, so
                # wrap-offset detection doesn't read them as below-limit.
                span = abs(float(rom[1]) - float(rom[0])) * MOCK_JOINT_TO_MOTOR_RATIO
                motor_limits[motor_id] = [0.0, span]
                changed = True
            if not self.calibration._motor_has_ratio(motor_id):
                ratios[motor_id] = MOCK_JOINT_TO_MOTOR_RATIO
                changed = True

        filled = dataclasses.replace(
            self.calibration,
            motor_limits_dict=motor_limits,
            joint_to_motor_ratios_dict=ratios,
        )
        calibrated = filled._all_motors_ready()

        if changed or calibrated != self.calibration.calibrated:
            self.calibration = dataclasses.replace(filled, calibrated=calibrated)

    def connect(self, interactive: bool = True, **kwargs) -> tuple[bool, str]:
        if self.config.port == "auto":
            self.config = dataclasses.replace(self.config, port="mock")
        return super().connect(interactive, **kwargs)

    def _create_motor_client(self) -> MotorClient:
        return create_mock_motor_client(
            self.config.motor_type or DYNAMIXEL,
            self.config.motor_ids,
            self.config.port,
            self.config.baudrate,
        )

    def _resolve_motor_driver(self, port: str) -> bool:
        # A config naming its family is authoritative; only an unpinned one
        # falls back, so a Feetech mock keeps Feetech semantics.
        if self.config.motor_type is None or self.config.baudrate is None:
            self.config = dataclasses.replace(
                self.config,
                motor_type=self.config.motor_type or DYNAMIXEL,
                baudrate=self.config.baudrate
                or MOTOR_BAUD_RATES[self.config.motor_type or DYNAMIXEL][0],
            )
        return True


class MockOrcaHand(MockMotorResolutionMixin, OrcaHand):
    """Drop-in :class:`OrcaHand` backed by an in-memory mock motor client,
    for testing and prototyping.

    All methods behave identically to :class:`OrcaHand` but no serial
    port is opened and motor state is simulated in memory.
    """
