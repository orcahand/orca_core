"""Motor access through DSS after verifying the target program."""

import logging
import math
from contextlib import contextmanager
from pathlib import Path
import struct
import time

from ._dss import DSSClient

LOGGER = logging.getLogger(__name__)
RUN_REQUEST = "flagEnableRunAndIdentify"
MOTOR_FIELDS_INFO = {
    "flagEnableRunAndIdentify": ("Uint16",  "WRITE 1 to run motor / 0 to stop"),
    "flagRunIdentAndOnLine":    ("Uint16",  "READ status: 1 = motor control active"),
    "flagEnableRestart":        ("Uint16",  "WRITE 1 to allow auto-restart after fault"),
    "flagEnableAlignment":      ("Uint16",  "WRITE 1 to run rotor alignment"),
    "flagEnableOffsetCalc":     ("Uint16",  "WRITE 1 to recalibrate current offsets"),
    "flagClearFaults":          ("Uint16",  "WRITE 1 to clear latched faults"),
    "enableSpeedCtrl":          ("Uint16",  "1 = speed loop enabled"),
    "enableCurrentCtrl":        ("Uint16",  "1 = current loop enabled"),
    "flagInitializeDone":       ("Uint16",  "READ status: 1 = controller initialized"),
    "faultMtrNow":              ("Uint16",  "READ fault bits right now (0 = no fault)"),
    "faultMtrUse":              ("Uint16",  "READ latched fault bits that stopped motor"),
    "motorState":               ("Int16",   "READ state machine enum"),
    "operateMode":              ("Int16",   "READ control mode enum"),
    "ISRCount":                 ("Uint32",  "READ control interrupt counter"),
    "VdcBus_V":                 ("float32", "READ DC bus voltage in volts"),
    "I_A_phaseA":               ("float32", "READ phase A current in amps"),
    "I_A_phaseB":               ("float32", "READ phase B current in amps"),
    "I_A_phaseC":               ("float32", "READ phase C current in amps"),
    "Vabc_pu_phaseA":           ("float32", "READ phase A voltage command (pu)"),
    "Vabc_pu_phaseB":           ("float32", "READ phase B voltage command (pu)"),
    "Vabc_pu_phaseC":           ("float32", "READ phase C voltage command (pu)"),
    "cmpValue_phaseA":          ("Uint16",  "READ phase A PWM compare value"),
    "cmpValue_phaseB":          ("Uint16",  "READ phase B PWM compare value"),
    "cmpValue_phaseC":          ("Uint16",  "READ phase C PWM compare value"),
    "flagEnablePwm":            ("Uint16",  "READ PWM enable flag (do not force)"),
    "direction":                ("float32", "WRITE rotation direction (1.0 forward / -1.0 reverse)"),
    "speedRef_Hz":              ("float32", "WRITE target speed in Hz"),
    "speed_int_Hz":             ("float32", "READ ramped speed reference in Hz"),
    "speed_Hz":                 ("float32", "READ measured speed in Hz"),
    "speedStart_Hz":            ("float32", "WRITE speed threshold for startup"),
    "speedFilter_Hz":           ("float32", "READ filtered measured speed in Hz"),
    "encNow":                   ("Int32",   "READ current encoder count"),
    "angle_pu":                 ("float32", "READ rotor angle (per-unit)"),
    "accelerationMax_Hzps":     ("float32", "WRITE max acceleration in Hz/s"),
    "Is_A":                     ("float32", "READ total stator current magnitude (A)"),
    "Vs_V":                     ("float32", "READ applied stator voltage magnitude (V)"),
    "Id_set_A":                 ("float32", "WRITE d-axis current setpoint in amps"),
    "Iq_set_A":                 ("float32", "WRITE q-axis (torque) current setpoint in amps"),
    "IsRef_A":                  ("float32", "READ current reference from speed loop (A)"),
    "alignCurrent_A":           ("float32", "WRITE current used during alignment (A)"),
    "startCurrent_A":           ("float32", "WRITE current used during startup (A)"),
    "maxCurrent_A":             ("float32", "WRITE current limit in amps"),
    "torque_Nm":                ("float32", "READ estimated torque in Nm"),
}

MOTOR_FIELDS = {key: key for key in MOTOR_FIELDS_INFO}
MOTOR_FIELDS.update({
    "faultMtrNow": "faultMtrNow.all",
    "faultMtrUse": "faultMtrUse.all",
    "VdcBus_V": "senseData.VdcBus_V",
    "flagEnablePwm": "pwmData.flagEnablePwm",
    "Id_set_A": "Idq_set_A.value[0]",
    "Iq_set_A": "Idq_set_A.value[1]",
})
for index, phase in enumerate(("A", "B", "C")):
    MOTOR_FIELDS[f"I_A_phase{phase}"] = f"senseData.I_A.value[{index}]"
    MOTOR_FIELDS[f"Vabc_pu_phase{phase}"] = f"pwmData.Vabc_pu.value[{index}]"
    MOTOR_FIELDS[f"cmpValue_phase{phase}"] = f"pwmData.cmpValue[{index}]"

WRITABLE_KEYS = {
    key for key, (_, description) in MOTOR_FIELDS_INFO.items()
    if description.startswith("WRITE")
} | {"enableSpeedCtrl", "enableCurrentCtrl"}

FIELD_FORMATS = {"Uint16": "H", "Int16": "h", "Uint32": "I", "Int32": "i", "float32": "f"}
BOOLEAN_SETTINGS = {key for key in WRITABLE_KEYS if key.startswith(("flag", "enable"))}


def _command(client, name, **fields):
    response = client.execute(dict(name=name, **fields))
    if response.get("status") != "OK":
        raise RuntimeError(f"{name}: {response.get('message', response)}")
    return response


def _connect(client):
    client.open()
    response = client.execute({"name": "connect"})
    if response.get("status") != "OK" and "already connected" not in response.get("message", "").lower():
        raise RuntimeError(f"connect: {response.get('message', response)}")


def _encode(value, dtype):
    try:
        if dtype == "float32":
            value = float(value)
            if not math.isfinite(value):
                raise ValueError("Expected a finite value")
        elif isinstance(value, str):
            value = int(value, 0)
        return struct.pack("<" + FIELD_FORMATS[dtype], value)
    except (OverflowError, TypeError, struct.error) as error:
        raise ValueError(f"Invalid {dtype} value {value!r}") from error


class MotorController:
    """Access M1 on a verified F28P65x DSS session. Use connect() or open_ram_motor()."""

    def __init__(self, client, program):
        self._client = client
        self._run_requested = False
        _command(client, "verifyProgram", program=str(Path(program).resolve()))
        fields = _command(client, "resolveAddresses", fields=MOTOR_FIELDS)["fields"]
        self._fields = {}
        self._startup_settings = {}
        for key, (dtype, description) in MOTOR_FIELDS_INFO.items():
            field = fields[key]
            if field["words"] * 2 != struct.calcsize(FIELD_FORMATS[dtype]):
                raise RuntimeError(f"Firmware type size differs for {key}")
            self._fields[key] = (field["address"], dtype, description)

    @classmethod
    @contextmanager
    def connect(cls, program, *, host="127.0.0.1", port=4444, resume=False, restore_settings=False):
        """Open a control session for an already initialized CPU1 image."""
        client = DSSClient(host, port)
        try:
            _connect(client)
            motor = cls(client, program)
            with motor._session(restore_settings=restore_settings):
                if resume:
                    motor._run_requested = motor.get(RUN_REQUEST) != 0
                    _command(client, "runAsynch")
                yield motor
        finally:
            client.close()

    @contextmanager
    def _session(self, *, restore_settings=False):
        failed = False
        try:
            if self.get("flagInitializeDone") != 1:
                raise RuntimeError("Firmware is not initialized. Complete CPU1/CPU2 startup first.")
            if restore_settings:
                self._startup_settings = {
                    key: self._read_bytes(key) for key in self._fields
                    if key in WRITABLE_KEYS and key != RUN_REQUEST
                }
            yield self
        except BaseException:
            failed = True
            raise
        finally:
            try:
                if restore_settings:
                    self.reset()
                elif self._run_requested:
                    self.stop()
            except (OSError, RuntimeError) as error:
                LOGGER.error("Motor stop or settings restore failed: %s. Switch off motor supply power.", error)
                if not failed:
                    raise

    @property
    def fields(self):
        """Mapping of names to verified word address, type and description."""
        return self._fields.copy()

    def _field(self, name):
        try:
            return self._fields[name]
        except KeyError:
            raise ValueError(f"Unknown motor field {name!r}") from None

    def _read_bytes(self, name):
        address, dtype, _ = self._field(name)
        byte_count = struct.calcsize(FIELD_FORMATS[dtype])
        reply = _command(self._client, "readData", page=0, address=address,
                         numValues=1, typeSize=8 * byte_count)
        return (int(reply["value"]) & ((1 << (8 * byte_count)) - 1)).to_bytes(byte_count, "little")

    def _write_bytes(self, name, value):
        address, _, _ = self._field(name)
        _command(self._client, "writeData", page=0, address=address,
                 value=int.from_bytes(value, "little"), typeSize=8 * len(value))

    def get(self, name):
        """Read a named firmware field in its native units."""
        _, dtype, _ = self._field(name)
        return struct.unpack("<" + FIELD_FORMATS[dtype], self._read_bytes(name))[0]

    def set(self, name, value):
        """Write a supported setting. Status and position fields are read-only."""
        _, dtype, _ = self._field(name)
        if name not in WRITABLE_KEYS:
            raise ValueError(f"{name} is read-only")
        encoded = _encode(value, dtype)
        if name in BOOLEAN_SETTINGS and int.from_bytes(encoded, "little") not in (0, 1):
            raise ValueError(f"{name} accepts 0 or 1")
        if name == "maxCurrent_A" and struct.unpack("<f", encoded)[0] <= 0:
            raise ValueError("Current limit must be positive")
        if name == RUN_REQUEST:
            if encoded == b"\x01\x00":
                self.start()
            else:
                self.stop()
        else:
            self._write_bytes(name, encoded)

    def get_position(self, unit="turns"):
        """Read encoder-relative motor shaft position or raw wrapping encoder counts."""
        if unit == "counts":
            return self.get("encNow")
        scale = {"turns": 1.0, "degrees": 360.0, "radians": math.tau}.get(unit)
        if scale is None:
            raise ValueError("Position unit must be turns, degrees, radians, or counts")
        return self.get("angle_pu") * scale

    def get_velocity(self):
        """Read measured velocity in electrical Hz."""
        return self.get("speed_Hz")

    def get_velocity_target(self):
        """Read the requested velocity in electrical Hz."""
        return self.get("speedRef_Hz")

    def set_velocity(self, hz):
        """Set the signed velocity reference in electrical Hz."""
        self.set("speedRef_Hz", hz)

    def get_current(self):
        """Read total measured stator current in amps."""
        return self.get("Is_A")

    def get_current_limit(self):
        """Read the configured current limit in amps."""
        return self.get("maxCurrent_A")

    def set_current_limit(self, amps):
        """Set the current limit in amps for the connected motor profile."""
        self.set("maxCurrent_A", amps)

    def get_status(self):
        """Read run state, faults, bus voltage, and the interrupt count."""
        keys = ("flagInitializeDone", RUN_REQUEST, "flagRunIdentAndOnLine",
                "faultMtrNow", "faultMtrUse", "VdcBus_V", "ISRCount")
        return {key: self.get(key) for key in keys}

    def start(self):
        """Request motion using the current velocity reference."""
        if self.get("flagInitializeDone") != 1:
            raise RuntimeError("Motor controller is not initialized")
        faults = (self.get("faultMtrNow"), self.get("faultMtrUse"))
        if any(faults):
            raise ValueError(f"Cannot start with current/active faults {faults}")
        self._run_requested = True
        self._write_bytes(RUN_REQUEST, b"\x01\x00")

    def stop(self):
        """Clear the run request and wait briefly for the controller to go inactive."""
        self._write_bytes(RUN_REQUEST, b"\x00\x00")
        deadline = time.monotonic() + 1.0
        while self.get("flagRunIdentAndOnLine"):
            if time.monotonic() >= deadline:
                raise RuntimeError("M1 still reports active after the stop request. Switch off motor supply power.")
            time.sleep(0.02)
        self._run_requested = False

    def reset(self, name=None):
        """Restore settings captured by a session opened with restore_settings=True."""
        if name == RUN_REQUEST:
            self.stop()
        elif name is None:
            self.stop()
            for field, value in self._startup_settings.items():
                self._write_bytes(field, value)
        elif name in self._startup_settings:
            self._write_bytes(name, self._startup_settings[name])
        else:
            raise ValueError(f"No writable startup setting for {name!r}")
