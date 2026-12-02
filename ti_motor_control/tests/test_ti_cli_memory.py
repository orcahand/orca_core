"""Exercise the public motor API and CLI using an in-memory DSS target."""

import contextlib
import io
import json
import math
import socket
import struct
import threading
import unittest
from unittest.mock import Mock, patch

from ti_motor import MotorController
from ti_motor import cli, controller
from ti_motor._dss import DSSClient


class FakeTarget:
    def __init__(self, offset=0x2000):
        self.fields = {
            key: {"address": offset + 4 * index, "words": struct.calcsize(controller.FIELD_FORMATS[dtype]) // 2}
            for index, (key, (dtype, _)) in enumerate(controller.MOTOR_FIELDS_INFO.items())
        }
        self.memory = {}
        self.requests = []
        self.closed = False
        self.rejected_program = False
        self.reply_error = None
        self.seed("flagInitializeDone", 1)

    def seed(self, key, value):
        dtype = controller.MOTOR_FIELDS_INFO[key][0]
        self.memory[self.fields[key]["address"]] = int.from_bytes(
            struct.pack("<" + controller.FIELD_FORMATS[dtype], value), "little"
        )

    def open(self):
        self.closed = False

    def close(self):
        self.closed = True

    def execute(self, command):
        self.requests.append(command)
        name = command["name"]
        if name == "verifyProgram" and self.rejected_program:
            return {"status": "FAIL", "message": "program differs"}
        if name in {"connect", "verifyProgram", "runAsynch"}:
            return {"status": "OK"}
        if name == "resolveAddresses":
            return {"status": "OK", "fields": self.fields}
        if self.reply_error:
            return {"status": "FAIL", "message": self.reply_error}
        if name == "writeData":
            assert "value" in command and "values" not in command
            self.memory[command["address"]] = command["value"]
            return {"status": "OK"}
        if name == "readData":
            value = self.memory.get(command["address"], 0)
            return {"status": "OK", "value": value}
        raise AssertionError(command)

    @property
    def writes(self):
        return [request for request in self.requests if request["name"] == "writeData"]


class TiMotorTests(unittest.TestCase):
    def setUp(self):
        self.target = FakeTarget()
        self.motor = MotorController(self.target, "example.out")

    def test_velocity_current_and_run_round_trip(self):
        self.motor.set_velocity(-15.0)
        self.motor.set_current_limit("0.3")
        self.motor.start()
        self.assertEqual(self.motor.get_velocity_target(), -15.0)
        self.assertAlmostEqual(self.motor.get_current_limit(), 0.3)
        self.assertEqual(self.motor.get("flagEnableRunAndIdentify"), 1)
        self.motor.stop()
        self.assertEqual(self.motor.get("flagEnableRunAndIdentify"), 0)
        self.assertEqual(self.target.writes[0]["typeSize"], 32)
        self.assertEqual(self.target.writes[-1]["typeSize"], 16)

    def test_position_units_and_signed_velocity(self):
        self.target.seed("angle_pu", -1.25)
        self.target.seed("encNow", 2927)
        self.target.seed("speed_Hz", -4.5)
        self.assertEqual(self.motor.get_position(), -1.25)
        self.assertEqual(self.motor.get_position("degrees"), -450.0)
        self.assertAlmostEqual(self.motor.get_position("radians"), -2.5 * math.pi)
        self.assertEqual(self.motor.get_position("counts"), 2927)
        self.assertEqual(self.motor.get_velocity(), -4.5)
        self.assertEqual(self.target.requests[-1]["typeSize"], 32)

    def test_invalid_settings_are_rejected_without_writes(self):
        for args in (("ISRCount", "3"), ("angle_pu", 1), ("speedRef_Hz", "nan"),
                     ("flagEnableRestart", "2"), ("speedRef_Hz", 1e100)):
            with self.subTest(args=args), self.assertRaises(ValueError):
                self.motor.set(*args)
        with self.assertRaisesRegex(ValueError, "Position unit"):
            self.motor.get_position("meters")
        self.assertEqual(self.target.writes, [])

    def test_start_and_legacy_enable_check_faults(self):
        self.target.seed("faultMtrUse", 2)
        for start in (self.motor.start, lambda: self.motor.set("flagEnableRunAndIdentify", "1")):
            with self.assertRaisesRegex(ValueError, "Cannot start"):
                start()
        self.assertEqual(self.target.writes, [])

    def test_motor_instances_keep_independent_symbol_addresses(self):
        other = FakeTarget(offset=0x4000)
        second = MotorController(other, "other.out")
        self.motor.set_velocity(12.0)
        second.set_velocity(44.0)
        self.assertEqual(self.motor.get_velocity_target(), 12.0)
        self.assertEqual(second.get_velocity_target(), 44.0)

    def test_mismatched_firmware_blocks_resume_and_writes(self):
        target = FakeTarget()
        target.rejected_program = True
        with patch.object(controller, "DSSClient", return_value=target):
            with self.assertRaisesRegex(RuntimeError, "program differs"):
                with MotorController.connect("example.out", resume=True):
                    self.fail("Mismatched firmware opened")
        self.assertEqual([request["name"] for request in target.requests], ["connect", "verifyProgram"])
        self.assertTrue(target.closed)

    def test_wrong_symbol_size_rejected(self):
        self.target.fields["speedRef_Hz"]["words"] = 1
        with self.assertRaisesRegex(RuntimeError, "Firmware type size differs for speedRef_Hz"):
            MotorController(self.target, "example.out")

    def test_session_stops_and_restores_without_reenabling(self):
        self.target.seed("flagEnableRunAndIdentify", 1)
        self.target.seed("speedRef_Hz", 5.0)
        with self.motor._session(restore_settings=True):
            self.motor.set_velocity(15.0)
        self.assertEqual(self.motor.get_velocity_target(), 5.0)
        self.assertEqual(self.motor.get("flagEnableRunAndIdentify"), 0)
        run_address = self.target.fields["flagEnableRunAndIdentify"]["address"]
        self.assertEqual([w["value"] for w in self.target.writes if w["address"] == run_address], [0])

    def test_failed_target_write_aborts_and_preserves_original_error(self):
        with patch.object(self.motor, "set_velocity", side_effect=RuntimeError("original write failed")), \
                patch.object(self.motor, "stop", side_effect=RuntimeError("stop failed")) as stop, \
                patch("builtins.input", return_value="set_velocity 15") as user_input, \
                contextlib.redirect_stdout(io.StringIO()), self.assertLogs("ti_motor.controller", level="ERROR") as log:
            with self.assertRaisesRegex(RuntimeError, "original write failed"):
                with self.motor._session(restore_settings=True):
                    cli.run_console(self.motor)
        user_input.assert_called_once()
        stop.assert_called_once()
        self.assertIn("Switch off motor supply power", log.output[0])

    def test_failed_stop_is_reported_when_session_would_succeed(self):
        with patch.object(self.motor, "stop", side_effect=RuntimeError("stop failed")), \
                self.assertLogs("ti_motor.controller", level="ERROR"), self.assertRaisesRegex(RuntimeError, "stop failed"):
            with self.motor._session(restore_settings=True):
                pass

    def test_stop_reports_controller_that_stays_active(self):
        self.target.seed("flagRunIdentAndOnLine", 1)
        with patch.object(controller.time, "monotonic", side_effect=[0, 1.1]):
            with self.assertRaisesRegex(RuntimeError, "still reports active"):
                self.motor.stop()
        self.assertEqual(self.target.writes[-1]["value"], 0)

    def test_cli_dispatches_parameters_and_legacy_commands(self):
        with patch("builtins.input", side_effect=[
            "set_velocity -15.0", "read speedRef_Hz", "get_position degrees",
            "flagEnableRunAndIdentify 1", "stop", "exit"
        ]), contextlib.redirect_stdout(io.StringIO()) as output:
            cli.run_console(self.motor)
        self.assertIn("-15.0", output.getvalue())
        self.assertEqual(self.motor.get("flagEnableRunAndIdentify"), 0)
        address = self.target.fields["flagEnableRunAndIdentify"]["address"]
        self.assertEqual([w["value"] for w in self.target.writes if w["address"] == address], [1, 0])

    def test_one_shot_cli_calls_library_with_parameter(self):
        self.target.seed("angle_pu", -0.5)
        session = Mock(return_value=contextlib.nullcontext(self.motor))
        with patch.object(cli, "open_ram_motor", session), contextlib.redirect_stdout(io.StringIO()) as output:
            cli.main(["--ram-dir", "images", "--port", "6000", "get_position", "degrees"])
        session.assert_called_once_with(directory="images", port=6000, restore_settings=False)
        self.assertEqual(output.getvalue().strip(), "-180.0")

    def test_easy_menu_changes_speed_and_confirms_stop(self):
        self.target.seed("speedRef_Hz", 5.0)
        self.target.seed("speed_int_Hz", 11.0)
        self.target.seed("speed_Hz", 9.0)
        self.target.seed("speedFilter_Hz", 8.75)
        with patch("builtins.input", side_effect=[
            "3", "invalid", "3", "12.5", "1", "4", "2", "q"
        ]), contextlib.redirect_stdout(io.StringIO()) as output:
            with self.motor._session(restore_settings=True):
                cli.run_easy_controls(self.motor)
        self.assertIn("Target set to 12.5 Hz", output.getvalue())
        self.assertIn("Run requested at 12.5 Hz", output.getvalue())
        self.assertIn("run request on", output.getvalue())
        self.assertIn("target 12.5, ramped 11.000, measured 9.000, filtered 8.750", output.getvalue())
        self.assertIn("Stop confirmed by the controller", output.getvalue())
        self.assertEqual(self.motor.get_velocity_target(), 5.0)
        self.assertEqual(self.motor.get("flagEnableRunAndIdentify"), 0)
        address = self.target.fields["flagEnableRunAndIdentify"]["address"]
        self.assertEqual([w["value"] for w in self.target.writes if w["address"] == address], [1, 0, 0])

    def test_fragmented_large_json_response_is_read_completely(self):
        client_socket, peer = socket.socketpair()
        client_socket.settimeout(2)
        expected = {"status": "OK", "message": "x" * 4096}

        def respond():
            with peer, peer.makefile("rb") as request:
                request.readline()
                encoded = (json.dumps(expected) + "\n").encode()
                for offset in range(0, len(encoded), 173):
                    peer.sendall(encoded[offset:offset + 173])

        worker = threading.Thread(target=respond)
        worker.start()
        client = DSSClient("unused", 0)
        client.connection = client_socket
        client.reader = client_socket.makefile("rb")
        try:
            self.assertEqual(client.execute({"name": "inspect"}), expected)
        finally:
            client.close()
            worker.join(timeout=3)
        self.assertFalse(worker.is_alive())


if __name__ == "__main__":
    unittest.main()
