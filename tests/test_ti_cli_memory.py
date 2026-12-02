"""Check the motor CLI against the installed DSS TestServer command contract."""

import importlib.util
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
import json
import socket
import threading
import contextlib
import io


SOURCE_DIR = Path(__file__).resolve().parents[1] / "scripts" / "superomegatests"
sys.path.insert(0, str(SOURCE_DIR))
SPEC = importlib.util.spec_from_file_location(
    "ti_memory_cli", SOURCE_DIR / "omegasuperultimateamazingsuperbextraviganttests.py"
)
cli = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(cli)


class FakeDssServer:
    def __init__(self, fail=False):
        self.memory = {}
        self.fail = fail
        self.requests = []

    def execute(self, command):
        self.requests.append(command)
        if self.fail:
            return {"status": "FAIL", "message": "Target is not connected"}
        address = command["address"]
        if command["name"] == "writeData":
            assert "value" in command and "values" not in command
            for offset in range(command["typeSize"] // 16):
                self.memory[address + offset] = (command["value"] >> (16 * offset)) & 0xFFFF
            return {"status": "OK"}
        if command["name"] == "readData":
            return {"status": "OK", "value": self.memory.get(address, 0)}
        raise AssertionError(command)


class TiCliMemoryTests(unittest.TestCase):
    def setUp(self):
        self.original_map = dict(cli.MOTOR_VARS)

    def tearDown(self):
        cli.MOTOR_VARS.clear()
        cli.MOTOR_VARS.update(self.original_map)

    def test_current_limit_speed_and_run_flag_round_trip(self):
        server = FakeDssServer()
        for key, value in (("maxCurrent_A", "0.5"), ("speedRef_Hz", "15.0"),
                           ("flagEnableRunAndIdentify", "1")):
            with self.subTest(key=key):
                cli.write_var(server, key, value)
                self.assertEqual(cli.read_var(server, key), float(value))
        self.assertEqual(server.requests[0]["value"], 0x3F000000)
        self.assertEqual(server.requests[0]["typeSize"], 32)

    def test_restore_uses_the_same_valid_write_protocol(self):
        server = FakeDssServer()
        cli.restore_snapshot(server, {"speedRef_Hz": [0, 0x4170]})
        self.assertEqual(cli.read_var(server, "speedRef_Hz"), 15.0)

    def test_server_failures_are_reported(self):
        server = FakeDssServer(fail=True)
        for action in (lambda: cli.write_var(server, "speedRef_Hz", "15.0"),
                       lambda: cli.read_var(server, "speedRef_Hz")):
            with self.assertRaisesRegex(RuntimeError, "Target is not connected"):
                action()

    def test_read_only_status_is_never_written_or_snapshotted(self):
        server = FakeDssServer()
        with self.assertRaisesRegex(ValueError, "read-only"):
            cli.write_var(server, "ISRCount", "0")
        snapshot = cli.capture_snapshot(server)
        self.assertNotIn("ISRCount", snapshot)
        self.assertNotIn("faultMtrNow", snapshot)

    def test_unmatched_firmware_blocks_resume_and_writes(self):
        commands = []

        class RejectedProgram:
            def open(self):
                pass

            def close(self):
                pass

            def execute(self, command):
                commands.append(command["name"])
                if command["name"] == "connect":
                    return {"status": "OK"}
                return {"status": "FAIL", "message": "program differs"}

        with patch.object(sys, "argv", ["ti-cli", "--program", "example.out", "--resume"]), \
                patch.object(cli, "DSSClient", return_value=RejectedProgram()):
            with self.assertRaisesRegex(RuntimeError, "program differs"):
                cli.main()
        self.assertEqual(commands, ["connect", "verifyProgram"])

    def test_verified_symbols_replace_stale_addresses(self):
        relocated = {
            key: {"address": 0x2000 + index * 4, "words": cli.get_word_count(dtype)}
            for index, (key, (_, dtype, _)) in enumerate(cli.MOTOR_VARS.items())
        }

        class Symbols:
            def execute(self, command):
                if command["name"] == "verifyProgram":
                    return {"status": "OK"}
                return {"status": "OK", "fields": relocated}

        cli.verify_firmware(Symbols(), "example.out")
        for key, field in relocated.items():
            self.assertEqual(cli.MOTOR_VARS[key][0], field["address"])

    def test_invalid_symbol_size_leaves_the_address_map_unchanged(self):
        original = dict(cli.MOTOR_VARS)
        fields = {
            key: {"address": 0x2000 + index * 4, "words": cli.get_word_count(dtype)}
            for index, (key, (_, dtype, _)) in enumerate(original.items())
        }
        fields["speedRef_Hz"]["words"] = 1

        class WrongSize:
            def execute(self, command):
                return {"status": "OK", "fields": fields}

        with self.assertRaisesRegex(RuntimeError, "type size differs"):
            cli.verify_firmware(WrongSize(), "example.out")
        self.assertEqual(cli.MOTOR_VARS, original)

    def test_exit_stops_the_motor_without_restoring_an_initial_run_request(self):
        class ReadyServer(FakeDssServer):
            def open(self):
                pass

            def close(self):
                pass

            def execute(self, command):
                name = command["name"]
                if name in ("connect", "verifyProgram", "resolveAddresses"):
                    self.requests.append(command)
                    return {"status": "OK", "fields": {
                        key: {"address": address, "words": cli.get_word_count(dtype)}
                        for key, (address, dtype, _) in cli.MOTOR_VARS.items()
                    }}
                return super().execute(command)

        server = ReadyServer()
        run_address = cli.MOTOR_VARS["flagEnableRunAndIdentify"][0]
        server.memory[run_address] = 1
        server.memory[cli.MOTOR_VARS["flagInitializeDone"][0]] = 1
        with patch.object(sys, "argv", ["ti-cli", "--program", "example.out"]), \
                patch.object(cli, "DSSClient", return_value=server), \
                patch("builtins.input", return_value="exit"), \
                contextlib.redirect_stdout(io.StringIO()):
            cli.main()
        run_writes = [request["value"] for request in server.requests
                      if request["name"] == "writeData" and request["address"] == run_address]
        self.assertEqual(run_writes, [0])
        self.assertEqual(server.memory[run_address], 0)

    def test_failed_target_write_aborts_and_preserves_original_error(self):
        from unittest.mock import Mock

        server = Mock()
        server.execute.return_value = {"status": "OK"}
        with patch.object(sys, "argv", ["ti-cli", "--program", "example.out"]), \
                patch.object(cli, "DSSClient", return_value=server), \
                patch.object(cli, "verify_firmware"), \
                patch.object(cli, "read_var", return_value=1), \
                patch.object(cli, "capture_snapshot", return_value={}), \
                patch.object(cli, "write_var", side_effect=[RuntimeError("original write failed"),
                                                          RuntimeError("cleanup failed")]) as write, \
                patch("builtins.input", return_value="flagEnableRunAndIdentify 1") as user_input, \
                contextlib.redirect_stdout(io.StringIO()) as output:
            with self.assertRaisesRegex(RuntimeError, "original write failed"):
                cli.main()
        user_input.assert_called_once()
        self.assertEqual([call.args[2] for call in write.call_args_list], ["1", "0"])
        server.close.assert_called_once()
        self.assertIn("Switch off motor supply power", output.getvalue())

    def test_cleanup_failure_after_exit_is_reported_as_failure(self):
        from unittest.mock import Mock

        server = Mock()
        server.execute.return_value = {"status": "OK"}
        with patch.object(sys, "argv", ["ti-cli", "--program", "example.out"]), \
                patch.object(cli, "DSSClient", return_value=server), \
                patch.object(cli, "verify_firmware"), \
                patch.object(cli, "read_var", return_value=1), \
                patch.object(cli, "capture_snapshot", return_value={}), \
                patch.object(cli, "write_var", side_effect=RuntimeError("stop failed")), \
                patch("builtins.input", return_value="exit"), \
                contextlib.redirect_stdout(io.StringIO()):
            with self.assertRaisesRegex(RuntimeError, "stop failed"):
                cli.main()
        server.close.assert_called_once()

    def test_fragmented_large_json_response_is_read_completely(self):
        from DSSClient import DSSClient

        client_socket, peer = socket.socketpair()
        client_socket.settimeout(2)
        peer.settimeout(2)
        expected = {"status": "OK", "message": "x" * 4096}

        def respond():
            with peer:
                with peer.makefile("rb") as request:
                    request.readline()
                encoded = (json.dumps(expected) + "\n").encode()
                for offset in range(0, len(encoded), 173):
                    peer.sendall(encoded[offset:offset + 173])

        worker = threading.Thread(target=respond)
        worker.start()
        client = DSSClient("unused", 0)
        client.connection = client_socket
        client.reader = client_socket.makefile("rb")
        client.is_connected = 1
        try:
            self.assertEqual(client.execute({"name": "inspect"}), expected)
        finally:
            client.close()
            worker.join(timeout=3)
        self.assertFalse(worker.is_alive())


if __name__ == "__main__":
    unittest.main()
