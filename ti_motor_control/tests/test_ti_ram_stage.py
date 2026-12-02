import struct
import sys
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts/superomegatests/ram_test"))
import bench_ram
from check_images import verify_image


def executable():
    # Minimal C28x ELF containing one two-word entry segment and debug sections.
    names = b"\0codestart\0.text\0.TI.ramfunc\0.debug_info\0.symtab\0.shstrtab\0"
    sections = ["codestart", ".text", ".TI.ramfunc", ".debug_info", ".symtab", ".shstrtab"]
    table = 92 + len(names)
    data = bytearray(table + 40 * (1 + len(sections)))
    struct.pack_into("<16sHHIIIIIHHHHHH", data, 0, b"\x7fELF\x01\x01\x01", 2, 141, 1,
                     0xA000, 52, table, 0, 52, 32, 1, 40, 7, 6)
    struct.pack_into("<8I", data, 52, 1, 84, 0xA000, 0xA000, 4, 4, 5, 2)
    data[84:88] = bytes.fromhex("12345678")
    data[92:table] = names
    for i, name in enumerate(sections, 1):
        is_names = name == ".shstrtab"
        struct.pack_into("<10I", data, table + 40*i, names.index(name.encode()), 3 if is_names else 1,
                         2 if i <= 3 else 0, 0xA000, 92 if is_names else 84,
                         len(names) if is_names else 4, 0, 0, 1, 0)
    return data


class RamStageTests(unittest.TestCase):
    def test_ram_payload_matches_little_endian_words(self):
        data = executable()
        verify_image(Path("cpu1.out"), "cpu1", data)
        self.assertEqual(list(bench_ram.initialized_chunks(data)), [(0xA000, "13330,30806")])

    def test_flash_destination_rejected_with_valid_ram_entry(self):
        data = executable()
        struct.pack_into("<II", data, 52 + 8, 0x80000, 0x80000)
        with self.assertRaisesRegex(ValueError, "outside assigned RAM"):
            verify_image(Path("cpu1.out"), "cpu1", data)

    def test_reject_segment_crossing_last_ram_word(self):
        data = executable()
        struct.pack_into("<II", data, 52 + 8, 0x11FFF, 0x11FFF)
        with self.assertRaisesRegex(ValueError, "outside assigned RAM"):
            verify_image(Path("cpu1.out"), "cpu1", data)

    def test_no_cpu2_upload_until_cpu1_confirms_ram_ownership(self):
        images = {"cpu1": object(), "cpu2": object()}
        cpu1, cpu2 = Mock(), Mock()
        cpu1.execute.side_effect = [{"status": "OK"}] * 3 + [{"status": "OK", "stage": 0}]
        with patch.object(bench_ram, "upload", return_value={"gateAddress": 0x9000}) as upload, \
                patch.object(bench_ram.time, "sleep"), self.assertRaisesRegex(RuntimeError, "ownership"):
            bench_ram.stage(cpu1, cpu2, images)
        upload.assert_called_once_with(cpu1, "cpu1", images["cpu1"])
        cpu2.execute.assert_not_called()


if __name__ == "__main__":
    unittest.main()
