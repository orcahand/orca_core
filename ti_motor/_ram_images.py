"""Check the actual C28x ELF load ranges before a RAM debug session."""

import hashlib
import json
from pathlib import Path
import struct

OUT = Path(__file__).resolve().parents[1] / "build/ti-ram"
ENTRY = {"cpu1": 0xA000, "cpu2": 0}
RAM = {
    "cpu1": [(0x400, 0x7F8), (0x8000, 0x10000), (0x10000, 0x12000)],
    "cpu2": [(0, 2), (0x400, 0x7F8), (0xC000, 0x10000), (0x16000, 0x1A000)],
}
IPC = [(0x3A000, 0x3A400), (0x3B000, 0x3B400)]


def verify_image(path, core, data=None):
    if data is None:
        data = path.read_bytes()
    ident, kind, machine, _, entry, phoff, shoff, _, _, phsize, phnum, shsize, shnum, names = (
        struct.unpack_from("<16sHHIIIIIHHHHHH", data))
    if (ident[:7], kind, machine, entry, phsize, shsize) != (
        b"\x7fELF\x01\x01\x01", 2, 141, ENTRY[core], 32, 40
    ):
        raise ValueError(f"Unexpected {core} executable format or entry point")

    def check_range(address, length_bytes, initialized):
        # In TI C28x ELF, addresses are words, sizes and file offsets are octets.
        ranges = RAM[core] if initialized else RAM[core] + IPC
        end = address + (length_bytes + 1) // 2
        if not any(low <= address < end <= high for low, high in ranges):
            raise ValueError(f"{core} range 0x{address:X}..0x{end:X} outside assigned RAM")

    loads = 0
    for i in range(phnum):
        typ, offset, vaddr, paddr, filesz, memsz, _, _ = struct.unpack_from("<8I", data, phoff + i * phsize)
        if typ == 1 and memsz:
            if paddr != vaddr or filesz % 2 or filesz > memsz or offset + filesz > len(data):
                raise ValueError(f"Invalid or relocated segment in {path}")
            check_range(paddr, memsz, filesz > 0)
            loads += 1
    sections = [struct.unpack_from("<10I", data, shoff + i * shsize) for i in range(shnum)]
    name_offset, name_size = sections[names][4:6]
    name_table = data[name_offset:name_offset + name_size]
    found = set()
    for name, typ, flags, addr, off, size, *_ in sections:
        label = name_table[name:].split(b"\0", 1)[0].decode()
        if size:
            if typ != 8 and off + size > len(data):
                raise ValueError(f"Truncated {label}")
            if flags & 2:
                check_range(addr, size, typ != 8)
            found.add(label)
    if not loads or not {"codestart", ".text", ".TI.ramfunc", ".debug_info", ".symtab"} <= found:
        raise ValueError(f"Missing loadable code or debug information in {path}")
    return {"file": f"{core}/{path.name}", "entry": entry, "load_segments": loads,
            "sha256": hashlib.sha256(data).hexdigest()}


def check_pair(directory=OUT):
    directory = Path(directory)
    recorded = json.loads((directory / "manifest.json").read_text())["images"]
    images = {}
    for core in ENTRY:
        path = directory / core / (core + "-ram.out")
        data = path.read_bytes()
        actual = verify_image(path, core, data)
        if actual != recorded[core]:
            raise ValueError(f"{core} differs from the validated build")
        print(f"{core} RAM ranges and SHA-256 verified")
        images[core] = (path, data)
    return images


if __name__ == "__main__":
    check_pair()
