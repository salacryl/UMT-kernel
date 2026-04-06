#!/usr/bin/env python3
"""
mkfs-umt.py — UMTF Flat-Filesystem-Image erstellen

Verwendung:
    python3 tools/mkfs-umt.py umt-fs.img datei1 [datei2 ...]
    python3 tools/mkfs-umt.py umt-fs.img fs_root/

Format:
    [0x00] magic   u32 LE  0x46544D55 ("UMTF")
    [0x04] count   u32 LE  Anzahl Dateien
    [0x08] entries count × 32 Bytes
             +0x00  24 Bytes  Dateiname (null-terminiert)
             +0x18   4 Bytes  Offset in Datensektion (u32 LE)
             +0x1C   4 Bytes  Dateigröße (u32 LE)
    [0x08+count*32] Datensektion
"""

import struct
import sys
import os

MAGIC = 0x46544D55  # "UMTF"
NAME_SIZE = 24


def create_image(output: str, files: list[tuple[str, bytes]]) -> None:
    count = len(files)

    # Offsets in der Datensektion berechnen
    entries = []
    data_parts = []
    offset = 0
    for name, data in files:
        name_b = name.encode("ascii")
        if len(name_b) > NAME_SIZE - 1:
            raise ValueError(f"Dateiname zu lang (max {NAME_SIZE-1} Zeichen): {name}")
        name_padded = name_b + b"\x00" * (NAME_SIZE - len(name_b))
        entries.append(struct.pack("<24sII", name_padded, offset, len(data)))
        data_parts.append(data)
        offset += len(data)

    with open(output, "wb") as f:
        # Header
        f.write(struct.pack("<II", MAGIC, count))
        # Einträge
        for entry in entries:
            f.write(entry)
        # Datensektion
        for data in data_parts:
            f.write(data)

    total = os.path.getsize(output)
    print(f"UMTF Image: {output}  ({count} Datei(en), {total} Bytes)")
    for (name, data), entry in zip(files, entries):
        print(f"  {name:<22}  {len(data):>6} Bytes")


def collect_files(paths: list[str]) -> list[tuple[str, bytes]]:
    result = []
    for path in paths:
        if os.path.isdir(path):
            for fname in sorted(os.listdir(path)):
                fpath = os.path.join(path, fname)
                if os.path.isfile(fpath):
                    with open(fpath, "rb") as f:
                        result.append((fname, f.read()))
        elif os.path.isfile(path):
            with open(path, "rb") as f:
                result.append((os.path.basename(path), f.read()))
        else:
            raise FileNotFoundError(f"Nicht gefunden: {path}")
    return result


if __name__ == "__main__":
    if len(sys.argv) < 3:
        print(__doc__)
        sys.exit(1)

    output = sys.argv[1]
    files = collect_files(sys.argv[2:])
    if not files:
        print("Fehler: Keine Dateien gefunden.")
        sys.exit(1)

    create_image(output, files)
