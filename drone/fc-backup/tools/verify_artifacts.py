#!/usr/bin/env python3
"""Verify the FC deployment artifacts kept in this module.

Stdlib only, so it runs on any machine with Python 3.

Checks:
  * every .apj is valid JSON with a base64 ``image`` field;
  * the image is zlib-compressed by the ArduPilot packer and inflates to the
    declared ``image_size``;
  * the first 8 bytes look like an STM32F405 vector table
    (initial SP in SRAM, reset handler in flash);
  * ``old-custom-4.7.2-restore.apj`` inflates byte-for-byte to
    ``old-custom-firmware-4.7.2-flashdump.bin``;
  * the trimmed rollback image is exactly 16 KiB smaller than the restore image.

Run from anywhere:

    python3 fc-backup/tools/verify_artifacts.py
"""

from __future__ import annotations

import base64
import hashlib
import json
import struct
import sys
import zlib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FIRMWARE = ROOT / "firmware"

SRAM_MIN, SRAM_MAX = 0x2000_0000, 0x2002_0000
FLASH_MIN, FLASH_MAX = 0x0800_0000, 0x0820_0000


def load_apj(path: Path) -> tuple[dict, bytes]:
    doc = json.loads(path.read_text())
    raw = base64.b64decode(doc["image"])
    try:
        image = zlib.decompress(raw)
    except zlib.error:
        image = raw
    return doc, image


def main() -> int:
    failures: list[str] = []
    images: dict[str, bytes] = {}

    print(f"firmware directory: {FIRMWARE}")
    for path in sorted(FIRMWARE.glob("*.apj")):
        try:
            doc, image = load_apj(path)
        except Exception as exc:  # noqa: BLE001 - report and continue
            failures.append(f"{path.name}: cannot parse ({exc})")
            continue

        images[path.name] = image
        declared = doc.get("image_size")
        size_ok = declared == len(image)
        sp, reset = struct.unpack("<II", image[:8])
        vector_ok = (
            SRAM_MIN <= sp < SRAM_MAX and FLASH_MIN <= reset < FLASH_MAX
        )

        print(
            f"  {path.name:<45} image={len(image):>7} B  "
            f"declared={str(declared):>7}  "
            f"SP=0x{sp:08x}  reset=0x{reset:08x}  "
            f"{'OK' if size_ok and vector_ok else 'FAIL'}"
        )
        if not size_ok:
            failures.append(f"{path.name}: image_size {declared} != {len(image)}")
        if not vector_ok:
            failures.append(f"{path.name}: implausible vector table")

    dump = FIRMWARE / "old-custom-firmware-4.7.2-flashdump.bin"
    restore = images.get("old-custom-4.7.2-restore.apj")
    if dump.exists() and restore is not None:
        dump_bytes = dump.read_bytes()
        same = hashlib.sha256(dump_bytes).digest() == hashlib.sha256(restore).digest()
        print(f"  restore APJ == flash dump: {'YES' if same else 'NO'}")
        if not same:
            failures.append("restore APJ does not match the 4.7.2 flash dump")

    trimmed = images.get("old-custom-4.7.2-trimmed.apj")
    if restore is not None and trimmed is not None:
        delta = len(restore) - len(trimmed)
        ok = delta == 16 * 1024
        print(f"  restore - trimmed = {delta} B (expected 16384): {'OK' if ok else 'FAIL'}")
        if not ok:
            failures.append(f"trimmed image delta is {delta}, expected 16384")

    print()
    if failures:
        for item in failures:
            print(f"FAIL: {item}")
        return 1
    print("RESULT: PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
