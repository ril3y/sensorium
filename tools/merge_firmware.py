"""Merge a PlatformIO ESP32 build into one image that flashes at offset 0.

    python tools/merge_firmware.py firmware/.pio/build/m5sticks3 m5sticks3-factory.bin

Then flash it with:  esptool.py --chip auto write_flash 0x0 m5sticks3-factory.bin
The image also covers the settings (NVS) area and erases it. To update a configured board
and keep its settings, flash only firmware.bin at 0x10000.

The chip (and so the bootloader offset) is read from the bootloader image header, so no
per-board table is needed. Needs esptool (pip install esptool, or PlatformIO's copy).
"""
import argparse
import pathlib
import subprocess
import sys

# ESP image header, extended part: chip id (u16 little endian) at byte 12.
CHIPS = {0: ("esp32", 0x1000), 2: ("esp32s2", 0x1000), 5: ("esp32c3", 0x0),
         9: ("esp32s3", 0x0), 13: ("esp32c6", 0x0)}
PARTITIONS, BOOT_APP0, APP = 0x8000, 0xE000, 0x10000


def boot_app0_default() -> pathlib.Path:
    return (pathlib.Path.home() / ".platformio/packages/framework-arduinoespressif32"
            / "tools/partitions/boot_app0.bin")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("build_dir", type=pathlib.Path)
    ap.add_argument("out", type=pathlib.Path)
    ap.add_argument("--boot-app0", type=pathlib.Path, default=boot_app0_default())
    a = ap.parse_args()

    boot = a.build_dir / "bootloader.bin"
    parts = a.build_dir / "partitions.bin"
    app = a.build_dir / "firmware.bin"
    for f in (boot, parts, app, a.boot_app0):
        if not f.is_file():
            sys.exit(f"missing {f}")
    hdr = boot.read_bytes()[:16]
    if hdr[0] != 0xE9:
        sys.exit(f"{boot} is not an ESP image")
    chip_id = int.from_bytes(hdr[12:14], "little")
    if chip_id not in CHIPS:
        sys.exit(f"unknown chip id {chip_id} in {boot}; add it to CHIPS")
    chip, boot_off = CHIPS[chip_id]

    cmd = [sys.executable, "-m", "esptool", "--chip", chip, "merge_bin", "-o", str(a.out),
           hex(boot_off), str(boot), hex(PARTITIONS), str(parts),
           hex(BOOT_APP0), str(a.boot_app0), hex(APP), str(app)]
    print(" ".join(cmd))
    return subprocess.call(cmd)


if __name__ == "__main__":
    raise SystemExit(main())
