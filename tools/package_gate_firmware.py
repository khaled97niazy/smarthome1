"""Package and verify Secure Boot V2 artifacts from a gate ESP-IDF build."""

import argparse
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import tempfile

PROJECTS = {
    "hub": "smarthome_hub",
    "face-local": "smarthome_face_local",
    "face-stream": "smarthome_face_stream",
    "plate": "smarthome_plate",
}
REQUIRED = (
    "SECURE_BOOT_V2_ENABLED", "SECURE_SIGNED_ON_UPDATE",
    "SECURE_FLASH_ENCRYPTION_MODE_RELEASE", "NVS_ENCRYPTION",
    "BOOTLOADER_APP_ROLLBACK_ENABLE",
)
PARTITION = struct.Struct("<HBBII16sI")


def read_config(path):
    return dict(line.split("=", 1) for line in path.read_text(encoding="utf-8").splitlines()
                if line.startswith("CONFIG_") and "=" in line)


def read_partitions(data, flash_bytes, table_offset, role):
    partitions = []
    for location in range(0, len(data) - PARTITION.size + 1, PARTITION.size):
        marker, kind, subtype, offset, size, raw_name, flags = PARTITION.unpack_from(data, location)
        if marker in (0xEBEB, 0xFFFF):
            break
        if marker != 0x50AA:
            raise ValueError("Invalid ESP-IDF partition entry.")
        name = raw_name.rstrip(b"\0").decode("ascii")
        if not size or offset < table_offset + 0x1000 or offset + size > flash_bytes:
            raise ValueError(f"{name} lies outside the configured flash layout.")
        partitions.append((offset, size, kind, subtype, name, flags))
    ordered = sorted(partitions)
    if any(left[0] + left[1] > right[0] for left, right in zip(ordered, ordered[1:])):
        raise ValueError("Partitions overlap.")
    by_kind = {(kind, subtype): (offset, size, flags) for offset, size, kind, subtype, _, flags in partitions}
    if not {(0, 0x10), (0, 0x11), (1, 0), (1, 2), (1, 4)}.issubset(by_kind):
        raise ValueError("The layout needs two OTA slots, OTA data, NVS, and NVS keys.")
    if by_kind[1, 2][2] & 1 or not by_kind[1, 4][2] & 1:
        raise ValueError("Mark the NVS keys partition encrypted and leave the NVS data flag clear.")
    if role == "face-local" and not any(name == "fr" and flags & 1 for _, _, _, _, name, flags in partitions):
        raise ValueError("The local face camera needs an encrypted face database partition.")
    return min(by_kind[0, 0x10][1], by_kind[0, 0x11][1])


def package(args):
    config = read_config(args.sdkconfig)
    missing = [flag for flag in REQUIRED if config.get("CONFIG_" + flag) != "y"]
    if missing:
        raise ValueError("Required ESP-IDF options are off: " + ", ".join(missing))
    revision = int(config["CONFIG_ESP32_REV_MIN_FULL"])
    if revision < 300:
        raise ValueError("This Secure Boot V2 workflow targets ESP32 silicon revision 3.0 or later.")
    flash_size = config["CONFIG_ESPTOOLPY_FLASHSIZE"].strip('"')
    if flash_size not in {"4MB", "8MB"}:
        raise ValueError("Configure 4 MB or 8 MB for the installed gate board.")
    if args.role == "face-local" and flash_size != "8MB":
        raise ValueError("The local face firmware requires an 8 MB board for two OTA slots.")
    flash_bytes = int(flash_size[:-2]) * 1024 * 1024
    table_offset = int(config["CONFIG_PARTITION_TABLE_OFFSET"], 0)
    partition_path = args.build_dir / "partitions.bin"
    slot_size = read_partitions(partition_path.read_bytes(), flash_bytes, table_offset, args.role)
    bound_key = args.sdkconfig.parent / config["CONFIG_SECURE_BOOT_SIGNING_KEY"].strip('"')
    if bound_key.resolve() != args.signing_key.resolve():
        raise ValueError("Package with the same signing key path configured for the build.")

    def tool(file, *options):
        subprocess.run([sys.executable, str(args.esptool_dir / file), *map(str, options)], check=True)

    with tempfile.TemporaryDirectory(dir=args.out.parent) as work:
        staging = Path(work)
        padded = staging / "app-padded.bin"
        app = staging / "app-signed.bin"
        loader = staging / "bootloader-signed.bin"
        public_key = staging / "signing-public.pem"
        tool("esptool.py", "--chip", "esp32", "elf2image",
             "--flash_mode", config["CONFIG_ESPTOOLPY_FLASHMODE"].strip('"'),
             "--flash_freq", config["CONFIG_ESPTOOLPY_FLASHFREQ"].strip('"'),
             "--flash_size", flash_size, "--elf-sha256-offset", "0xb0",
             "--min-rev-full", revision, "--secure-pad-v2",
             "-o", padded, args.build_dir / "firmware.elf")
        with padded.open("rb") as stream:
            image_header = stream.read(0x70)
        app_magic = struct.unpack_from("<I", image_header, 0x20)[0]
        project = image_header[0x50:0x70].split(b"\0", 1)[0].decode("ascii")
        if app_magic != 0xABCD5432 or project != PROJECTS[args.role]:
            raise ValueError(f"Image project {project!r} is not valid for {args.role}.")
        tool("espsecure.py", "extract_public_key", "--version", "2", "--keyfile", args.signing_key, public_key)
        for source, target in ((padded, app), (args.build_dir / "bootloader.bin", loader)):
            tool("espsecure.py", "sign_data", "--version", "2", "--keyfile", args.signing_key, "--output", target, source)
            tool("espsecure.py", "verify_signature", "--version", "2", "--keyfile", public_key, target)
        if app.stat().st_size > slot_size:
            raise ValueError("The signed app does not fit in both OTA slots.")
        if 0x1000 + loader.stat().st_size > table_offset:
            raise ValueError("The signed bootloader reaches the partition table.")
        release = staging / "release"
        release.mkdir()
        for source in (app, loader, public_key, partition_path, args.build_dir / "ota_data_initial.bin"):
            shutil.copyfile(source, release / source.name)
        release.rename(args.out)

    print(f"Verified Secure Boot V2 app and bootloader for {args.role}. "
          f"Partition table at 0x{table_offset:x}. No device was flashed.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--role", choices=PROJECTS, required=True)
    for name in ("sdkconfig", "build-dir", "esptool-dir", "signing-key", "out"):
        parser.add_argument("--" + name, type=Path, required=True)
    args = parser.parse_args()
    if args.out.exists():
        parser.error("Choose a new output directory.")
    try:
        package(args)
    except (OSError, ValueError, KeyError, struct.error, subprocess.CalledProcessError) as error:
        parser.exit(1, f"Firmware packaging failed. {error}\n")


if __name__ == "__main__":
    main()
