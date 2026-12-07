"""Package and verify Secure Boot V2 artifacts from a gate ESP-IDF build."""

import argparse
import hashlib
import json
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
    "SECURE_BOOT_V2_ENABLED", "SECURE_SIGNED_ON_UPDATE", "SECURE_DISABLE_ROM_DL_MODE",
    "SECURE_FLASH_ENCRYPTION_MODE_RELEASE", "NVS_ENCRYPTION",
    "BOOTLOADER_APP_ROLLBACK_ENABLE",
)
PARTITION = struct.Struct("<HBBII16sI")
FLASH_SIZE_CODES = {"4MB": 0x20, "8MB": 0x30}


def read_config(path):
    return dict(line.split("=", 1) for line in path.read_text(encoding="utf-8").splitlines()
                if line.startswith("CONFIG_") and "=" in line)


def read_partitions(data, flash_bytes, table_offset, role):
    partitions = []
    checksum_valid = False
    for location in range(0, len(data) - PARTITION.size + 1, PARTITION.size):
        marker, kind, subtype, offset, size, raw_name, flags = PARTITION.unpack_from(data, location)
        if marker == 0xEBEB:
            checksum = hashlib.md5(data[:location], usedforsecurity=False).digest()
            checksum_valid = data[location + 16:location + PARTITION.size] == checksum
            break
        if marker == 0xFFFF:
            break
        if marker != 0x50AA:
            raise ValueError("Invalid ESP-IDF partition entry.")
        name = raw_name.rstrip(b"\0").decode("ascii")
        if not size or offset < table_offset + 0x1000 or offset + size > flash_bytes:
            raise ValueError(f"{name} lies outside the configured flash layout.")
        partitions.append((offset, size, kind, subtype, name, flags))
    if not checksum_valid:
        raise ValueError("Invalid or missing ESP-IDF partition table checksum.")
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
    return by_kind


def package(args):
    config = read_config(args.sdkconfig)
    missing = [flag for flag in REQUIRED if config.get("CONFIG_" + flag) != "y"]
    if missing:
        raise ValueError("Required ESP-IDF options are off: " + ", ".join(missing))
    if config.get("CONFIG_SECURE_BOOT_INSECURE") == "y" or config.get("CONFIG_SECURE_INSECURE_ALLOW_DL_MODE") == "y":
        raise ValueError("Disable insecure Secure Boot and UART download options for production packaging.")
    revision = int(config["CONFIG_ESP32_REV_MIN_FULL"])
    if revision < 300:
        raise ValueError("This Secure Boot V2 workflow targets ESP32 silicon revision 3.0 or later.")
    flash_size = config["CONFIG_ESPTOOLPY_FLASHSIZE"].strip('"')
    if flash_size not in FLASH_SIZE_CODES:
        raise ValueError("Configure 4 MB or 8 MB for the installed gate board.")
    if args.role == "face-local" and flash_size != "8MB":
        raise ValueError("The local face firmware requires an 8 MB board for two OTA slots.")
    if args.role != "hub" and config.get("CONFIG_SPIRAM_BOOT_INIT") != "y":
        raise ValueError("Camera firmware must initialize its external RAM at boot.")
    generated_header = args.build_dir / "config" / "sdkconfig.h"
    defines = set(generated_header.read_text(encoding="utf-8").splitlines())
    compiled_flags = {f"#define CONFIG_{flag} 1" for flag in REQUIRED}
    compiled_flags.update({
        f'#define CONFIG_ESPTOOLPY_FLASHSIZE "{flash_size}"',
        f"#define CONFIG_ESP32_REV_MIN_FULL {revision}",
    })
    if args.role != "hub":
        compiled_flags.add("#define CONFIG_SPIRAM_BOOT_INIT 1")
    if not compiled_flags.issubset(defines):
        raise ValueError("Rebuild with this sdkconfig before packaging. The build configuration differs.")
    flash_bytes = int(flash_size[:-2]) * 1024 * 1024
    table_offset = int(config["CONFIG_PARTITION_TABLE_OFFSET"], 0)
    partition_path = args.build_dir / "partitions.bin"
    partitions = read_partitions(partition_path.read_bytes(), flash_bytes, table_offset, args.role)
    slot_size = min(partitions[0, 0x10][1], partitions[0, 0x11][1])
    loader_path = args.build_dir / "bootloader.bin"
    loader_header = loader_path.read_bytes()[:4]
    if len(loader_header) != 4 or loader_header[0] != 0xE9 or loader_header[3] & 0xF0 != FLASH_SIZE_CODES[flash_size]:
        raise ValueError("The bootloader header does not match the configured flash size.")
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
        for source, target in ((padded, app), (loader_path, loader)):
            tool("espsecure.py", "sign_data", "--version", "2", "--keyfile", args.signing_key, "--output", target, source)
            tool("espsecure.py", "verify_signature", "--version", "2", "--keyfile", public_key, target)
        if app.stat().st_size > slot_size:
            raise ValueError("The signed app does not fit in both OTA slots.")
        if 0x1000 + loader.stat().st_size > table_offset:
            raise ValueError("The signed bootloader reaches the partition table.")
        release = staging / "release"
        release.mkdir()
        flash_images = {
            loader: 0x1000,
            partition_path: table_offset,
            args.build_dir / "ota_data_initial.bin": partitions[1, 0][0],
            app: partitions[0, 0x10][0],
        }
        for source in (*flash_images, public_key):
            shutil.copyfile(source, release / source.name)
        manifest = {
            "role": args.role,
            "project": project,
            "minimum_chip_revision": revision,
            "flash_size_bytes": flash_bytes,
            "initial_flash_images": [
                {"file": source.name, "offset": hex(offset),
                 "sha256": hashlib.sha256(source.read_bytes()).hexdigest()}
                for source, offset in flash_images.items()
            ],
            "provisioning_partitions": {
                name: {"offset": hex(offset), "size_bytes": size}
                for name, (offset, size, _) in (
                    ("nvs", partitions[1, 2]), ("nvs_keys", partitions[1, 4])
                )
            },
        }
        (release / "flash-layout.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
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
