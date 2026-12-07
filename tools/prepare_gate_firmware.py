"""Prepare an isolated PlatformIO project for an ESP32 Secure Boot V2 build."""

import argparse
from pathlib import Path
import shutil

from package_gate_firmware import PROJECTS

ROOT = Path(__file__).resolve().parents[1]
SOURCES = {
    "hub": ("", ("gate_security.cpp", "audio_voice.cpp", "mic_i2s.cpp", "voice_data.cpp")),
    "face-local": ("cam_face", ()),
    "face-stream": ("cam_face_stream", ()),
    "plate": ("cam_plate", ("cam_plate/plate_code.cpp", "cam_plate/plate_ocr.cpp")),
}
SECURE_DEFAULTS = """\
CONFIG_AUTOSTART_ARDUINO=y
CONFIG_FREERTOS_HZ=1000
CONFIG_ESP32_REV_MIN_3=y
CONFIG_PARTITION_TABLE_CUSTOM=y
CONFIG_PARTITION_TABLE_CUSTOM_FILENAME="partitions.csv"
CONFIG_PARTITION_TABLE_OFFSET=0x10000
CONFIG_SECURE_BOOT=y
CONFIG_SECURE_BOOT_V2_ENABLED=y
CONFIG_SECURE_BOOT_BUILD_SIGNED_BINARIES=y
CONFIG_SECURE_FLASH_ENC_ENABLED=y
CONFIG_SECURE_FLASH_ENCRYPTION_MODE_RELEASE=y
CONFIG_SECURE_DISABLE_ROM_DL_MODE=y
CONFIG_NVS_ENCRYPTION=y
CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y
"""
PLATFORMIO = """\
[env:secure]
platform = espressif32@6.9.0
board = {board}
framework = arduino, espidf
board_build.partitions = partitions.csv
board_upload.flash_size = {flash}MB
board_upload.maximum_size = {slot}
"""
HUB_LIBRARIES = """\
lib_deps =
  madhephaestus/ESP32Servo@3.2.1
  miguelbalboa/MFRC522@1.4.12
  ricmoo/QRCode@0.0.1
build_flags = -Wno-error=unknown-pragmas
"""
CAMERA_CMAKE = """\
idf_component_get_property(arduino_dir framework-arduinoespressif32 COMPONENT_DIR)
set(sdk "${arduino_dir}/tools/sdk/esp32")
target_include_directories(${COMPONENT_LIB} PRIVATE
    "${sdk}/include/esp32-camera/driver/include"
    "${sdk}/include/esp32-camera/conversions/include")
target_link_libraries(${COMPONENT_LIB} PRIVATE "${sdk}/lib/libesp32-camera.a")
"""
FACE_CMAKE = """\
target_include_directories(${COMPONENT_LIB} PRIVATE
    "${sdk}/include/fb_gfx/include" "${sdk}/include/esp-dl/include")
foreach(directory detect image layer math model_zoo nn tool typedef)
    target_include_directories(${COMPONENT_LIB} PRIVATE "${sdk}/include/esp-dl/include/${directory}")
endforeach()
target_link_libraries(${COMPONENT_LIB} PRIVATE "${sdk}/lib/libfb_gfx.a"
    "${sdk}/ld/libhuman_face_detect.a" "${sdk}/ld/libmfn.a" "${sdk}/ld/libdl.a")
"""


def prepare(role, out, key):
    camera = role != "hub"
    local_face = role == "face-local"
    flash = 8 if local_face else 4
    slot = 0x380000 if local_face else 0x160000
    entry_dir, additional_sources = SOURCES[role]
    key_path = key.as_posix()
    if any(character in key_path for character in ('"', "\r", "\n")):
        raise ValueError("The signing key path cannot contain quotes or line breaks.")
    if key.is_relative_to(ROOT) and not key.is_relative_to(ROOT / ".pio"):
        raise ValueError("Keep the private signing key outside the repository or under its ignored .pio directory.")
    if out.is_relative_to(ROOT) and not out.is_relative_to(ROOT / ".pio"):
        raise ValueError("Create the generated project outside the repository or under its ignored .pio directory.")

    out.mkdir(parents=True)
    src = out / "src"
    shutil.copytree(ROOT / "include", src)
    shutil.copyfile(ROOT / "src" / entry_dir / "main.cpp", src / "gate_main.cpp")
    files = ["gate_main.cpp", *additional_sources]
    if camera:
        shutil.copytree(ROOT / "src" / "cam_common", src / "cam_common")
        shutil.copytree(ROOT / "src" / "cam_plate" / "quirc", src / "cam_plate" / "quirc")
        files.extend(("cam_common/cam_hw.cpp", "cam_common/cam_net.cpp", "cam_common/guest_qr.cpp"))
        files.extend(f"cam_plate/quirc/{name}.c" for name in ("decode", "identify", "quirc", "version_db"))
        for name in additional_sources:
            shutil.copyfile(ROOT / "src" / name, src / name)
        if role == "plate":
            for name in ("plate_code.h", "plate_ocr.h"):
                shutil.copyfile(ROOT / "src" / "cam_plate" / name, src / "cam_plate" / name)
    else:
        for name in (*additional_sources, "gate_security.h", "audio_voice.h", "mic_i2s.h", "voice_data.h"):
            shutil.copyfile(ROOT / "src" / name, src / name)

    ini = PLATFORMIO.format(board="esp32cam" if camera else "esp32dev", flash=flash, slot=slot)
    if camera:
        ini += "build_flags = -DBOARD_HAS_PSRAM -DCAMERA_MODEL_AI_THINKER -mfix-esp32-psram-cache-issue\n"
    else:
        ini += HUB_LIBRARIES
    (out / "platformio.ini").write_text(ini, encoding="utf-8")
    (out / "CMakeLists.txt").write_text(
        'cmake_minimum_required(VERSION 3.16)\ninclude($ENV{IDF_PATH}/tools/cmake/project.cmake)\n'
        f'project({PROJECTS[role]})\n', encoding="utf-8")

    entry_sources = "\n".join(f'    "{name}"' for name in files)
    include_dirs = ["."]
    if camera:
        include_dirs.append("cam_common")
    if role == "plate":
        include_dirs.append("cam_plate")
    source_includes = " ".join(f'"{name}"' for name in include_dirs)
    component = (f"idf_component_register(SRCS\n{entry_sources}\n    INCLUDE_DIRS {source_includes}\n"
                 "    REQUIRES framework-arduinoespressif32 esp_https_ota app_update nvs_flash)\n")
    if camera:
        component += CAMERA_CMAKE
    if local_face:
        component += FACE_CMAKE
    (src / "CMakeLists.txt").write_text(component, encoding="utf-8")

    defaults = SECURE_DEFAULTS + f'CONFIG_SECURE_BOOT_SIGNING_KEY="{key_path}"\nCONFIG_ESPTOOLPY_FLASHSIZE_{flash}MB=y\n'
    if camera:
        defaults += ("CONFIG_ESP32_SPIRAM_SUPPORT=y\nCONFIG_SPIRAM_BOOT_INIT=y\n"
                     "CONFIG_SPIRAM_USE_MALLOC=y\nCONFIG_SPIRAM_SPEED_40M=y\n")
    (out / "sdkconfig.defaults").write_text(defaults, encoding="utf-8")

    layout = (
        "nvs,data,nvs,0x11000,0x5000,\n"
        "otadata,data,ota,0x16000,0x2000,\n"
        f"app0,app,ota_0,0x20000,{slot:#x},\n"
        f"app1,app,ota_1,{0x20000 + slot:#x},{slot:#x},\n"
    )
    after_apps = 0x20000 + 2 * slot
    if local_face:
        layout += f"fr,data,0x40,{after_apps:#x},0x20000,encrypted\n"
        after_apps += 0x20000
    layout += f"nvs_keys,data,nvs_keys,{after_apps:#x},0x1000,encrypted\n"
    (out / "partitions.csv").write_text(layout, encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--role", choices=PROJECTS, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--signing-key", type=Path, required=True)
    args = parser.parse_args()
    key = args.signing_key.resolve()
    if not key.is_file():
        parser.error("Provide an existing RSA-3072 signing key.")
    try:
        prepare(args.role, args.out.resolve(), key)
    except (OSError, ValueError) as error:
        parser.exit(1, f"Could not prepare firmware build. {error}\n")
    print(f"Prepared {args.role} at {args.out}. Run pio run -d there to compile.")


if __name__ == "__main__":
    main()
