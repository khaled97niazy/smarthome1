"""Generate per-device ESP-IDF NVS inputs. Does not connect to or flash any device."""

import argparse
import base64
import csv
import hashlib
import ipaddress
import json
from pathlib import Path
import secrets
from urllib.parse import urlparse


def mac_address(value):
    try:
        mac = bytes.fromhex(value.replace(":", ""))
    except ValueError as error:
        raise argparse.ArgumentTypeError("Enter a six-byte MAC address.") from error
    if len(mac) != 6 or not any(mac) or mac[0] & 1:
        raise argparse.ArgumentTypeError("Enter a unicast device MAC address.")
    return mac


def write_nvs(path, entries):
    with path.open("x", encoding="ascii", newline="") as file:
        writer = csv.writer(file, lineterminator="\n")
        writer.writerow(("key", "type", "encoding", "value"))
        writer.writerow(("gate-sec", "namespace", "", ""))
        for key, value in entries.items():
            if isinstance(value, bytes):
                writer.writerow((key, "data", "hex2bin", value.hex()))
            elif isinstance(value, str):
                writer.writerow((key, "data", "string", value))
            else:
                encoding, number = value
                writer.writerow((key, "data", encoding, number))


def basic_hash(user, password):
    credential = base64.b64encode(f"{user}:{password}".encode("ascii"))
    return hashlib.sha256(b"Basic " + credential).digest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True, help="New private directory outside the repository")
    parser.add_argument("--hub-ap", type=mac_address, required=True)
    parser.add_argument("--face-sta", type=mac_address, required=True)
    parser.add_argument("--plate-sta", type=mac_address)
    parser.add_argument("--gateway-sta", type=mac_address, required=True)
    parser.add_argument("--lockdown-count", type=int, choices=range(2, 21), default=5)
    parser.add_argument("--tamper-pin", type=int, choices=(36, 39), help="Input-only pin with an external 3.3 V pull-up")
    parser.add_argument("--ntp", required=True, help="NTP server reachable from the hub on the management network")
    parser.add_argument("--device-dns", type=ipaddress.IPv4Address, help="DNS server reachable from camera devices")
    parser.add_argument("--ota-base", help="HTTPS directory containing the device-specific signed updates")
    parser.add_argument("--ota-ca", type=Path, help="PEM CA certificate for signed OTA downloads")
    args = parser.parse_args()
    if not args.ntp or len(args.ntp) > 253 or not all(c.isascii() and (c.isalnum() or c in ".-:") for c in args.ntp):
        parser.error("Provide an NTP hostname or IP address.")
    if bool(args.ota_base) != bool(args.ota_ca):
        parser.error("Provide both --ota-base and --ota-ca.")
    ota_ca = None
    if args.ota_base:
        url = urlparse(args.ota_base)
        if url.scheme != "https" or not url.hostname or url.username or url.password or url.query or url.fragment:
            parser.error("Use an HTTPS update directory without embedded credentials or query parameters.")
        ota_ca = args.ota_ca.read_bytes()
        if len(ota_ca) > 3800 or b"BEGIN CERTIFICATE" not in ota_ca:
            parser.error("Use a PEM CA certificate up to 3,800 bytes.")

    def ota(name):
        return {"otaurl": f"{args.ota_base.rstrip('/')}/{name}.bin", "otaca": ota_ca} if ota_ca else {}

    addresses = [args.hub_ap, args.face_sta, args.gateway_sta]
    if args.plate_sta:
        addresses.append(args.plate_sta)
    if len(set(addresses)) != len(addresses):
        parser.error("Use a distinct MAC address for each device.")
    if args.out.resolve().is_relative_to(Path(__file__).resolve().parents[1]):
        parser.error("Store provisioning credentials outside the repository.")
    args.out.mkdir(mode=0o700)

    wifi = secrets.token_urlsafe(27)
    gateway = secrets.token_hex(32)
    camera_service = secrets.token_hex(32)
    plate_service = secrets.token_hex(32)
    bridge = secrets.token_hex(32)
    operator = secrets.token_urlsafe(24)
    viewer = secrets.token_urlsafe(24)
    pmk = secrets.token_bytes(16)
    audit_key = secrets.token_bytes(32)
    hub = {
        "wifi": wifi, "gateway": gateway, "ntp": args.ntp,
        "gwmac": args.gateway_sta, "pmk": pmk, "guest": secrets.token_bytes(32),
        "audit": audit_key, "adminsha": basic_hash("operator", operator),
        "viewsha": basic_hash("viewer", viewer), "lockcount": ("u8", args.lockdown_count),
        **ota("hub"),
    }
    if args.tamper_pin is not None:
        hub["tamperpin"] = ("i8", args.tamper_pin)
    for name, mac, service in (
        ("face", args.face_sta, camera_service),
        ("plate", args.plate_sta, plate_service),
    ):
        if mac is None:
            continue
        lmk = secrets.token_bytes(16)
        event = secrets.token_bytes(32)
        hub.update({f"{name}mac": mac, f"{name}lmk": lmk, f"{name}key": event})
        camera = {"wifi": wifi, "hubmac": args.hub_ap, "pmk": pmk,
                  "lmk": lmk, "event": event, "camservice": service, "ntp": args.ntp, **ota(name)}
        if args.device_dns:
            camera["dns"] = args.device_dns.packed
        if name == "face":
            camera["bridge"] = bridge
        write_nvs(args.out / f"{name}.csv", camera)

    write_nvs(args.out / "hub.csv", hub)
    credentials = {
        "wifi": wifi, "operator": operator, "viewer": viewer, "audit_key": audit_key.hex(),
        "SMARTHOME_GATEWAY_KEY": gateway, "SMARTHOME_CAMERA_KEY": camera_service,
        "SMARTHOME_BRIDGE_KEY": bridge, "SMARTHOME_PLATE_KEY": plate_service,
    }
    with (args.out / "credentials.json").open("x", encoding="ascii") as file:
        json.dump(credentials, file, indent=2)
    print("Provisioning inputs generated in the selected private directory.")


if __name__ == "__main__":
    main()
