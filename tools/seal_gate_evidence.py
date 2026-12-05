"""Seal an approved incident image and signed custody metadata on a trusted workstation."""

import argparse
import hashlib
import json
from pathlib import Path
import secrets
from datetime import datetime, timezone

from cryptography.hazmat.primitives import serialization
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey
from cryptography.hazmat.primitives.ciphers.aead import AESGCM

FORMAT = b"SMARTHOME-EVIDENCE-1\x00"
MAX_IMAGE_BYTES = 16 * 1024 * 1024


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("image", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--encryption-key", type=Path, required=True, help="File containing 32 raw AES key bytes")
    parser.add_argument("--signing-key", type=Path, required=True, help="PEM Ed25519 private key")
    parser.add_argument("--approved-by", required=True)
    parser.add_argument("--collector", required=True)
    parser.add_argument("--audit-sequence", required=True, type=int)
    args = parser.parse_args()
    if args.audit_sequence < 1:
        parser.error("Use a positive sequence number from the verified audit log.")
    signing_key = serialization.load_pem_private_key(args.signing_key.read_bytes(), password=None)
    if not isinstance(signing_key, Ed25519PrivateKey):
        parser.error("Use an Ed25519 signing key.")
    key = args.encryption_key.read_bytes()
    if len(key) != 32:
        parser.error("Use a separate 32-byte evidence encryption key.")
    with args.image.open("rb") as source:
        image = source.read(MAX_IMAGE_BYTES + 1)
    if not image or len(image) > MAX_IMAGE_BYTES:
        parser.error("Choose an approved image of 1 byte to 16 MiB.")
    metadata = json.dumps({
        "utc": datetime.now(timezone.utc).isoformat(),
        "collector": args.collector,
        "approved_by": args.approved_by,
        "audit_sequence": args.audit_sequence,
        "image_sha256": hashlib.sha256(image).hexdigest(),
    }, sort_keys=True, separators=(",", ":")).encode("utf-8")
    bundle = len(metadata).to_bytes(4, "big") + metadata + signing_key.sign(metadata) + image
    nonce = secrets.token_bytes(12)
    protected = FORMAT + nonce + AESGCM(key).encrypt(nonce, bundle, FORMAT)
    with args.out.open("xb") as output:
        output.write(protected)
    print("Approved custody package sealed.")


if __name__ == "__main__":
    main()
