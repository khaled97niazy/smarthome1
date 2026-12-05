"""Verify authenticator tags and chain continuity against a separate audit checkpoint."""

import argparse
import hashlib
import hmac
import json
from pathlib import Path
import struct

ENTRY = struct.Struct("<QQ20s24s112s32s32s")
GENESIS = bytes(32)


def verify(lines, key, checkpoint):
    if len(key) != 32:
        raise ValueError("The audit key must be 32 bytes.")
    last_sequence = checkpoint["sequence"]
    last_tag = bytes.fromhex(checkpoint["tag"])
    if last_sequence < 0 or len(last_tag) != 32:
        raise ValueError("Invalid checkpoint.")
    exported_tail = 0
    for line in lines:
        if not line.strip():
            continue
        raw = bytes.fromhex(line)
        sequence, _, _, _, _, previous, tag = ENTRY.unpack(raw)
        expected = hmac.digest(key, raw[:-32], hashlib.sha256)
        if not hmac.compare_digest(tag, expected):
            raise ValueError(f"Invalid record tag at sequence {sequence}.")
        if exported_tail and sequence != exported_tail + 1:
            raise ValueError("Sequence gap or reordered records in export.")
        exported_tail = sequence
        if sequence < last_sequence:
            continue
        if sequence == last_sequence:
            if not hmac.compare_digest(tag, last_tag):
                raise ValueError("Record conflicts with the checkpoint.")
            continue
        if sequence != last_sequence + 1 or not hmac.compare_digest(previous, last_tag):
            raise ValueError("Export does not extend the saved checkpoint.")
        last_sequence, last_tag = sequence, tag
    if exported_tail < checkpoint["sequence"]:
        raise ValueError("The export ends before the saved checkpoint.")
    return {"sequence": last_sequence, "tag": last_tag.hex()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("export", type=Path)
    parser.add_argument("--credentials", type=Path, required=True)
    parser.add_argument("--checkpoint", type=Path, required=True)
    args = parser.parse_args()
    with args.credentials.open(encoding="utf-8") as file:
        key = bytes.fromhex(json.load(file)["audit_key"])
    checkpoint = {"sequence": 0, "tag": GENESIS.hex()}
    if args.checkpoint.exists():
        checkpoint = json.loads(args.checkpoint.read_text(encoding="utf-8"))
    try:
        with args.export.open(encoding="ascii") as file:
            nxt = verify(file, key, checkpoint)
    except (ValueError, struct.error) as error:
        parser.exit(1, f"Audit verification failed. {error}\n")
    temporary = args.checkpoint.with_suffix(".pending")
    with temporary.open("x", encoding="utf-8") as file:
        json.dump(nxt, file)
    temporary.replace(args.checkpoint)
    print(f"Verified audit through record {nxt['sequence']}.")


if __name__ == "__main__":
    main()
