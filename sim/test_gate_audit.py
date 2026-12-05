"""Tests for the audit verifier using synthetic records and keys."""

from pathlib import Path
import hmac
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from verify_gate_audit import ENTRY, GENESIS, verify


class AuditTests(unittest.TestCase):
    def setUp(self):
        self.key = b"\x05" * 32
        self.genesis = {"sequence": 0, "tag": GENESIS.hex()}
        self.first = self.entry(1, GENESIS)
        self.second = self.entry(2, self.first[-32:])

    def entry(self, sequence, previous):
        body = ENTRY.pack(sequence, 10, b"fixture", b"event", b"details", previous, GENESIS)[:-32]
        return body + hmac.digest(self.key, body, "sha256")

    def test_contiguous_records_extend_checkpoint(self):
        first = verify([self.first.hex()], self.key, self.genesis)
        head = verify([self.first.hex(), self.second.hex()], self.key, first)
        self.assertEqual(head, {"sequence": 2, "tag": self.second[-32:].hex()})

    def test_mutated_record_fails(self):
        edited = bytearray(self.second)
        edited[20] ^= 1
        with self.assertRaises(ValueError):
            verify([self.first.hex(), edited.hex()], self.key, self.genesis)

    def test_missing_records_and_truncation_fail(self):
        with self.assertRaises(ValueError):
            verify([self.second.hex()], self.key, self.genesis)
        head = verify([self.first.hex(), self.second.hex()], self.key, self.genesis)
        with self.assertRaises(ValueError):
            verify([self.first.hex()], self.key, head)


if __name__ == "__main__":
    unittest.main()
