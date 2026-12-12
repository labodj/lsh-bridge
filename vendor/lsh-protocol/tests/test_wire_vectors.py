"""Cross-check committed v3 examples against the schema and an independent codec."""

import json
import re
import unittest
from pathlib import Path

import msgpack
from jsonschema.validators import validator_for


class WireContract(unittest.TestCase):
    def test_uart_recovery_traces(self):
        shared = Path(__file__).resolve().parents[1] / "shared"
        traces = json.loads((shared / "lsh_protocol_golden_payloads.json").read_text())["uartRecovery"]
        self.assertTrue(traces)
        for name, trace in traces.items():
            with self.subTest(name=name):
                self.assertEqual(len(bytes.fromhex(trace["uart"])), len(trace["events"]))
                self.assertRegex(trace["events"], r"^[.D]*F$")
                self.assertIn(len(bytes.fromhex(trace["recovered"])), (1, 2))

    def test_golden_payloads_and_wire_vectors(self):
        shared = Path(__file__).resolve().parents[1] / "shared"
        golden = json.loads((shared / "lsh_protocol_golden_payloads.json").read_text())
        schema = json.loads((shared / "lsh_protocol.schema.json").read_text())
        validator = validator_for(schema)
        validator.check_schema(schema)
        validate = validator(schema).validate
        for name, payload in golden["payloads"].items():
            with self.subTest(example=name):
                validate(payload)
        self.assertTrue(golden["wireVectors"])
        for name, vector in golden["wireVectors"].items():
            with self.subTest(vector=name):
                payload = vector["payload"]
                validate(payload)
                raw = bytes.fromhex(vector["msgpack"])
                self.assertEqual(msgpack.unpackb(raw), payload)
                self.assertEqual(msgpack.packb(payload), raw)
                escaped = raw.replace(b"\xdb", b"\xdb\xdd").replace(
                    b"\xc0", b"\xdb\xdc"
                )
                self.assertEqual(
                    bytes.fromhex(vector["uart"]), b"\xc0" + escaped + b"\xc0"
                )

    def test_documented_two_relay_exchange(self):
        root = Path(__file__).resolve().parents[1]
        schema = json.loads((root / "shared/lsh_protocol.schema.json").read_text())
        validate = validator_for(schema)(schema).validate
        example = (
            (root / "README.md")
            .read_text()
            .split("### A complete two-relay exchange", 1)[1]
            .split("\n## ", 1)[0]
        )
        frames = [
            json.loads(payload)
            for payload in re.findall(
                r"^\| (?:Bridge|Controller)\s*\| `([^`]+)`", example, re.MULTILINE
            )
        ]
        self.assertEqual([frame["p"] for frame in frames], [4, 10, 1, 11, 2, 13, 2])
        for frame in frames:
            validate(frame)
        ids = frames[2]["a"]
        state = frames[4]["s"][0]
        command = frames[5]
        self.assertEqual(
            [relay for bit, relay in enumerate(ids) if state & (1 << bit)], [5]
        )
        self.assertEqual(command, {"p": 13, "i": 1, "s": 1})
        self.assertEqual(state | (1 << ids.index(command["i"])), frames[6]["s"][0])
