"""Cross-check committed v3 examples against the schema and an independent codec."""

import json
import re
import runpy
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

import msgpack
from jsonschema.validators import validator_for

from tools import generate_lsh_protocol as generator


def uart_frame(raw):
    """Frame the independent codec's output according to the public wire spec."""
    escaped = raw.replace(b"\xdb", b"\xdb\xdd").replace(b"\xc0", b"\xdb\xdc")
    return b"\xc0" + escaped + b"\xc0"


def cpp_contract(spec, target, payload_header):
    """Compare actual C++ constants with the specification and independent codecs."""
    yield "#include <string_view>"
    yield f"using namespace lsh::{target};"
    yield "using namespace constants::payloads;"
    yield f'static_assert(protocol::SPEC_REVISION == {spec["meta"]["specRevision"]});'
    yield f'static_assert(protocol::WIRE_PROTOCOL_MAJOR == {spec["meta"]["wireProtocolMajor"]});'
    for key, value in spec["keys"].items():
        yield f"static_assert(std::string_view(protocol::{key}) == {json.dumps(value)});"
    for entry in spec["commands"]:
        name = entry.get("cppName", entry["name"])
        yield f'static_assert(int(protocol::Command::{name}) == {entry["value"]});'
    for click in spec["clickTypes"]:
        yield f'static_assert(int(protocol::ProtocolClickType::{click["cppName"]}) == {click["value"]});'
    for key, byte in zip(("END", "ESCAPE", "ESCAPED_END", "ESCAPED_ESCAPE"), b"\xc0\xdb\xdc\xdd"):
        yield f"static_assert(transport::MSGPACK_FRAME_{key} == {byte});"

    commands = {entry["name"]: entry["value"] for entry in spec["commands"]}
    for item in spec["staticPayloads"]:
        symbol = item.get("symbolName", item["name"])
        enum = item.get("cppName", item["name"])
        if target not in item["targets"]:
            if re.search(rf"\b{enum}\b|_{symbol}_BYTES\b", payload_header):
                raise AssertionError(f"Unexpected {symbol} payload for {target}")
            continue
        yield f"static_assert(int(StaticType::{enum}) >= 0);"
        payload = {"p": commands[item["command"]]}
        compact = json.dumps(payload, separators=(",", ":")).encode()
        raw = msgpack.packb(payload)
        for prefix, data in (
            ("JSON_RAW", compact), ("JSON_SERIAL", compact + b"\n"),
            ("MSGPACK_RAW", raw), ("MSGPACK_SERIAL", uart_frame(raw)),
        ):
            values = ", ".join(map(str, data))
            expected = f"std::array<uint8_t, {len(data)}>{{{values}}}"
            yield f"static_assert({prefix}_{symbol}_BYTES == {expected});"


class WireContract(unittest.TestCase):
    def test_command_names_have_one_source(self):
        for field in ("tsAliases", "tsName"):
            with self.subTest(field=field):
                spec = json.loads(generator.SPEC_PATH.read_text(encoding="utf-8"))
                if field == "tsAliases":
                    spec[field] = {"REBOOT": "SYSTEM_REBOOT"}
                else:
                    spec["commands"][0][field] = "OTHER_NAME"
                with self.assertRaisesRegex(generator.SpecError, field):
                    generator.ProtocolSpec.from_dict(spec)

    @unittest.skipUnless(shutil.which("c++"), "C++ compiler unavailable")
    def test_generated_arduino_headers(self):
        spec = json.loads(generator.SPEC_PATH.read_text(encoding="utf-8"))
        for target in ("core", "bridge"):
            with self.subTest(target=target), tempfile.TemporaryDirectory() as directory:
                root = Path(directory)
                files = generator.render_consumer_files(generator.load_spec(), target)
                # The host only needs the public array shape to check literal bytes.
                # The firmware builds separately cover the AVR ETL implementation.
                generator.write_text_if_changed(
                    root / "src/internal/etl_array.hpp",
                    "#include <array>\nnamespace etl { using std::array; }",
                )
                lines = []
                for name, text in files.items():
                    if name.endswith(".hpp"):
                        generator.write_text_if_changed(root / name, text)
                        lines.append(f'#include "{name}"')
                payloads = next(text for name, text in files.items() if name.endswith("payloads.hpp"))
                lines.extend(cpp_contract(spec, target, payloads))
                # C++20 gives the host a constexpr comparison for std::array.
                subprocess.run(
                    ["c++", "-std=c++20", "-fsyntax-only", "-x", "c++", "-"],
                    cwd=root, input="\n".join(lines), text=True, check=True,
                )

    def test_core_manifest_matches_both_wire_encodings(self):
        files = generator.render_consumer_files(generator.load_spec(), "core")
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "protocol_manifest.py"
            path.write_text(files["tools/lsh_static_config/protocol_manifest.py"])
            wire = runpy.run_path(str(path))
        self.assertEqual(wire["WIRE_PROTOCOL_MAJOR"], 3)
        self.assertEqual([wire[k] for k in ("DEVICE_DETAILS", "ACTUATORS_STATE", "PING")], [1, 2, 5])
        keys = ("END", "ESCAPE", "ESCAPED_END", "ESCAPED_ESCAPE")
        self.assertEqual(bytes(wire["MSGPACK_FRAME_" + key] for key in keys), b"\xc0\xdb\xdc\xdd")

    @unittest.skipUnless(shutil.which("c++"), "C++ compiler unavailable")
    def test_uart_recovery_traces(self):
        shared = Path(__file__).resolve().parents[1] / "shared"
        traces = json.loads((shared / "lsh_protocol_golden_payloads.json").read_text())["uartRecovery"]
        with tempfile.TemporaryDirectory() as directory:
            binary = Path(directory) / "uart"
            subprocess.run(
                ["c++", "-std=c++17", "-I", str(shared), "-o", str(binary),
                 str(Path(__file__).with_name("uart.cpp"))],
                check=True,
            )
            def receive(stream):
                return subprocess.run(
                    [str(binary)], input=stream, capture_output=True, check=True,
                ).stdout

            for name, trace in traces.items():
                with self.subTest(name=name):
                    stream = bytes.fromhex(trace["uart"])
                    events = trace["events"].encode("ascii")
                    self.assertEqual(receive(stream), events + bytes.fromhex(trace["recovered"]))
                    self.assertEqual(receive(stream[:-1]), events[:-1])
            # Each complete frame is delivered exactly once before the next one.
            self.assertEqual(receive(bytes.fromhex("c001c0c002c0")), b"..F\x01..F\x02")

    def test_golden_payloads_and_wire_vectors(self):
        shared = Path(__file__).resolve().parents[1] / "shared"
        golden = json.loads((shared / "lsh_protocol_golden_payloads.json").read_text())
        schema = json.loads((shared / "lsh_protocol.schema.json").read_text())
        validator = validator_for(schema)
        validator.check_schema(schema)
        validate = validator(schema).validate
        self.assertTrue(golden["uartRecovery"])
        for name, trace in golden["uartRecovery"].items():
            with self.subTest(recovery=name):
                self.assertEqual(len(bytes.fromhex(trace["uart"])), len(trace["events"]))
                self.assertRegex(trace["events"], r"^[.D]*F$")
                self.assertIn(len(bytes.fromhex(trace["recovered"])), (1, 2))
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
                self.assertEqual(bytes.fromhex(vector["uart"]), uart_frame(raw))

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
