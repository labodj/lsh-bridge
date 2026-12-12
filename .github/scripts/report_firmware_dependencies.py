"""Check the client PlatformIO selected after resolving transitive dependencies."""

import json
import re
import sys
from pathlib import Path

libdeps = Path(sys.argv[1])
bridge = json.loads(Path("library.json").read_text(encoding="utf-8"))
packages = [json.loads(path.read_text(encoding="utf-8")) for path in libdeps.glob("*/.piopm")]
homie, = [pkg for pkg in packages if pkg["name"] == "homie-v5"]
client, = [pkg for pkg in packages if pkg["name"] == "espMqttClient"]
pin = next(dep["version"] for dep in bridge["dependencies"] if dep["name"] == client["name"])
url = client["spec"]["uri"]
commit = re.search(r"/([0-9a-f]{40})\.zip$", pin)
if not commit or url != pin:
    raise SystemExit(f"Resolved espMqttClient {url!r}, expected the pinned archive {pin!r}")
print(f"- lsh-bridge {bridge['version']}, homie-v5 {homie['version']}")
print(f"- espMqttClient {client['version']} at {commit[1]} ({url})")
