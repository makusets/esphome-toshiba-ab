"""Generate R410A read actions and diagnostics without contacting a device."""
from pathlib import Path
import subprocess
import sys
import tempfile

import yaml

root = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory(prefix="estia-service-") as temp:
    temp = Path(temp)
    build = temp / "build"
    config = {
        "esphome": {"name": "estia-service-test", "build_path": str(build)},
        "host": {}, "logger": {"baud_rate": 0},
        "external_components": [{"source": {"type": "local", "path": str(root / "components")}}],
        "uart": {"port": "/dev/null", "baud_rate": 2400, "parity": "NONE"},
        "climate": [{"platform": "toshiba_ab", "id": "estia", "name": "DHW", "frame_format": "estia",
                     "manual_sensor_query": {
                         key: {"name": f"Manual {key}", "id": f"manual_{key}"}
                         for key in ("value", "type", "code", "returned_code", "status", "raw")}}],
        "script": [
            {"id": "read_sm", "then": [{"toshiba_ab.query_sensor": {"id": "estia", "address": 0x61}}]},
            {"id": "read_fc", "then": [{"toshiba_ab.query_fc": {"id": "estia", "address": 0x1A}}]},
        ],
    }
    path = temp / "case.yaml"
    def generate():
        path.write_text(yaml.safe_dump(config))
        subprocess.run([sys.executable, "-m", "esphome", "compile", "--only-generate", str(path)], check=True)
        return (build / "src/main.cpp").read_text()
    source = generate()
    for key in ("type", "code", "returned_code", "status", "raw"):
        assert f"set_manual_sensor_query_{key}_text_sensor(manual_{key})" in source
    assert "set_manual_sensor_query_value_sensor(manual_value)" in source
    assert "ToshibaAbQuerySensorAction" in source and "ToshibaAbQueryFcAction" in source
    assert "set_address(" in source
    del config["climate"][0]["manual_sensor_query"]
    assert "manual_value" not in generate()  # No new default entities.
    for framing in ("a0", "normal", "tu2c", "auto"):
        config["climate"][0].update(frame_format=framing, manual_sensor_query={"status": {"name": "Status"}})
        path.write_text(yaml.safe_dump(config))
        result = subprocess.run([sys.executable, "-m", "esphome", "config", str(path)],
                                capture_output=True, text=True)
        assert result.returncode != 0
        assert "manual_sensor_query requires frame_format: estia" in result.stdout + result.stderr
    config["climate"][0]["frame_format"] = "estia"
    for invalid in (-1, 256):
        config["script"][0]["then"][0]["toshiba_ab.query_sensor"]["address"] = invalid
        path.write_text(yaml.safe_dump(config))
        result = subprocess.run([sys.executable, "-m", "esphome", "config", str(path)],
                                capture_output=True, text=True)
        assert result.returncode != 0
print("R410A service-read configuration checks passed")
