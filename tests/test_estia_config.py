"""Generate real ESPHome configurations to verify zone defaults and overrides."""
from pathlib import Path
import re
import subprocess
import sys
import tempfile

import yaml

root = Path(__file__).resolve().parents[1]
work = root / "work"
work.mkdir(exist_ok=True)
cases = [
    ({}, [(20, 65)]),
    ({"zone1_climate": False}, []),
    ({"zone2_climate": True}, [(20, 40), (20, 65)]),
    ({"zone1_climate": False, "zone2_climate": True}, [(20, 40)]),
    ({"zone2_climate": {"visual": {"min_temperature": 7, "max_temperature": 65}},
      "zone1_climate": {"name": "Custom Zone 1", "visual": {"min_temperature": 18, "max_temperature": 45}}},
     [(7, 65), (18, 45)]),
    ({"zone1_climate": {"supports_cool": False, "supports_auto": False}}, [(20, 65)]),
    ({"zone2_climate": {"supports_cool": False, "supports_auto": False}}, [(20, 40), (20, 65)]),
    ({"zone1_climate": {"supports_heat": False}}, [(20, 65)]),
    ({"zone2_climate": {"supports_heat": False, "supports_cool": False, "supports_auto": False}},
     [(20, 40), (20, 65)]),
]
with tempfile.TemporaryDirectory(prefix="estia-config-", dir=work) as temp:
    temp = Path(temp)
    for index, (zones, expected) in enumerate(cases):
        build = temp / f"build-{index}"
        config = {
            "esphome": {"name": "estia-config-test", "build_path": str(build)},
            "host": {}, "logger": {"baud_rate": 0},
            "external_components": [{"source": {"type": "local", "path": str(root / "components")}}],
            "uart": {"port": "/dev/null", "baud_rate": 2400, "parity": "EVEN"},
            "climate": [{"platform": "toshiba_ab", "name": "DHW", "frame_format": "a0", **zones}],
        }
        path = temp / f"case-{index}.yaml"
        path.write_text(yaml.safe_dump(config))
        subprocess.run([sys.executable, "-m", "esphome", "compile", "--only-generate", str(path)], check=True)
        source = (build / "src/main.cpp").read_text()
        for option in ("supports_heat", "supports_cool", "supports_auto"):
            configured = [zones.get(name, name == "zone1_climate")
                          for name in ("zone2_climate", "zone1_climate")]
            enabled = [value.get(option, True) if isinstance(value, dict) else True
                       for value in configured if value is not False]
            assert source.count(f"set_{option}(true)") == enabled.count(True), option
            assert source.count(f"set_{option}(false)") == enabled.count(False), option
        values = {}
        for entity, bound, value in re.findall(
            r"(\w+)->set_visual_(min|max)_temperature_override\(([\d.]+)f?\);", source
        ):
            if "estiazoneclimate" in entity:
                values.setdefault(entity, {})[bound] = float(value)
        assert [(v["min"], v["max"]) for v in values.values()] == expected, values
    indicators = (
        "waterpump_active", "heating_cooling_compressor_active", "heating_resistor_active",
        "dhw_compressor_active", "dhw_resistor_active", "heating_external_booster_active",
        "test_mode_active",
    )
    config["climate"] = [{
        "platform": "toshiba_ab", "name": "DHW", "frame_format": "estia",
        **{option: {"name": option} for option in indicators},
        "dhw_boost": {"name": "DHW Boost", "id": "dhw_boost_switch"},
        "antibacteria": {"name": "Antibacteria", "id": "antibacteria_switch"},
        "frost_protection": {"name": "Frost Protection", "id": "frost_protection_switch"},
        "night_setback": {"name": "Night Setback", "id": "night_setback_switch"},
        "silent_mode": {"name": "Silent Mode", "id": "silent_mode_switch"},
    }]
    path = temp / "activity.yaml"
    path.write_text(yaml.safe_dump(config))
    subprocess.run([sys.executable, "-m", "esphome", "compile", "--only-generate", str(path)], check=True)
    source = (build / "src/main.cpp").read_text()
    for option in indicators:
        assert f"set_{option}_binary_sensor(" in source, option
    for option in ("dhw_boost", "antibacteria", "frost_protection", "night_setback", "silent_mode"):
        assert f"set_{option}_switch({option}_switch)" in source, option

    for framing in ("a0", "normal", "auto"):
        config["climate"] = [{"platform": "toshiba_ab", "name": "DHW", "frame_format": framing,
                              "silent_mode": {"name": "Silent Mode"}}]
        path = temp / f"silent-{framing}.yaml"
        path.write_text(yaml.safe_dump(config))
        result = subprocess.run([sys.executable, "-m", "esphome", "compile", "--only-generate", str(path)],
                                capture_output=True, text=True)
        assert result.returncode != 0
        assert "silent_mode requires frame_format: estia" in result.stdout + result.stderr

    for legacy, canonical in (
        ("hotwater_pump_heating", "dhw_compressor_active"),
        ("hotwater_resistor_heating", "dhw_resistor_active"),
    ):
        config["climate"] = [{
            "platform": "toshiba_ab", "name": "DHW", "frame_format": "estia",
            legacy: {"name": "Existing DHW Indicator", "id": "existing_dhw_indicator"},
        }]
        path = temp / f"alias-{legacy}.yaml"
        path.write_text(yaml.safe_dump(config))
        subprocess.run([sys.executable, "-m", "esphome", "compile", "--only-generate", str(path)], check=True)
        source = (build / "src/main.cpp").read_text()
        assert f"set_{canonical}_binary_sensor(existing_dhw_indicator)" in source
        assert source.count(f"set_{canonical}_binary_sensor(") == 1
        config["climate"][0][canonical] = {"name": "Duplicate DHW Indicator"}
        path.write_text(yaml.safe_dump(config))
        result = subprocess.run([sys.executable, "-m", "esphome", "compile", "--only-generate", str(path)],
                                capture_output=True, text=True)
        assert result.returncode != 0
        assert legacy in result.stdout + result.stderr and canonical in result.stdout + result.stderr

    # R410A always creates both diagnostics without requiring YAML entries.
    for framing in ("estia", "a0", "estia_a0", "normal", "hm", "tu2c", "auto"):
        config["climate"] = [{"platform": "toshiba_ab", "name": "Fault defaults", "frame_format": framing}]
        path = temp / f"fault-defaults-{framing}.yaml"
        path.write_text(yaml.safe_dump(config))
        subprocess.run([sys.executable, "-m", "esphome", "compile", "--only-generate", str(path)], check=True)
        source = (build / "src/main.cpp").read_text()
        for option in ("fault_code_text_sensor", "fault_active_binary_sensor"):
            assert source.count(f"set_{option}(") == (1 if framing == "estia" else 0)
        if framing == "estia":
            assert '"Toshiba Fault Code"' in source and '"Toshiba Fault Active"' in source
        else:
            config["climate"][0]["fault_code"] = {"name": "Unsupported Fault"}
            path.write_text(yaml.safe_dump(config))
            result = subprocess.run([sys.executable, "-m", "esphome", "config", str(path)],
                                    capture_output=True, text=True)
            assert result.returncode != 0
            assert "fault_code and fault_active require frame_format: estia" in result.stdout + result.stderr
    config["climate"] = [{"platform": "toshiba_ab", "name": "Custom faults", "frame_format": "estia",
                          "fault_code": {"name": "Custom Fault Code", "id": "my_fault_code"},
                          "fault_active": {"name": "Custom Fault Status", "id": "my_fault_active"}}]
    path = temp / "fault-custom.yaml"
    path.write_text(yaml.safe_dump(config))
    subprocess.run([sys.executable, "-m", "esphome", "compile", "--only-generate", str(path)], check=True)
    source = (build / "src/main.cpp").read_text()
    assert "set_fault_code_text_sensor(my_fault_code)" in source
    assert "set_fault_active_binary_sensor(my_fault_active)" in source

    for framing in ["estia", "a0", "normal", "auto"]:
        config["climate"] = [{"platform": "toshiba_ab", "name": "DHW",
                              "frame_format": framing, "curve_shift": {"name": "Curve Shift"}}]
        path = temp / f"curve-{framing}.yaml"
        path.write_text(yaml.safe_dump(config))
        result = subprocess.run([sys.executable, "-m", "esphome", "compile", "--only-generate", str(path)],
                                capture_output=True, text=True)
        if framing == "estia":
            assert result.returncode == 0, result.stderr
            source = (build / "src/main.cpp").read_text()
            assert 'set_curve_shift_select(' in source
            assert '{"-5", "-4", "-3", "-2", "-1", "0", "1", "2", "3", "4", "5"}' in source
        else:
            assert result.returncode != 0
            assert "curve_shift requires frame_format: estia" in result.stdout + result.stderr
    for framing, explicit, expected in [
        ("tu2c", None, 5), ("u", None, 5), ("wrapped", None, 5),
        ("tu2c", 3, 3), ("tu2c", 5, 5), ("normal", None, 3),
        ("auto", None, 3), ("hm", None, 3), ("a0", None, 3), ("estia", None, 3),
        ("normal", 3, 3), ("normal", 5, None), ("auto", 5, None),
        ("hm", 5, None), ("a0", 5, None), ("estia", 5, None), ("tu2c", 4, None),
    ]:
        entity = {"platform": "toshiba_ab", "name": "Fan test", "frame_format": framing}
        if explicit is not None:
            entity["fan_levels"] = explicit
        config["climate"] = [entity]
        config["uart"]["parity"] = "NONE" if framing in ("tu2c", "u", "wrapped") else "EVEN"
        path = temp / "fan.yaml"
        path.write_text(yaml.safe_dump(config))
        result = subprocess.run([sys.executable, "-m", "esphome", "compile", "--only-generate", str(path)],
                                capture_output=True, text=True)
        if expected is None:
            assert result.returncode != 0, (framing, explicit)
            assert "fan_levels" in result.stdout + result.stderr
        else:
            assert result.returncode == 0, result.stderr
            source = (build / "src/main.cpp").read_text()
            assert f"set_fan_levels({expected})" in source, (framing, explicit)
    config["uart"]["parity"] = "EVEN"
    config["climate"] = [{"platform": "toshiba_ab", "name": "DHW", "id": "toshiba_estia",
                          "frame_format": "a0"}]
    config["number"] = [{
        "platform": "toshiba_ab",
        "toshiba_ab_id": "toshiba_estia",
        "name": "DN1A",
        "dn": "0x1A",
        "min_value": 37,
        "max_value": 65,
        "step": 1,
    }]
    path = temp / "dn-number.yaml"
    path.write_text(yaml.safe_dump(config))
    subprocess.run([sys.executable, "-m", "esphome", "compile", "--only-generate", str(path)], check=True)
    source = (build / "src/main.cpp").read_text()
    assert "ToshibaAbEstiaDnNumber" in source
    assert "set_dn_code(0x1A)" in source
    assert "set_update_interval(4294967295UL)" in source
    assert "traits.set_min_value(37.0f)" in source
    assert "traits.set_max_value(65.0f)" in source

    def expect_dn_number(dn, minimum, maximum, suffix=None, *, use_defaults=False):
        suffix = suffix or dn
        entity = config["number"][0]
        entity["dn"] = dn
        if use_defaults:
            entity.pop("min_value", None)
            entity.pop("max_value", None)
        else:
            entity.update({"min_value": minimum, "max_value": maximum})
        path = temp / f"dn-{suffix}.yaml"
        path.write_text(yaml.safe_dump(config))
        subprocess.run([sys.executable, "-m", "esphome", "compile", "--only-generate", str(path)], check=True)
        generated = (build / "src/main.cpp").read_text()
        assert f"set_dn_code({dn})" in generated, dn
        assert f"traits.set_min_value({float(minimum)}f)" in generated, dn
        assert f"traits.set_max_value({float(maximum)}f)" in generated, dn

    # Every supported writable code, including the signed 0x22 and 0x27.
    expect_dn_number("0x09", 40, 80, "0x09")
    expect_dn_number("0x1A", 37, 65, "0x1A")
    expect_dn_number("0x20", 20, 45, "0x20")
    expect_dn_number("0x21", 40, 65, "0x21")
    expect_dn_number("0x22", -40, 20, use_defaults=True)
    expect_dn_number("0x25", 0, 15, "0x25")
    expect_dn_number("0x27", -5, 5, "0x27")
    # A non-negative subset of a signed code is valid; decoding stays signed.
    expect_dn_number("0x22", 0, 20, "0x22-subset")
    expect_dn_number("0x27", 0, 5, "0x27-subset")

    def expect_dn_error(dn, minimum, maximum, message, suffix):
        config["number"][0].update({"dn": dn, "min_value": minimum, "max_value": maximum})
        path = temp / f"dn-invalid-{suffix}.yaml"
        path.write_text(yaml.safe_dump(config))
        result = subprocess.run([sys.executable, "-m", "esphome", "config", str(path)],
                                capture_output=True, text=True)
        assert result.returncode != 0, (dn, minimum, maximum)
        assert message in result.stdout + result.stderr, (dn, minimum, maximum, message)

    # Decimal 20 is DN 0x14, not DN 0x20. It is readable but not writable.
    expect_dn_error(20, 0, 255, "dn 0x014 is not a supported writable service code", "decimal20")
    expect_dn_error("0x14", 0, 255, "not a supported writable service code", "dn14")
    expect_dn_error("0x1A", -20, 65, "uses the unsigned range 37..65", "dn1a-signed")
    expect_dn_error("0x1A", 20, 65, "dn 0x01A values must stay within 37..65", "dn1a-min")
    expect_dn_error("0x1A", 37, 66, "dn 0x01A values must stay within 37..65", "dn1a-max")
    expect_dn_error("0x1A", 37, 54.5, "must be whole numbers", "dn1a-fraction")
    expect_dn_error("0x27", -6, 5, "dn 0x027 values must stay within -5..5", "dn27-min")
    expect_dn_error("0x25", 0, 20, "dn 0x025 values must stay within 0..15", "dn25-max")
    expect_dn_error("0x20", 20, 46, "dn 0x020 values must stay within 20..45", "dn20-max")
    expect_dn_error("0x21", 39, 65, "dn 0x021 values must stay within 40..65", "dn21-min")
    expect_dn_error("0x09", 39, 80, "dn 0x009 values must stay within 40..80", "dn09-min")
    for dn, message in (("0x6BC", "safety-critical"), ("0x1000", "12-bit code")):
        config["number"][0].update({"dn": dn, "min_value": 0, "max_value": 1})
        path = temp / f"dn-number-{dn}.yaml"
        path.write_text(yaml.safe_dump(config))
        result = subprocess.run([sys.executable, "-m", "esphome", "config", str(path)],
                                capture_output=True, text=True)
        assert result.returncode != 0
        assert message in result.stdout + result.stderr
    config["number"][0].update({"dn": "0x1A", "min_value": 65, "max_value": 37})
    path = temp / "dn-number-range.yaml"
    path.write_text(yaml.safe_dump(config))
    result = subprocess.run([sys.executable, "-m", "esphome", "config", str(path)],
                            capture_output=True, text=True)
    assert result.returncode != 0
    assert "max_value must be greater than min_value" in result.stdout + result.stderr

    # Native read/write actions, including templatable service arguments.
    config.pop("number", None)
    config["climate"] = [{"platform": "toshiba_ab", "name": "DHW", "id": "toshiba_estia",
                          "frame_format": "a0"}]
    config["text_sensor"] = [{"platform": "template", "name": "DN result", "id": "estia_dn_result"}]
    action_block = """
api:
  actions:
    - action: read_dn
      variables:
        code: int
      then:
        - toshiba_ab.read_dn:
            id: toshiba_estia
            code: !lambda 'return code;'
            result: estia_dn_result
    - action: write_dn
      variables:
        code: int
        value: int
      then:
        - toshiba_ab.write_dn:
            id: toshiba_estia
            code: !lambda 'return code;'
            value: !lambda 'return value;'
            result: estia_dn_result
"""
    path = temp / "dn-actions.yaml"
    path.write_text(yaml.safe_dump(config) + action_block)
    subprocess.run([sys.executable, "-m", "esphome", "compile", "--only-generate", str(path)], check=True)
    source = (build / "src/main.cpp").read_text()
    assert "ToshibaAbReadDnAction" in source
    assert "ToshibaAbWriteDnAction" in source
    assert "set_code(" in source
    assert "set_value(" in source
    assert "set_result_text_sensor(estia_dn_result)" in source

    # Static action codegen keeps decimal values decimal: 20 is 0x14, 65 is 0x41.
    config.pop("text_sensor", None)
    static_actions = """
api:
  actions:
    - action: read_dn
      variables:
        code: int
      then:
        - toshiba_ab.read_dn:
            id: toshiba_estia
            code: 0x20
    - action: write_dn
      variables:
        value: int
      then:
        - toshiba_ab.write_dn:
            id: toshiba_estia
            code: 65
            value: !lambda 'return value;'
"""
    path = temp / "dn-static-actions.yaml"
    path.write_text(yaml.safe_dump(config) + static_actions)
    subprocess.run([sys.executable, "-m", "esphome", "compile", "--only-generate", str(path)], check=True)
    source = (build / "src/main.cpp").read_text()
    assert "return 0x20;" in source
    assert "return 0x41;" in source

    # A non-templated action code must stay inside the 12-bit DN space.
    bad_action = """
api:
  actions:
    - action: read_dn
      variables:
        code: int
      then:
        - toshiba_ab.read_dn:
            id: toshiba_estia
            code: 0x1000
"""
    path = temp / "dn-bad-action.yaml"
    path.write_text(yaml.safe_dump(config) + bad_action)
    result = subprocess.run([sys.executable, "-m", "esphome", "config", str(path)],
                            capture_output=True, text=True)
    assert result.returncode != 0
    assert "12-bit DN code" in result.stdout + result.stderr
print("Estia configuration checks passed")
