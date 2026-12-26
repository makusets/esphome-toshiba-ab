"""Generate real ESPHome configurations to verify the HM monitor options."""
from pathlib import Path
import re
import subprocess
import sys
import tempfile

import yaml

root = Path(__file__).resolve().parents[1]
work = root / "work"
work.mkdir(exist_ok=True)


def generate(temp, index, climate, extra=None):
    build = temp / f"build-{index}"
    config = {
        "esphome": {"name": "monitor-config-test", "build_path": str(build)},
        "host": {}, "logger": {"baud_rate": 0},
        "external_components": [{"source": {"type": "local", "path": str(root / "components")}}],
        "uart": {"port": "/dev/null", "baud_rate": 2400, "parity": "EVEN"},
        "climate": [{"platform": "toshiba_ab", "name": "AC", **climate}],
        **(extra or {}),
    }
    path = temp / f"case-{index}.yaml"
    path.write_text(yaml.safe_dump(config))
    subprocess.run([sys.executable, "-m", "esphome", "compile", "--only-generate", str(path)], check=True)
    return (build / "src/main.cpp").read_text()


with tempfile.TemporaryDirectory(prefix="monitor-config-", dir=work) as temp:
    temp = Path(temp)
    # Upstream-compatible defaults: legacy unit, no code table, no restore
    # (no setter calls). Each non-default value is passed through.
    source = generate(temp, 0, {"frame_format": "hm"})
    for setter in ("set_monitor_temperature_unit", "set_monitor_code_table_vrf",
                   "set_restore_power_after_setting_mode"):
        assert setter not in source, setter
    source = generate(temp, 1, {"frame_format": "hm", "monitor_temperature_unit": "celsius"})
    assert "set_monitor_temperature_unit(2)" in source
    source = generate(temp, 9, {"frame_format": "hm", "monitor_temperature_unit": "fahrenheit",
                                "monitor_code_table": "vrf_u_series", "restore_power_after_setting_mode": True})
    assert "set_monitor_temperature_unit(1)" in source
    assert "set_monitor_code_table_vrf(true)" in source
    assert "set_restore_power_after_setting_mode(true)" in source
    # scale: a name gives its MonitorScale and the factor other formats use; a
    # number stays a plain factor; omitted is AUTO with factor 1.0.
    def item(address, **extra):
        return {"address": address, "interval": "1min", "sensor": {"name": f"S{address}"}, **extra}

    source = generate(temp, 2, {"frame_format": "hm", "sensors": [
        item(0x19), item(0x10, scale="div10"), item(0x08, scale="MUL10"), item(0xB6, scale="mul100"),
        item(0x03, scale="temperature"), item(0x0E, scale="raw"), item(0x6A, scale=0.1),
    ]})
    calls = re.findall(r"add_polled_sensor\((\d+), ([\d.e+-]+)f?, uint32_t\((\d+)\), \w+, (\d+)\)", source)
    assert [(int(a), float(f), int(m)) for a, f, _, m in calls] == [
        (0x19, 1.0, 0), (0x10, 0.1, 3), (0x08, 10.0, 4), (0xB6, 100.0, 5),
        (0x03, 1.0, 2), (0x0E, 1.0, 1), (0x6A, 0.1, 0),
    ], calls
    # setting_mode binary sensor and a non-default settle time.
    source = generate(temp, 3, {"frame_format": "hm", "setting_mode": {"name": "Setting Mode"},
                                "setting_mode_settle_time": "90s"})
    assert "set_setting_mode_binary_sensor(" in source
    assert "set_setting_mode_settle_time(90000)" in source
    source = generate(temp, 4, {"frame_format": "hm"})
    assert "set_setting_mode" not in source
    # The session guard is on only with one of the options that need it.
    for index, options in enumerate(({"setting_mode": {"name": "S"}}, {"restore_power_after_setting_mode": True},
                                     {"restore_power_switch": "R"}, {"setting_mode_hint": "hint"}), 50):
        source = generate(temp, index, {"frame_format": "hm", **options},
                          {"binary_sensor": [{"platform": "template", "id": "hint"}]})
        assert source.count("set_setting_mode_guard(true)") == 1, options
    source = generate(temp, 54, {"frame_format": "hm", "restore_power_after_setting_mode": False,
                                 "setting_mode_settle_time": "90s"})
    assert "set_setting_mode_guard" not in source
    # intake_air_valid_range: default 0-45 emits nothing; a custom range is
    # passed through. valid_range on a sensors: entry, open ends as NAN.
    source = generate(temp, 5, {"frame_format": "hm", "intake_air_valid_range": {"min": 5, "max": 40},
                                "sensors": [item(0x05, valid_range={"min": 0, "max": 120}),
                                            item(0x03, valid_range={"max": 90}), item(0x12)]})
    assert "set_intake_air_valid_range(5.0f, 40.0f)" in source, source
    assert "set_last_polled_sensor_valid_range(0.0f, 120.0f)" in source
    assert "set_last_polled_sensor_valid_range(NAN, 90.0f)" in source
    assert source.count("set_last_polled_sensor_valid_range") == 2
    assert "set_intake_air_valid_range" not in generate(temp, 6, {"frame_format": "hm"})
    # Power restore: defaults emit nothing; options and the hint are passed
    # through, and the hint turns on the binary sensor filter support.
    source = generate(temp, 7, {"frame_format": "hm"})
    for setter in ("set_restore_power_after_setting_mode", "set_uncommanded_off_window", "set_restore_power_switch",
                   "set_setting_mode_hint"):
        assert setter not in source, setter
    source = generate(temp, 8, {"frame_format": "hm", "restore_power_after_setting_mode": True,
                                "uncommanded_off_window": "5min", "restore_power_switch": "Restore Power",
                                "setting_mode_hint": "hint", "setting_mode_hint_status": "provider"},
                      {"binary_sensor": [{"platform": "template", "id": "hint"},
                                         {"platform": "template", "id": "provider"}]})
    assert "set_restore_power_after_setting_mode(true)" in source
    assert "set_uncommanded_off_window(300000)" in source
    assert "set_restore_power_switch(" in source
    assert "RESTORE_DEFAULT_ON" in source
    assert "set_setting_mode_hint(hint)" in source and "set_setting_mode_hint_status(provider)" in source
    defines = (temp / "build-8/src/esphome/core/defines.h").read_text()
    assert "#define USE_BINARY_SENSOR_FILTER" in defines
    # monitor_scan: absent means no define, no setters and no buttons; defaults emit
    # only the progress sensor and the two buttons; non-default range and timing
    # are passed through.
    source = generate(temp, 10, {"frame_format": "hm"})
    assert "set_monitor_scan" not in source and "ToshibaAbMonitorScanButton" not in source
    assert "USE_TOSHIBA_AB_MONITOR_SCAN" not in (temp / "build-10/src/esphome/core/defines.h").read_text()
    source = generate(temp, 11, {"frame_format": "hm", "monitor_scan": {
        "button": "Scan", "stop_button": "Stop Scan", "progress": "Scan Progress"}})
    assert source.count("ToshibaAbMonitorScanButton(") == 2 and "set_monitor_scan_progress(" in source
    assert "set_monitor_scan_range" not in source and "set_monitor_scan_timing" not in source
    assert "#define USE_TOSHIBA_AB_MONITOR_SCAN" in (temp / "build-11/src/esphome/core/defines.h").read_text()
    source = generate(temp, 12, {"frame_format": "hm", "monitor_scan": {
        "button": {"name": "Scan"}, "first_code": 0x10, "last_code": 0x7F, "reply_timeout": "8s", "spacing": "3s"}})
    assert source.count("ToshibaAbMonitorScanButton(") == 1 and "set_monitor_scan_progress" not in source
    assert "set_monitor_scan_range" not in generate(temp, 17, {"frame_format": "hm", "monitor_scan": {"button": "Scan"}})
    assert "set_monitor_scan_range(0x00, 0xFF)" in generate(
        temp, 18, {"frame_format": "hm", "monitor_scan": {"button": "Scan", "last_code": 0xFF}})
    assert "set_monitor_scan_range(0x10, 0x7F)" in source and "set_monitor_scan_timing(8000, 3000)" in source
    # Invalid: spacing under the 1 s monitor spacing, first_code above last_code, no button.
    for bad in ({"button": "Scan", "spacing": "500ms"}, {"button": "Scan", "first_code": 0x20, "last_code": 0x10},
                {"button": "Scan", "reply_timeout": "0.5s"}, {"progress": "P"}):
        try:
            generate(temp, 13, {"frame_format": "hm", "monitor_scan": bad})
        except subprocess.CalledProcessError:
            continue
        raise AssertionError(f"monitor_scan accepted {bad}")
    # quiet_time and max_pause: absent means no define and no setter; given, each
    # is passed through and builds only its own code.
    for index, options, ms, define in ((11, {}, None, None),
                                       (14, {"quiet_time": "250ms"}, "set_monitor_scan_quiet_time(250)", "SCAN_QUIET"),
                                       (15, {"max_pause": "100s"}, "set_monitor_scan_max_pause(100000)", "SCAN_PAUSE")):
        source = generate(temp, index, {"frame_format": "hm", "monitor_scan": {"button": "Scan", **options}})
        defines = (temp / f"build-{index}/src/esphome/core/defines.h").read_text()
        for name in ("SCAN_QUIET", "SCAN_PAUSE"):
            assert (f"#define USE_TOSHIBA_AB_{name}" in defines) == (name == define), (options, name)
        assert ms is None or ms in source
        assert ms is not None or ("set_monitor_scan_quiet" not in source and "set_monitor_scan_max" not in source)
    for bad in ({"quiet_time": "200ms"}, {"quiet_time": "600ms"}, {"max_pause": "59s"}, {"max_pause": "121s"}):
        try:
            generate(temp, 16, {"frame_format": "hm", "monitor_scan": {"button": "Scan", **bad}})
        except subprocess.CalledProcessError:
            continue
        raise AssertionError(f"monitor_scan accepted {bad}")
    # memory_scan: off unless asked for; it turns the setting guard on.
    for index, options, built in ((60, {}, False), (61, {"memory_scan": False}, False), (62, {"memory_scan": True}, True)):
        source = generate(temp, index, {"frame_format": "hm", "monitor_scan": {"button": "Scan", **options}})
        defines = (temp / f"build-{index}/src/esphome/core/defines.h").read_text()
        assert ("#define USE_TOSHIBA_AB_MEMORY_SCAN" in defines) == built, options
        assert ("set_setting_mode_guard(true)" in source) == built, options
    # functions: absent emits nothing (no define, no setters); present builds
    # the switches, the resend interval and the percentage sensor.
    source = generate(temp, 20, {"frame_format": "hm"})
    assert "set_function_switch" not in source and "set_energy_saving_percent" not in source
    assert "USE_TOSHIBA_AB_FUNCTIONS" not in (temp / "build-20/src/esphome/core/defines.h").read_text()
    source = generate(temp, 21, {"frame_format": "hm", "functions": {
        "night_operation": {"name": "Night", "resend_interval": "5min"},
        "energy_saving": "Saving", "soft_cooling": {"name": "Soft"},
        "energy_saving_percent": {"name": "Percent"}}})
    assert "USE_TOSHIBA_AB_FUNCTIONS" in (temp / "build-21/src/esphome/core/defines.h").read_text()
    assert source.count("set_function_switch(") == 3
    assert "set_function_switch(0," in source and "set_function_switch(1," in source and "set_function_switch(2," in source
    assert "set_night_operation_resend_interval(300000)" in source
    assert "set_energy_saving_percent_sensor(" in source
    # One switch only; no resend interval unless asked.
    source = generate(temp, 22, {"frame_format": "normal", "functions": {"soft_cooling": "Soft"}})
    assert source.count("set_function_switch(") == 1 and "set_night_operation_resend_interval" not in source
    # Only Normal and HM buses.
    for fmt in ("a0", "estia", "tu2c"):
        try:
            generate(temp, 23, {"frame_format": fmt, "functions": {"soft_cooling": "Soft"}})
        except subprocess.CalledProcessError:
            continue
        raise AssertionError(f"functions accepted on {fmt}")
    # Monitor code 0xFF clears the outdoor unit's check code: not a sensor on HM.
    try:
        generate(temp, 24, {"frame_format": "hm", "sensors": [item(0xFF)]})
    except subprocess.CalledProcessError:
        pass
    else:
        raise AssertionError("sensors: 0xFF accepted on hm")
    generate(temp, 25, {"frame_format": "normal", "sensors": [item(0xFF)]})  # other formats unchanged
    generate(temp, 26, {"frame_format": "hm", "sensors": [item(0xFE)]})
    # Setpoint limits: absent emits nothing; °F values are converted; a range
    # that is backwards is an error; limits outside visual only warn.
    source = generate(temp, 30, {"frame_format": "hm"})
    assert "set_setpoint_limits(" not in source and "set_enforce_setpoint" not in source
    assert "USE_TOSHIBA_AB_SETPOINT_LIMITS" not in (temp / "build-30/src/esphome/core/defines.h").read_text()
    source = generate(temp, 31, {"frame_format": "hm", "cool_min_temperature": "64°F", "heat_max_temperature": "78°F"})
    assert "set_setpoint_limits(17.77" in source and "NAN, 25.55" in source, source
    assert "USE_TOSHIBA_AB_SETPOINT_LIMITS" in (temp / "build-31/src/esphome/core/defines.h").read_text()
    assert "set_enforce_setpoint_limits_on_status" not in source
    source = generate(temp, 32, {"frame_format": "tu2c", "heat_min_temperature": 16, "enforce_setpoint_limits_on_status": True})
    assert "set_enforce_setpoint_limits_on_status(true)" in source

    def attempt(index, climate):
        config = {
            "esphome": {"name": "monitor-config-test", "build_path": str(temp / f"build-{index}")},
            "host": {}, "logger": {"baud_rate": 0},
            "external_components": [{"source": {"type": "local", "path": str(root / "components")}}],
            "uart": {"port": "/dev/null", "baud_rate": 2400, "parity": "EVEN"},
            "climate": [{"platform": "toshiba_ab", "name": "AC", **climate}],
        }
        path = temp / f"case-{index}.yaml"
        path.write_text(yaml.safe_dump(config))
        return subprocess.run([sys.executable, "-m", "esphome", "compile", "--only-generate", str(path)],
                              capture_output=True, text=True)

    for index, bad in ((33, {"cool_min_temperature": 25, "cool_max_temperature": 20}),
                       (34, {"heat_min_temperature": 25, "heat_max_temperature": 20}),
                       (35, {"enforce_setpoint_limits_on_status": True})):
        result = attempt(index, {"frame_format": "hm", **bad})
        assert result.returncode != 0, bad
    result = attempt(36, {"frame_format": "hm", "cool_min_temperature": 18, "heat_max_temperature": 28})
    assert result.returncode == 0 and "outside visual" not in result.stdout + result.stderr
    result = attempt(37, {"frame_format": "hm", "heat_min_temperature": 5, "heat_max_temperature": 35})
    output = result.stdout + result.stderr
    assert result.returncode == 0 and output.count("outside visual") == 2, output
    result = attempt(38, {"frame_format": "hm", "cool_min_temperature": 18,
                          "visual": {"min_temperature": 20, "max_temperature": 30}})
    assert result.returncode == 0 and "cool_min_temperature" in result.stdout + result.stderr
print("Monitor configuration checks passed")
