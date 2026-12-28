"""Compile and run the regression checks against an ESPHome generated host tree."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import argparse
import os
import subprocess
import sys
import tempfile

parser = argparse.ArgumentParser()
parser.add_argument("generated_src", type=Path, help="Generated host build's src directory")
args = parser.parse_args()
root = args.generated_src.resolve()
tests = Path(__file__).resolve().parent
sources = [p for p in root.rglob("*.cpp")
           if p != root / "main.cpp" and p != root / "esphome/components/host/core.cpp"]
sources.append(tests / "test_estia_telemetry.cpp")
flags = ["g++", "-std=c++20", "-DUSE_HOST", "-DESPHOME_LOG_LEVEL=0",
         "-include", str(tests / "host_gpio.h"), "-I" + str(root),
         "-fno-access-control", "-DTOSHIBA_AB_SCAN_TEST_CLOCK", "-ffunction-sections", "-fdata-sections", "-pthread"]
with tempfile.TemporaryDirectory(prefix="estia-tests-") as temp:
    def compile_source(item):
        index, source = item
        obj = str(Path(temp) / f"{index}.o")
        subprocess.run(flags + ["-c", str(source), "-o", obj], check=True)
        return obj

    with ThreadPoolExecutor(max_workers=4) as pool:
        objects = list(pool.map(compile_source, enumerate(sources)))
    binary = str(Path(temp) / "test_estia_telemetry")
    subprocess.run(["g++", "-pthread", "-Wl,--gc-sections", "-Wl,--wrap=_ZN7esphome6millisEv", "-Wl,--wrap=_ZN7esphome13random_uint32Ev",
                    "-Wl,--wrap=_ZN7esphome9millis_64Ev",
                    *objects, "-o", binary], check=True)
    scan_log = Path(temp) / "monitor_scan.log"
    subprocess.run([binary], check=True,
                   env={**os.environ, "ESPHOME_PREFDIR": str(Path(temp) / "prefs"), "SCAN_LOG_OUT": str(scan_log)})
    # The scan log the test captured must parse with tools/parse_monitor_scan.py.
    subprocess.run([sys.executable, "-I", str(tests / "test_monitor_scan_parser.py"), "--log", str(scan_log)],
                   check=True)
