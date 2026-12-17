"""Shared helpers for the scripts: results folder, JSON output and machine details."""
import json
import os
import platform
import subprocess

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RESULTS = os.path.join(ROOT, "results")


def machine() -> dict:
    """CPU model, core count and Python version, so timings can be read in context."""
    cpu = platform.processor() or platform.machine()
    if platform.system() == "Darwin":
        cpu = subprocess.run(["sysctl", "-n", "machdep.cpu.brand_string"],
                             capture_output=True, text=True, check=False).stdout.strip() or cpu
    elif os.path.exists("/proc/cpuinfo"):
        with open("/proc/cpuinfo") as fh:
            cpu = next((line.split(":", 1)[1].strip() for line in fh if line.startswith("model name")), cpu)
    return {"cpu": cpu, "cores": os.cpu_count(), "python": platform.python_version()}


def write_json(name: str, data: dict) -> None:
    os.makedirs(RESULTS, exist_ok=True)
    with open(os.path.join(RESULTS, name), "w") as fh:
        json.dump(data | {"machine": machine()}, fh, indent=2)
        fh.write("\n")


def read_json(name: str) -> dict:
    with open(os.path.join(RESULTS, name)) as fh:
        return json.load(fh)
