"""Run the test suite and record the real pass count in results/tests.json."""
import os
import re
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from scripts.common import ROOT, write_json


def main() -> None:
    run = subprocess.run([sys.executable, "-m", "pytest", "-q"], cwd=ROOT, capture_output=True, text=True)
    summary = run.stdout.strip().splitlines()[-1]
    counts = {name: int(n) for n, name in re.findall(r"(\d+) (passed|failed|error|skipped)", summary)}
    write_json("tests.json", {"passed": counts.get("passed", 0), "failed": counts.get("failed", 0),
                              "errors": counts.get("error", 0), "skipped": counts.get("skipped", 0)})
    print(summary)
    sys.exit(run.returncode)


if __name__ == "__main__":
    main()
