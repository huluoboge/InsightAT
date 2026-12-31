"""Run with PYTHONPATH=scripts on a synchronized stereo work directory."""
import argparse
import json
import time

from pathlib import Path
from rig_timing import estimate, measurements

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("work", type=Path)
args = parser.parse_args()
for timing in (None, (3, 10, -20), (-5, -20, 10), (1, 5, 5), (10, 30, -30)):
    start = time.monotonic()
    slots, period, data = measurements(args.work, injection=timing)
    result = estimate(*data, period, ["auto"]*3)
    print(json.dumps(dict(injection=timing, seconds=time.monotonic()-start, **result)), flush=True)
