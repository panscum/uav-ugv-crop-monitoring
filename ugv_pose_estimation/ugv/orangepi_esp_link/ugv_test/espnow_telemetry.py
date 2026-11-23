"""Desktop telemetry shared by the sole serial owner and read-only viewers."""
import json
import os
from pathlib import Path
import time

LATEST = Path(__file__).resolve().parents[1] / 'results/espnow-latest.json'


def publish(row):
    snapshot = dict(received_unix=time.time(), radio=row.get('radio'), pose=row.get('pose'), active=row.get('active'))
    temp = LATEST.with_suffix(f'.{os.getpid()}.tmp')
    try:
        LATEST.parent.mkdir(parents=True, exist_ok=True)
        temp.write_text(json.dumps(snapshot, allow_nan=False))
        os.replace(temp, LATEST)
    except (OSError, ValueError):
        # Display failures must not interfere with actuator acknowledgements.
        pass
