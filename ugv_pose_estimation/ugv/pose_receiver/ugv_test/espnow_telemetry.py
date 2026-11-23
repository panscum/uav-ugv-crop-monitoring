"""Desktop telemetry shared by the sole serial owner and read-only viewers."""
import json
import os
from pathlib import Path
import time

LATEST = Path(__file__).resolve().parents[1] / 'results/espnow-latest.json'


def publish(row):
    snapshot = dict(received_unix=time.time(), radio=row.get('radio'), pose=row.get('pose'), active=row.get('active'), device=row.get('device'))
    temp = LATEST.with_suffix(f'.{os.getpid()}.tmp')
    try:
        LATEST.parent.mkdir(parents=True, exist_ok=True)
        temp.write_text(json.dumps(snapshot, allow_nan=False))
        os.replace(temp, LATEST)
    except (OSError, ValueError):
        # Display failures must not interfere with actuator acknowledgements.
        pass


def describe_device(port, baudrate):
    info = dict(serial_port=str(port), resolved_port=os.path.realpath(port), baudrate=baudrate)
    try:
        from serial.tools import list_ports
        for device in list_ports.comports():
            if os.path.realpath(device.device) == info['resolved_port']:
                info.update(description=device.description, usb_serial_number=device.serial_number,
                            vid=device.vid, pid=device.pid, manufacturer=device.manufacturer)
                break
    except (ImportError, OSError):
        pass
    return info
