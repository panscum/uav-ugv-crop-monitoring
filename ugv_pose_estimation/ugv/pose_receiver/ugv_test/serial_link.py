"""Exclusive USB serial transport. No Wi-Fi commands or automatic rearming."""
import json
import math
import time


class SerialLink:
    def __init__(self, port="/dev/ttyUSB0", baudrate=921600):
        import serial
        self.forward_cap_us, self.max_run_s = 1550, 10.0     # V4 limits until STATUS says otherwise
        self.session = None
        self.seq = 0
        self.request_id = 0
        self.buffer = bytearray()
        self.port = serial.Serial(port=None, baudrate=baudrate, timeout=.01,
                                  write_timeout=.08, exclusive=True)
        self.port.dtr = False
        self.port.rts = False
        self.port.port = port
        self.port.open()
        from ugv_test.espnow_telemetry import describe_device
        self.device_info = describe_device(port, baudrate)
        try:
            # USB serial open may reset some boards despite the requested line
            # states. Allow boot, then discard only the initial boot-ROM output.
            time.sleep(2)
            self.port.reset_input_buffer()
            self.port.write(b"\n")  # End any partial frame left by a prior client.
            status = self.status()
            self.forward_cap_us, self.max_run_s = self.validate_status(status)
            if status.get("active") is not False:
                raise RuntimeError("ESP already active; STOP required before a new test")
        except BaseException:
            self.port.close()
            raise

    @staticmethod
    def validate_status(status):
        """Check this is the car's ESP with known limits. Returns (forward_cap_us, max_run_s)."""
        required = dict(transport="usb_serial", stop_us=1500, centre_us=1700, watchdog_ms=250)
        if status.get("firmware") in ("UGV_SERIAL_V5", "UGV_SERIAL_V6"):
            limits = dict(forward_cap_us=1560, max_run_ms=300000)   # heavier car; row following
        elif status.get("firmware") == "UGV_SERIAL_V7":
            # two V7 builds exist: 1600 us (released) and 1650 us (changed in the field, 29 Nov 2026)
            cap = 1650 if status.get("forward_cap_us") == 1650 else 1600
            limits = dict(forward_cap_us=cap, max_run_ms=300000)
        elif status.get("firmware") == "UGV_SERIAL_V8":
            limits = dict(forward_cap_us=1650, max_run_ms=300000)   # straw
        elif status.get("firmware") in ("UGV_SERIAL_V1", "UGV_SERIAL_V2", "UGV_SERIAL_V3", "UGV_SERIAL_V4"):
            limits = dict(forward_cap_us=1550, max_run_ms=10000)
        else:
            limits = None
        if limits is None or any(status.get(k) != v for k, v in dict(required, **limits).items()):
            raise RuntimeError("Wrong USB firmware/limits or wrong serial device; use the ESP, not the IMU")
        return limits["forward_cap_us"], limits["max_run_ms"] / 1000

    @staticmethod
    def steer_max_us(status):
        """Highest steering pulse while driving that this firmware allows."""
        return 2000 if status.get("firmware") in ("UGV_SERIAL_V6", "UGV_SERIAL_V7", "UGV_SERIAL_V8") else 1900

    def exchange(self, verb, *arguments):
        self.request_id += 1
        rid = self.request_id
        line = f"{verb} {rid}" + "".join(f" {arg}" for arg in arguments) + "\n"
        data = line.encode("ascii")
        if len(data) > 160:
            raise ValueError("Command too long")
        if self.port.write(data) != len(data):
            raise RuntimeError("Incomplete serial command")
        malformed = 0
        deadline = time.monotonic()+.15
        while time.monotonic() < deadline:
            block = self.port.read(max(1, min(512, self.port.in_waiting)))
            self.buffer.extend(block)
            if len(self.buffer)>2048:
                raise RuntimeError("Oversized serial response")
            while b"\n" in self.buffer:
                raw, _, rest = self.buffer.partition(b"\n")
                self.buffer = bytearray(rest)
                try:
                    row = json.loads(raw)
                except (ValueError, UnicodeError):
                    malformed += 1
                    continue
                if not isinstance(row,dict) or row.get("id") != rid:
                    continue
                if row.get("ok") is not True:
                    raise RuntimeError("ESP rejected command: "+str(row.get("error", "unknown")))
                if "radio" in row:
                    from ugv_test.espnow_telemetry import publish
                    row['device'] = dict(getattr(self, 'device_info', {}), firmware=row.get('firmware'), receiver_mac=row.get('radio', {}).get('mac'))
                    publish(row)
                return row
        if malformed:
            raise TimeoutError(f"ESP sent {malformed} unreadable serial line(s) during {verb}; possible serial corruption at {getattr(self.port, 'baudrate', 'unknown')} baud. Upload the paced-output firmware; no automatic retry/rearm.")
        raise TimeoutError(f"No {verb} reply from {getattr(self.port, 'port', 'ESP')} at {getattr(self.port, 'baudrate', 'unknown')} baud. Check installed firmware, matching baud rate, USB cable and other serial programs. No automatic retry/rearm.")

    def status(self):
        return self.exchange("STATUS")

    def arm(self, duration, config=None):
        # checked before anything is sent; the limit comes from the board's last STATUS
        if not math.isfinite(duration) or not .1 <= duration <= getattr(self, "max_run_s", 10.0):
            raise ValueError(f"Duration must be 0.1..{getattr(self, 'max_run_s', 10.0):g} seconds")
        status = self.status()
        self.forward_cap_us, self.max_run_s = self.validate_status(status)
        minimum = (config or {}).get("drive_steering_min_us", 1670)
        maximum = (config or {}).get("drive_steering_max_us", 1730)
        if type(minimum) is not int or type(maximum) is not int or not 1400 <= minimum <= 1700 <= maximum <= self.steer_max_us(status):
            raise ValueError("Invalid drive steering bounds")
        if minimum < 1670 or maximum > 1730:
            if (status.get("firmware") not in ("UGV_SERIAL_V4", "UGV_SERIAL_V5", "UGV_SERIAL_V6", "UGV_SERIAL_V7", "UGV_SERIAL_V8") or
                    status.get("drive_steering_min_us") != 1400 or status.get("drive_steering_max_us") != self.steer_max_us(status)):
                raise RuntimeError("Upload UGV_SERIAL_V4 firmware for wider drive steering")
        self.drive_steering_bounds = minimum, maximum
        row = self.exchange("ARM",int(duration*1000))
        token = row.get("session", "")
        if len(token)!=32 or any(c not in "0123456789abcdef" for c in token):
            raise RuntimeError("Invalid ESP session")
        self.session, self.seq = token, 0

    def send(self, throttle, steer):
        cap = getattr(self, "forward_cap_us", 1550)
        if not self.session or type(throttle) is not int or not (throttle == 1500 or 1550 <= throttle <= cap) or type(steer) is not int or not getattr(self, "drive_steering_bounds", (1670, 1730))[0] <= steer <= getattr(self, "drive_steering_bounds", (1670, 1730))[1]:
            raise ValueError("Not armed or invalid actuator command")
        self.seq += 1
        self.exchange("CMD",self.session,self.seq,throttle,steer)

    def arm_steering(self):
        status = self.status()
        self.forward_cap_us, self.max_run_s = self.validate_status(status)
        if (status.get("firmware") not in ("UGV_SERIAL_V2", "UGV_SERIAL_V3", "UGV_SERIAL_V4", "UGV_SERIAL_V5", "UGV_SERIAL_V6", "UGV_SERIAL_V7", "UGV_SERIAL_V8") or
                status.get("steering_hold") is not True or
                status.get("steering_min_us") != 1300 or status.get("steering_max_us") != 2000):
            raise RuntimeError("Upload UGV_SERIAL_V2 firmware for interactive steering")
        row = self.exchange("STEER_ARM")
        token = row.get("session", "")
        if len(token) != 32 or any(c not in "0123456789abcdef" for c in token):
            raise RuntimeError("Invalid ESP steering session")
        self.session, self.seq = token, 0

    def send_steering(self, steer):
        if not self.session or type(steer) is not int or not 1300 <= steer <= 2000:
            raise ValueError("Not armed or steering outside 1300..2000 us")
        self.seq += 1
        self.exchange("CMD", self.session, self.seq, 1500, steer)

    def stop(self):
        self.session = None
        for _ in range(2):
            try:
                self.exchange("STOP")
                return
            except Exception:
                pass

    def request(self, path, data=None):
        # Compatibility for the bench script's read-only final status check.
        if path!="/status" or data is not None:
            raise ValueError("USB status compatibility supports only /status")
        return json.dumps(self.status())

    def close(self):
        if self.port.is_open:
            self.stop()
            self.port.close()
