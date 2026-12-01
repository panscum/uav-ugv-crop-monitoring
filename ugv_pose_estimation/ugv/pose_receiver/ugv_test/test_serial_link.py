import json
import unittest
from ugv_test.serial_link import SerialLink


class Port:
    def __init__(self):self.data=bytearray();self.writes=[];self.reject=False;self.stale=False
    def write(self,b):
        self.writes.append(b)
        words=b.decode().split();rid=int(words[1]);row=dict(id=rid,ok=not self.reject)
        if words[0] in ('ARM','STEER_ARM'):row['session']='a'*32
        if self.reject:row['error']='rejected'
        if self.stale:self.data.extend(json.dumps(dict(id=rid-1,ok=True)).encode()+b'\n')
        self.data.extend(json.dumps(row).encode()+b'\n');return len(b)
    @property
    def in_waiting(self):return len(self.data)
    def read(self,n):out=bytes(self.data[:n]);del self.data[:n];return out


def link():
    l=SerialLink.__new__(SerialLink);l.session=None;l.seq=0;l.request_id=0;l.buffer=bytearray();l.port=Port();return l


class SerialTests(unittest.TestCase):
    def test_status_must_match_usb_firmware(self):
        with self.assertRaises(RuntimeError):SerialLink.validate_status(dict(firmware='UGV_STRAIGHT_V3'))
        SerialLink.validate_status(dict(firmware='UGV_SERIAL_V1',transport='usb_serial',stop_us=1500,centre_us=1700,forward_cap_us=1550,watchdog_ms=250,max_run_ms=10000))
    def test_v5_limits(self):
        v5=dict(firmware='UGV_SERIAL_V5',transport='usb_serial',stop_us=1500,centre_us=1700,forward_cap_us=1560,watchdog_ms=250,max_run_ms=300000)
        self.assertEqual(SerialLink.validate_status(v5),(1560,300.0))
        with self.assertRaises(RuntimeError):SerialLink.validate_status(dict(v5,forward_cap_us=1600))
        with self.assertRaises(RuntimeError):SerialLink.validate_status(dict(v5,firmware='UGV_SERIAL_V4'))
        l=link();l.session='a'*32;l.forward_cap_us=1560
        l.send(1560,1700);l.send(1555,1700)
        for t in (1561,1540,1600):
            with self.assertRaises(ValueError):l.send(t,1700)
        l=link();l.session='a'*32
        with self.assertRaises(ValueError):l.send(1560,1700)    # V4 board: 1550 only
    def test_arm_full_steering_range_v5(self):
        # what row_drive.py does: arm with the full 1400-1900 driving range on a V5 board
        v5=dict(firmware='UGV_SERIAL_V5',transport='usb_serial',stop_us=1500,centre_us=1700,forward_cap_us=1560,
                watchdog_ms=250,max_run_ms=300000,drive_steering_min_us=1400,drive_steering_max_us=1900)
        class V5Port(Port):
            def write(self,b):
                words=b.decode().split()
                if words[0]=='STATUS':
                    self.writes.append(b);self.data.extend(json.dumps(dict(v5,id=int(words[1]),ok=True)).encode()+b'\n');return len(b)
                return Port.write(self,b)
        l=link();l.port=V5Port();l.max_run_s=300.0
        l.arm(62,config=dict(drive_steering_min_us=1400,drive_steering_max_us=1900))
        for steer in (1500,1600,1700,1800,1900):l.send(1560,steer)
        l=link();l.port=V5Port();l.max_run_s=300.0
        l.arm(62)                                   # without the config: the narrow default window
        with self.assertRaises(ValueError):l.send(1560,1800)
    def test_v6_wider_steering(self):
        v6=dict(firmware='UGV_SERIAL_V6',transport='usb_serial',stop_us=1500,centre_us=1700,forward_cap_us=1560,
                watchdog_ms=250,max_run_ms=300000,drive_steering_min_us=1400,drive_steering_max_us=2000)
        self.assertEqual(SerialLink.steer_max_us(v6),2000);self.assertEqual(SerialLink.steer_max_us(dict(v6,firmware='UGV_SERIAL_V5')),1900)
        class V6Port(Port):
            def write(self,b):
                words=b.decode().split()
                if words[0]=='STATUS':
                    self.writes.append(b);self.data.extend(json.dumps(dict(v6,id=int(words[1]),ok=True)).encode()+b'\n');return len(b)
                return Port.write(self,b)
        l=link();l.port=V6Port();l.max_run_s=300.0
        l.arm(62,config=dict(drive_steering_min_us=1400,drive_steering_max_us=2000))
        for steer in (1400,1500,1900,2000):l.send(1560,steer)
        with self.assertRaises(ValueError):l.send(1560,2001)
    def test_v7_throttle_cap(self):
        v7=dict(firmware='UGV_SERIAL_V7',transport='usb_serial',stop_us=1500,centre_us=1700,forward_cap_us=1600,watchdog_ms=250,max_run_ms=300000)
        self.assertEqual(SerialLink.validate_status(v7),(1600,300.0));self.assertEqual(SerialLink.steer_max_us(v7),2000)
        with self.assertRaises(RuntimeError):SerialLink.validate_status(dict(v7,forward_cap_us=1700))
        with self.assertRaises(RuntimeError):SerialLink.validate_status(dict(v7,firmware='UGV_SERIAL_V6'))
        l=link();l.session='a'*32;l.forward_cap_us=1600
        for t in (1550,1580,1600):l.send(t,1700)
        for t in (1601,1540,1700):
            with self.assertRaises(ValueError):l.send(t,1700)
        # the 1650 us build made in the field also calls itself V7
        self.assertEqual(SerialLink.validate_status(dict(v7,forward_cap_us=1650)),(1650,300.0))
        for cap in (1601,1640,1651):
            with self.assertRaises(RuntimeError):SerialLink.validate_status(dict(v7,forward_cap_us=cap))
    def test_v8_throttle_cap(self):
        v8=dict(firmware='UGV_SERIAL_V8',transport='usb_serial',stop_us=1500,centre_us=1700,forward_cap_us=1650,watchdog_ms=250,max_run_ms=300000)
        self.assertEqual(SerialLink.validate_status(v8),(1650,300.0));self.assertEqual(SerialLink.steer_max_us(v8),2000)
        for cap in (1600,1651,1700):
            with self.assertRaises(RuntimeError):SerialLink.validate_status(dict(v8,forward_cap_us=cap))
        with self.assertRaises(RuntimeError):SerialLink.validate_status(dict(v8,firmware='UGV_SERIAL_V6'))
        l=link();l.session='a'*32;l.forward_cap_us=1650
        for t in (1500,1550,1600,1650):l.send(t,1700)
        for t in (1549,1651,1700):
            with self.assertRaises(ValueError):l.send(t,1700)
    def test_matching_response_id(self):
        l=link();l.port.stale=True;self.assertEqual(l.exchange('STOP')['id'],1)
    def test_command_requires_session_and_limits(self):
        l=link()
        with self.assertRaises(ValueError):l.send(1550,1700)
        l.session='a'*32
        for t,s in [(1600,1700),(1550,1800),(1000,1700)]:
            with self.assertRaises(ValueError):l.send(t,s)
        l.send(1550,1700);self.assertIn(b'CMD 1 '+b'a'*32+b' 1 1550 1700',l.port.writes[0])
    def test_rejection_is_not_retried(self):
        l=link();l.port.reject=True
        with self.assertRaises(RuntimeError):l.exchange('ARM',3000)
        self.assertEqual(len(l.port.writes),1)
    def test_stop_invalidates_session(self):
        l=link();l.session='a'*32;l.stop();self.assertIsNone(l.session)
        self.assertTrue(l.port.writes[0].startswith(b'STOP '))
    def test_steering_neutral_only_and_bounds(self):
        l=link();l.session='a'*32
        for pwm in (1299,2001,1700.5):
            with self.assertRaises(ValueError):l.send_steering(pwm)
        l.send_steering(1300);l.send_steering(2000)
        self.assertIn(b' 1500 1300',l.port.writes[0])
        self.assertIn(b' 1500 2000',l.port.writes[1])
        with self.assertRaises(ValueError):l.send(1550,1950)
    def test_steering_hold_requires_v2(self):
        l=link()
        l.status=lambda:dict(firmware='UGV_SERIAL_V1',transport='usb_serial',stop_us=1500,centre_us=1700,forward_cap_us=1550,watchdog_ms=250,max_run_ms=10000)
        with self.assertRaises(RuntimeError):l.arm_steering()
        l.status=lambda:dict(firmware='UGV_SERIAL_V2',transport='usb_serial',stop_us=1500,centre_us=1700,forward_cap_us=1550,watchdog_ms=250,max_run_ms=10000,steering_hold=True,steering_min_us=1300,steering_max_us=2000)
        l.arm_steering();self.assertEqual(l.session,'a'*32)

    def test_wide_drive_requires_advertised_firmware(self):
        l=link()
        status=dict(firmware='UGV_SERIAL_V2',transport='usb_serial',stop_us=1500,centre_us=1700,forward_cap_us=1550,watchdog_ms=250,max_run_ms=10000)
        l.status=lambda:status
        bounds=dict(drive_steering_min_us=1400,drive_steering_max_us=1900)
        with self.assertRaises(RuntimeError):l.arm(2,bounds)
        self.assertFalse(l.port.writes)
        status.update(firmware='UGV_SERIAL_V4',**bounds)
        l.arm(2,bounds)
        l.send(1550,1400);l.send(1550,1900)
        for pwm in (1399,1901):
            with self.assertRaises(ValueError):l.send(1550,pwm)
        l.stop();l.arm(2)
        with self.assertRaises(ValueError):l.send(1550,1800)

    def test_duration_bound(self):
        l=link()
        for duration in [0,11,float('nan'),float('inf')]:
            with self.assertRaises(ValueError):l.arm(duration)
        self.assertFalse(l.port.writes)


if __name__=='__main__':unittest.main()
