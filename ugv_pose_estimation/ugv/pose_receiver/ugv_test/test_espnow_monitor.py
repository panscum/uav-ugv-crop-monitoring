import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import espnow_monitor as monitor


class MonitorLogTests(unittest.TestCase):
    def test_final_log_contains_device_data_and_end_time(self):
        with tempfile.TemporaryDirectory() as directory:
            log = monitor.SessionLog(directory, {'mode':'test'})
            device = dict(serial_port='/dev/ttyUSB0',baudrate=921600,receiver_mac='60:01:94:70:53:ED')
            log.sample(dict(device=device,pose=dict(seq=3),stale=False))
            log.finish('Ctrl+C')
            rows=[json.loads(line) for line in log.final.read_text().splitlines()]
            self.assertFalse(log.partial.exists())
            self.assertEqual(rows[-1]['devices'],[device])
            self.assertEqual(rows[-1]['sample_count'],1)
            self.assertTrue(rows[-1]['timestamp'].endswith('+05:00'))
            self.assertEqual(rows[1]['data']['pose']['seq'],3)

    def test_failed_connection_still_finalizes_log(self):
        with tempfile.TemporaryDirectory() as directory:
            with patch('sys.argv',['espnow_monitor.py','--receive-only','--log-dir',directory]), patch.object(monitor,'SerialLink',side_effect=TimeoutError('no reply')):
                self.assertEqual(monitor.main(),1)
            logs=list(Path(directory).glob('*.jsonl'))
            self.assertEqual(len(logs),1)
            rows=[json.loads(line) for line in logs[0].read_text().splitlines()]
            self.assertIn('TimeoutError',rows[-1]['reason'])
            self.assertEqual(rows[0]['settings']['requested_device']['baudrate'],921600)


if __name__=='__main__':unittest.main()
