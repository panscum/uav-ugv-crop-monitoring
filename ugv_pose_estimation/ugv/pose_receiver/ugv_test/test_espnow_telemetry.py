import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from ugv_test import espnow_telemetry as telemetry
from ugv_test.test_serial_link import link


class TelemetryTests(unittest.TestCase):
    def test_snapshot_replaces_and_preserves_pose_and_flags(self):
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory)/'latest.json'
            with patch.object(telemetry, 'LATEST', target):
                telemetry.publish(dict(radio=dict(ready=True),pose=None,active=False))
                self.assertIsNone(json.loads(target.read_text())['pose'])
                pose = dict(seq=42,age_ms=20,x=1.2,y=-2,yaw_rad=.4,sigma=.1,flags=7)
                telemetry.publish(dict(radio=dict(ready=True),pose=pose,active=True))
                row = json.loads(target.read_text())
                self.assertEqual(row['pose'], pose)
                self.assertTrue(row['active'])
                self.assertGreater(row['received_unix'], 0)

    def test_display_failure_does_not_break_ack(self):
        with patch.object(Path, 'mkdir', side_effect=OSError('disk unavailable')):
            telemetry.publish(dict(pose=None))

    def test_status_dispatch_keeps_request_matching(self):
        client=link()
        client.port.data.extend(b'{"id":999,"ok":true}\n')
        with patch.object(telemetry, 'publish') as publish:
            # Fake device response already queued for request 1.
            client.port.data.extend(b'{"id":1,"ok":true,"radio":{"ready":true},"pose":null}\n')
            row=client.status()
            self.assertTrue(row['radio']['ready'])
            publish.assert_called_once_with(row)


if __name__ == '__main__':
    unittest.main()
