import unittest
from datetime import timedelta
from types import SimpleNamespace

from diagnostic_msgs.msg import DiagnosticStatus
from ros2_jetson_stats.utils import other_status


class TestOtherStatus(unittest.TestCase):
    def test_other_status_without_jetson_clocks(self):
        jetson = SimpleNamespace(
            nvpmodel=SimpleNamespace(id=0, name='MODE_15W_2CORE'),
            jetson_clocks=None,
            uptime=timedelta(seconds=1234),
            interval=0.5,
        )
        status = other_status('hardware', jetson, '1.0')
        self.assertEqual(status.level, DiagnosticStatus.OK)
        self.assertIn('NV Power', status.message)
