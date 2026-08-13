#!/usr/bin/env python
# -*- coding: UTF-8 -*-

import unittest
from datetime import timedelta
from unittest.mock import MagicMock

from diagnostic_msgs.msg import DiagnosticStatus

from ros2_jetson_stats.utils import other_status


class TestOtherStatus(unittest.TestCase):
    def test_other_status_jetson_clocks_none(self):
        """other_status must not raise when jetson_clocks is missing."""
        jetson = MagicMock()
        jetson.nvpmodel = None
        jetson.jetson_clocks = None
        jetson.uptime = timedelta(seconds=1)
        jetson.interval = 1.0
        status = other_status("test_hardware", jetson, "1.0")
        self.assertEqual(status.level, DiagnosticStatus.OK)
        self.assertEqual(status.hardware_id, "test_hardware")


if __name__ == '__main__':
