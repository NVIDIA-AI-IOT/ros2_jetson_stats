# Copyright 2016 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import unittest
from unittest.mock import patch
import rclpy

from ros2_jetson_stats.ros2_jtop_node import JTOPPublisher
import jtop


class FakeNVPModel:
    def __init__(self, id_):
        self.id = id_

    def __str__(self):
        return "MODE_{}".format(self.id)


class FailingJetson:
    """jtop-like object whose nvpmodel setter always raises."""

    def __init__(self, current_id):
        self._nvpmodel = FakeNVPModel(current_id)

    @property
    def nvpmodel(self):
        return self._nvpmodel

    @nvpmodel.setter
    def nvpmodel(self, value):
        raise jtop.JtopException("Could not set nvpmodel")

    def ok(self):
        return True


class TestNVPModelService(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        with patch('ros2_jetson_stats.ros2_jtop_node.jtop.jtop', return_value=object()):
            self.node = JTOPPublisher()
        self.node.jetson = FailingJetson(0)

    def test_nvpmodel_service_exits_when_setter_raises(self):
        """If the setter raises, the fallback must be the current ID so the loop exits."""
        req = type('Req', (), {'nvpmodel': 5})()
        resp = type('Resp', (), {'power_mode': None})()
        resp = self.node.nvpmodel_service(req, resp)
        self.assertEqual(resp.power_mode, 'MODE_0')


