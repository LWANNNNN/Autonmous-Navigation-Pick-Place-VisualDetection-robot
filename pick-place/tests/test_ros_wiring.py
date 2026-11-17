"""Fake transport tests exercise node callbacks, not ROS middleware integration."""
import json
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest.mock import patch

from test_adapters import synthetic_config
from pick_place.kinematics import PX100, JOINTS
from pick_place.ros_nodes import task_main


class RosWiringTests(unittest.TestCase):
    def run_node(self, callback, *, execute=False, config=None):
        cfg = config or synthetic_config()
        publishers = {}
        modules = {}
        def module(name, **values):
            obj = types.ModuleType(name)
            obj.__dict__.update(values)
            modules[name] = obj
            return obj
        class Message:
            pass
        class Publisher:
            def __init__(self):
                self.messages = []
            def publish(self, msg):
                self.messages.append(msg)
        class Node:
            def __init__(self, name):
                self.name = name
            def declare_parameter(self, name, default):
                return types.SimpleNamespace(value=str(path) if name == 'config' else execute)
            def create_publisher(self, msg_type, topic, qos):
                publishers[topic] = Publisher()
                return publishers[topic]
            def create_subscription(self, *args, **kwargs):
                pass
            def create_timer(self, *args):
                pass
            def get_clock(self):
                return types.SimpleNamespace(now=lambda: types.SimpleNamespace(nanoseconds=1000_000_000_000))
            def get_logger(self):
                return types.SimpleNamespace(warning=lambda *x: None, error=lambda *x: None)
            def destroy_node(self):
                pass
        class Executor:
            def __init__(self, **kwargs):
                pass
            def add_node(self, node):
                self.node = node
            def spin(self):
                callback(self.node)
            def shutdown(self):
                pass
        module('rclpy', init=lambda **x: None, ok=lambda: True, shutdown=lambda: None)
        module('rclpy.node', Node=Node)
        module('rclpy.executors', MultiThreadedExecutor=Executor)
        module('rclpy.callback_groups', ReentrantCallbackGroup=object)
        module('rclpy.qos', qos_profile_sensor_data=object())
        for parent, names in [('sensor_msgs', ['JointState']), ('nav_msgs', ['Odometry']),
                              ('std_msgs', ['String']), ('interbotix_xs_msgs', ['JointGroupCommand', 'JointSingleCommand'])]:
            module(parent)
            module(parent+'.msg', **dict.fromkeys(names, Message))
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'synthetic.json'
            path.write_text(json.dumps(cfg), encoding='utf-8')
            with patch.dict(sys.modules, modules):
                task_main([])
        return publishers

    def test_preview_builds_plan_without_command_publishers(self):
        def callback(node):
            q = PX100().ik([.13, 0, .14], .8)[0]
            node.joints(types.SimpleNamespace(name=[*JOINTS, 'left_finger', 'right_finger'],
                position=[*q, .03, -.03], header=types.SimpleNamespace(stamp=types.SimpleNamespace(sec=1000, nanosec=0))))
            matrix = [[1, 0, 0, .14], [0, 1, 0, 0], [0, 0, 1, .075], [0, 0, 0, 1]]
            node.target(types.SimpleNamespace(data=json.dumps(dict(valid=True, stamp=1000, marker_id=7,
                        frame='px100/base_link', matrix=matrix))))
            node.request(types.SimpleNamespace(data=json.dumps(dict(operation='pick', request_id='preview'))))
        pubs = self.run_node(callback)
        self.assertEqual(set(pubs), {'/pick_place/status'})
        result = json.loads(pubs['/pick_place/status'].messages[-1].data)
        self.assertEqual(result['state'], 'PREVIEW_ONLY')
        self.assertEqual(len(result['plan']['poses']), 7)
        self.assertFalse(result['allow_base_motion'])

    def test_uncommissioned_execute_cannot_create_command_publishers(self):
        with self.assertRaisesRegex(ValueError, 'COMMISSIONING'):
            self.run_node(lambda node: self.fail('must not spin'), execute=True)

    def test_bad_request_and_stale_target_fail_closed(self):
        def callback(node):
            node.request(types.SimpleNamespace(data='[]'))
            node.target(types.SimpleNamespace(data=json.dumps(dict(stamp=999, valid=True))))
            self.assertIsNone(node.latest_target)
            node.request(types.SimpleNamespace(data=json.dumps(dict(operation='pick', request_id='stale'))))
            node.tick()
        pubs = self.run_node(callback)
        messages = [json.loads(msg.data) for msg in pubs['/pick_place/status'].messages]
        self.assertEqual(sum(msg['state'] == 'REJECTED' for msg in messages), 2)
        self.assertTrue(all(msg['allow_base_motion'] is False for msg in messages))
