#!/usr/bin/env python3
"""Live view of the mission behaviour tree in a browser.

    ros2 run rover_mission bt_viewer.py          ->  http://<rover-or-pc>:8090

Subscribes to what mission_bt publishes:
    /mission/bt_tree     tree structure (latched)          JSON
    /mission/bt_status   status of every node, on change   JSON
    /mission/status      phase, time, activities, points   JSON
and serves web/bt_viewer.html, which polls /api/state a few times a second.
Read-only: it sends nothing to the rover, so watching it during the
autonomous phase is not "interacting with the controls" in the sense of
rule 12.5.2.1 - but do not click around the base station GUIs; use a
second screen that is set up before the rover moves.
"""
import json
import os
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)


class Viewer(Node):
    def __init__(self):
        super().__init__('bt_viewer')
        self.port = int(self.declare_parameter('port', 8090).value)
        self.lock = threading.Lock()
        self.state = {'tree': None, 'status': {}, 'mission': {}}
        for topic, key in (('/mission/bt_tree', 'tree'), ('/mission/bt_status', 'status'),
                           ('/mission/status', 'mission')):
            self.create_subscription(String, topic, self._cb(key), LATCHED)
        try:
            self.web = os.path.join(get_package_share_directory('rover_mission'), 'web')
        except Exception:  # noqa: BLE001
            self.web = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'web')

    def _cb(self, key):
        def f(msg):
            try:
                data = json.loads(msg.data)
            except ValueError:
                return
            with self.lock:
                self.state[key] = data['status'] if key == 'status' else data
        return f

    def snapshot(self):
        with self.lock:
            return json.dumps(self.state)


def make_handler(node):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *_a):
            pass

        def _send(self, code, body, ctype):
            b = body.encode() if isinstance(body, str) else body
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(b)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(b)

        def do_GET(self):
            if self.path.startswith('/api/state'):
                self._send(200, node.snapshot(), 'application/json')
            elif self.path in ('/', '/index.html'):
                with open(os.path.join(node.web, 'bt_viewer.html'), 'rb') as f:
                    self._send(200, f.read(), 'text/html; charset=utf-8')
            else:
                self._send(404, 'not found', 'text/plain')
    return H


def main():
    rclpy.init()
    node = Viewer()
    srv = ThreadingHTTPServer(('0.0.0.0', node.port), make_handler(node))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    node.get_logger().info(f'mission BT live view on http://localhost:{node.port}')
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    srv.shutdown()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
