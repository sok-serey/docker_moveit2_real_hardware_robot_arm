#!/usr/bin/env python3
"""Connect MoveIt to the real arm through hardware/moveit_bridge.py (runs on the host PC).

mode:=follow  Stream /joint_states (the simulated arm that MoveIt moves) to the bridge,
              which makes the motors follow. The real joint angles come back on
              /real_joint_states.
mode:=mirror  Publish the real joint angles on /joint_states (motors stay off), to check
              in RViz that every joint turns the right way.

Started by real_arm.launch.py and mirror_real.launch.py.
"""
import json
import socket
import threading
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6', 'joint7', 'joint8']
# Docker Desktop's address for the host PC; tried in order.
DEFAULT_HOSTS = 'host.docker.internal,192.168.65.254'


class RealArmBridge(Node):
    def __init__(self):
        super().__init__('real_arm_bridge')
        self.mode = self.declare_parameter('mode', 'follow').value
        self.hosts = [h.strip() for h in self.declare_parameter('host', DEFAULT_HOSTS).value.split(',')]
        self.port = int(self.declare_parameter('port', 5566).value)
        rate = float(self.declare_parameter('rate', 50.0).value)

        self.sock = None
        self.lock = threading.Lock()
        self.latest = None  # (positions, velocities) from /joint_states

        if self.mode == 'follow':
            self.create_subscription(JointState, 'joint_states', self.on_joint_states, 10)
            self.pub = self.create_publisher(JointState, 'real_joint_states', 10)
            self.create_timer(1.0 / rate, self.send_command)
        elif self.mode == 'mirror':
            self.pub = self.create_publisher(JointState, 'joint_states', 10)
        else:
            raise ValueError("mode must be 'follow' or 'mirror'")

        threading.Thread(target=self.network_loop, daemon=True).start()
        self.get_logger().info(f'mode={self.mode}, bridge port {self.port}, hosts {self.hosts}')

    # ---- ROS side --------------------------------------------------------------------
    def on_joint_states(self, msg):
        q, dq = {}, {}
        for i, name in enumerate(msg.name):
            if name in JOINTS:
                q[name] = msg.position[i]
                if len(msg.velocity) > i:
                    dq[name] = msg.velocity[i]
        if q:
            with self.lock:
                if self.latest:
                    self.latest[0].update(q)
                    self.latest[1].update(dq)
                else:
                    self.latest = (q, dq)

    def send_command(self):
        with self.lock:
            if self.latest is None:
                return
            q, dq = dict(self.latest[0]), dict(self.latest[1])
        self.send({'t': 'cmd', 'q': q, 'dq': dq})

    def publish_state(self, q):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = [n for n in JOINTS if n in q]
        msg.position = [float(q[n]) for n in msg.name]
        self.pub.publish(msg)

    # ---- network side ----------------------------------------------------------------
    def send(self, obj):
        s = self.sock
        if s is None:
            return
        try:
            s.sendall((json.dumps(obj) + '\n').encode())
        except OSError:
            pass  # the network thread reconnects

    def connect(self):
        while rclpy.ok():
            for host in self.hosts:
                try:
                    s = socket.create_connection((host, self.port), timeout=2.0)
                    s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    s.settimeout(1.0)
                    self.get_logger().info(f'connected to moveit_bridge.py at {host}:{self.port}')
                    return s
                except OSError:
                    continue
            self.get_logger().warn(
                f'cannot reach moveit_bridge.py on port {self.port}; is it running on the PC? retrying',
                throttle_duration_sec=10.0)
            time.sleep(1.0)
        return None

    def network_loop(self):
        while rclpy.ok():
            self.sock = self.connect()
            if self.sock is None:
                return
            buf = b''
            while rclpy.ok():
                try:
                    data = self.sock.recv(65536)
                except socket.timeout:
                    continue
                except OSError:
                    data = b''
                if not data:
                    self.get_logger().warn('bridge disconnected')
                    break
                buf += data
                while b'\n' in buf:
                    line, buf = buf.split(b'\n', 1)
                    try:
                        m = json.loads(line)
                    except ValueError:
                        continue
                    if m.get('t') == 'state':
                        self.publish_state(m['q'])
                        if m.get('following') is False:
                            self.get_logger().error('real arm STOPPED following (see the bridge window)',
                                                    throttle_duration_sec=5.0)
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None


def main():
    rclpy.init()
    node = RealArmBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
