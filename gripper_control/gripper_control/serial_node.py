import csv
import os
import time
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from std_msgs.msg import String
import serial
from serial import SerialException


class GripperSerialNode(Node):
    def __init__(self):
        super().__init__('gripper_serial_node')
        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('ack_timeout_sec', 2.0)
        self.declare_parameter('log_file', os.path.expanduser('~/gripper_log.csv'))
        self.port = self.get_parameter('port').value
        self.baudrate = self.get_parameter('baudrate').value
        self.ack_timeout = float(self.get_parameter('ack_timeout_sec').value)
        log_path = os.path.expanduser(self.get_parameter('log_file').value)
        parent = os.path.dirname(os.path.abspath(log_path))
        os.makedirs(parent, exist_ok=True)
        self.log_handle = open(log_path, 'a', newline='', encoding='utf-8')
        self.writer = csv.writer(self.log_handle)
        if os.path.getsize(log_path) == 0:
            self.writer.writerow(['timestamp', 'state', 'target_angle', 'event'])
            self.log_handle.flush()

        state_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.state_pub = self.create_publisher(String, '/gripper/state', state_qos)
        self.event_pub = self.create_publisher(String, '/gripper/event', 10)
        self.create_subscription(String, '/gripper/command', self.on_command, 10)
        self.ser = None
        self.rx_buffer = bytearray()
        self.state = 'UNKNOWN'
        self.connected = False
        self.pending = False
        self.pending_command = None
        self.command_time = 0.0
        self.last_status_request = 0.0
        self.last_connect_attempt = 0.0
        self.publish_state()
        self.create_timer(0.03, self.poll)
        # Periodically re-announce the last reported state for late GUI subscribers.
        self.create_timer(1.0, self.publish_state)
        self.get_logger().info(f'Using port={self.port}, baudrate={self.baudrate}, log={log_path}')

    def publish_state(self):
        self.state_pub.publish(String(data=self.state))

    def record(self, state, angle, event):
        self.writer.writerow([datetime.now().isoformat(timespec='milliseconds'), state, angle, event])
        self.log_handle.flush()
        self.event_pub.publish(String(data=event))
        self.get_logger().info(f'{event}: {state}, angle={angle}')

    def disconnect(self, reason):
        self.get_logger().error(reason)
        if self.ser is not None:
            try:
                self.ser.close()
            except SerialException:
                pass
        self.ser = None
        self.rx_buffer.clear()
        self.connected = False
        self.pending = False
        self.pending_command = None
        self.state = 'UNKNOWN'
        self.publish_state()
        self.event_pub.publish(String(data='SERIAL_ERROR'))

    def write_command(self, command):
        if self.ser is None:
            return False
        try:
            self.ser.write((command + '\n').encode('ascii'))
            return True
        except (SerialException, OSError) as exc:
            self.disconnect(f'Serial write error: {exc}')
            return False

    def on_command(self, message):
        command = message.data.strip().upper()
        if command not in ('OPEN', 'CLOSE'):
            self.get_logger().warning(f'Unsupported command: {command}')
            return
        if not self.connected or self.pending:
            self.get_logger().warning('Command rejected: not connected or awaiting ACK')
            return
        if self.write_command(command):
            self.pending = True
            self.pending_command = command
            self.command_time = time.monotonic()

    def handle_line(self, line):
        parts = line.strip().split(',')
        if len(parts) != 3:
            return
        kind, state, angle = [part.strip() for part in parts]
        if kind not in ('READY', 'STATUS', 'ACK') or state not in ('OPEN', 'CLOSED'):
            return
        try:
            int(angle)
        except ValueError:
            return
        was_connected = self.connected
        self.connected = True
        self.state = state
        self.publish_state()
        if kind == 'ACK':
            if self.pending:
                expected = 'OPEN' if self.pending_command == 'OPEN' else 'CLOSED'
                if state == expected:
                    self.record(state, angle, 'COMMAND_ACK')
                else:
                    self.record(state, angle, 'ACK_MISMATCH')
            self.pending = False
            self.pending_command = None
        elif kind in ('READY', 'STATUS'):
            if not was_connected:
                self.record(state, angle, 'STARTUP')
            # STATUS is a state snapshot; it is not proof a command was executed.
            # Keep pending until a matching ACK or timeout.

    def poll(self):
        now = time.monotonic()
        if self.ser is None:
            if now - self.last_connect_attempt < 2.0:
                return
            self.last_connect_attempt = now
            try:
                self.ser = serial.Serial(self.port, self.baudrate, timeout=0, write_timeout=0.2)
                self.rx_buffer.clear()
                self.connected = False
                self.state = 'UNKNOWN'
                self.publish_state()
                self.last_status_request = 0.0
                self.get_logger().info('Serial opened; waiting for STATUS')
            except (SerialException, OSError) as exc:
                self.get_logger().warning(f'Serial connection failed: {exc}')
                return

        if self.pending and now - self.command_time >= self.ack_timeout:
            self.pending = False
            self.pending_command = None
            self.event_pub.publish(String(data='ACK_TIMEOUT'))
            self.get_logger().warning('ACK timeout; querying actual state')
            self.write_command('STATUS')
            self.last_status_request = now

        if self.ser is None:
            return
        if not self.connected and now - self.last_status_request >= 1.0:
            if self.write_command('STATUS'):
                self.last_status_request = now

        if self.ser is None:
            return
        try:
            incoming = self.ser.read(min(self.ser.in_waiting, 512))
            self.rx_buffer.extend(incoming)
            if len(self.rx_buffer) > 4096:
                self.rx_buffer.clear()
                self.get_logger().warning('Serial input buffer exceeded limit')
            while b'\n' in self.rx_buffer:
                raw, _, remainder = self.rx_buffer.partition(b'\n')
                self.rx_buffer = bytearray(remainder)
                self.handle_line(raw.decode('utf-8', errors='replace'))
        except (SerialException, OSError) as exc:
            self.disconnect(f'Serial read error: {exc}')

    def destroy_node(self):
        if self.ser is not None:
            try:
                self.ser.close()
            except (SerialException, OSError):
                pass
            self.ser = None
        if not self.log_handle.closed:
            self.log_handle.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = GripperSerialNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
