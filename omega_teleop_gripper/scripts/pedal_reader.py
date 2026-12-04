#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from evdev import InputDevice, ecodes

class PedalReader(Node):
    def __init__(self):
        super().__init__('pedal_reader')

        # Device parameters
        self.device_path = self.declare_parameter('device_path', '/dev/input/by-id/usb-RDing_FootSwitch1F1.-event-kbd').value
        self.key_code = ecodes.KEY_K
        self.device = None
        self.pedal_pressed = False
        self.release_seen = False

        # Publisher and timer
        self.pedal_pub = self.create_publisher(Bool, '/teleop/clutch', 1)
        self.timer = self.create_timer(0.02, self.pedal_callback)

        self.get_logger().info('Pedal reader started.')

    # Open the USB pedal
    def connect_device(self):
        try:
            self.device = InputDevice(self.device_path)
            self.device.grab()

            self.pedal_pressed = False
            self.release_seen = False

            self.get_logger().info(f'Pedal connected: {self.device.name}')
            return True

        except OSError:
            self.disconnect_device()
            return False

        # Read and publish the current pedal state
    def pedal_callback(self):
        if self.device is None and not self.connect_device():
            self.publish_state(False)
            return

        try:
            # Drain pending input events
            try:
                for event in self.device.read():
                    pass
            except BlockingIOError:
                pass

            # Query the current physical key state
            pressed = self.key_code in self.device.active_keys()

            # Require a release before enabling teleoperation
            if not pressed:
                self.release_seen = True

            new_state = pressed and self.release_seen

            if new_state != self.pedal_pressed:
                self.get_logger().info('Pedal PRESSED' if new_state else 'Pedal RELEASED')

            self.pedal_pressed = new_state
            self.publish_state(self.pedal_pressed)

        except OSError:
            self.get_logger().warn('Pedal disconnected. Clutch disabled.')
            self.disconnect_device()
            self.publish_state(False)

    # Publish clutch state
    def publish_state(self, pressed):
        msg = Bool()
        msg.data = pressed
        self.pedal_pub.publish(msg)

    # Release the USB input device
    def disconnect_device(self):
        if self.device is not None:
            try:
                self.device.close()
            except OSError:
                pass

        self.device = None
        self.pedal_pressed = False
        self.release_seen = False

def main(args=None):
    rclpy.init(args=args)
    node = PedalReader()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.disconnect_device()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()    