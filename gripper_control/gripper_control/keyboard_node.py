import tkinter as tk

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from std_msgs.msg import String


class GripperKeyboardNode(Node):
    def __init__(self):
        super().__init__('gripper_keyboard_node')
        self.pub = self.create_publisher(String, '/gripper/command', 10)
        state_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(String, '/gripper/state', self.on_state, state_qos)
        self.create_subscription(String, '/gripper/event', self.on_event, 10)
        self.state = 'UNKNOWN'
        self.waiting_ack = False
        self.closing = False
        self.after_id = None

        self.root = tk.Tk()
        self.root.title('ROS 2 Gripper Controller')
        self.root.geometry('420x240')
        tk.Label(self.root, text='GRIPPER CONTROL', font=('Arial', 20, 'bold')).pack(pady=20)
        self.label = tk.Label(self.root, text='UNKNOWN', fg='orange', font=('Arial', 28, 'bold'))
        self.label.pack(pady=10)
        tk.Label(self.root, text='Press SPACE to OPEN / CLOSE').pack(pady=10)
        self.root.bind('<space>', self.toggle)
        self.root.protocol('WM_DELETE_WINDOW', self.close_window)
        self.after_id = self.root.after(30, self.pump_ros)

    def on_state(self, msg):
        self.state = msg.data
        colors = {'OPEN': 'green', 'CLOSED': 'red', 'UNKNOWN': 'orange'}
        self.label.config(text=self.state, fg=colors.get(self.state, 'orange'))
        if self.state == 'UNKNOWN':
            self.waiting_ack = False

    def on_event(self, msg):
        if msg.data in ('COMMAND_ACK', 'ACK_MISMATCH', 'ACK_TIMEOUT', 'SERIAL_ERROR'):
            self.waiting_ack = False
        if msg.data == 'ACK_TIMEOUT':
            self.label.config(text='ACK TIMEOUT', fg='red')

    def toggle(self, event=None):
        if self.state not in ('OPEN', 'CLOSED') or self.waiting_ack:
            return
        self.pub.publish(String(data='CLOSE' if self.state == 'OPEN' else 'OPEN'))
        self.waiting_ack = True

    def pump_ros(self):
        self.after_id = None
        if self.closing:
            return
        if not rclpy.ok():
            self.close_window()
            return
        try:
            rclpy.spin_once(self, timeout_sec=0)
        except (ExternalShutdownException, KeyboardInterrupt):
            self.close_window()
            return
        except Exception:
            if not rclpy.ok():
                self.close_window()
                return
            raise
        if not self.closing:
            self.after_id = self.root.after(30, self.pump_ros)

    def close_window(self):
        if self.closing:
            return
        self.closing = True
        if self.after_id is not None:
            try:
                self.root.after_cancel(self.after_id)
            except tk.TclError:
                pass
            self.after_id = None
        self.root.quit()

    def run(self):
        self.root.mainloop()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = GripperKeyboardNode()
        node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.close_window()
            try:
                node.root.destroy()
            except tk.TclError:
                pass
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
