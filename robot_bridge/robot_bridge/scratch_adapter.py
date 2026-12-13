
import json
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from robot_messages.msg import ArmCommand

AXIS_INDEX = {'1': 0, '2': 1, '3': 2, 'x': 0, 'y': 1, 'z': 2}
JOINTS = ['joint1_deg', 'joint2_deg', 'joint3_mm']
DEFAULT_LIMITS = {
    'joint1_deg': (-90.0, 90.0),
    'joint2_deg': (-90.0, 90.0),
    'joint3_mm': (0.0, 50.0),
}


class ScratchAdapter(Node):
    def __init__(self):
        super().__init__('scratch_adapter')
        for name, (lo, hi) in DEFAULT_LIMITS.items():
            self.declare_parameter(name + '_min', lo)
            self.declare_parameter(name + '_max', hi)

        self.target = None  #[j1_deg, j2_deg, j3_mm] wird aus /joint_states initialisiert

        self.pub = self.create_publisher(ArmCommand, '/arm_command', 10)
        self.create_subscription(JointState, '/joint_states', self.on_joint_states, 10)
        self.create_subscription(String, '/robot/command', self.on_command, 10)
        self.get_logger().info('scratch_adapter gestartet, warte auf /joint_states')

    def on_joint_states(self, msg):
        if self.target is not None or len(msg.position) < 3:
            return
        self.target = [
            math.degrees(msg.position[0]),
            math.degrees(msg.position[1]),
            msg.position[2] * 1000.0,
        ]
        self.get_logger().info(
            'Startposition: j1=%.2f j2=%.2f j3=%.2f' % tuple(self.target))

    def on_command(self, msg):
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().warn(f'Kein gueltiges JSON: {msg.data!r}')
            return
        command = data.get('command') if isinstance(data, dict) else None
        if command not in ('move_axis', 'set_axis'):
            self.get_logger().warn(f'Unbekannter Befehl: {msg.data!r}')
            return

        idx = AXIS_INDEX.get(str(data.get('axis')).strip().lower())
        if idx is None:
            self.get_logger().warn(f'Unbekannte Achse: {data.get("axis")!r}')
            return
        key = 'distance' if command == 'move_axis' else 'value'
        try:
            amount = float(data.get(key))
        except (TypeError, ValueError):
            self.get_logger().warn(f'Ungueltiger Wert: {data.get(key)!r}')
            return
        if not math.isfinite(amount):
            self.get_logger().warn(f'Ungueltiger Wert: {amount}')
            return
        if self.target is None:
            self.get_logger().warn('Noch keine /joint_states empfangen, Befehl verworfen')
            return

        name = JOINTS[idx]
        lo = self.get_parameter(name + '_min').value
        hi = self.get_parameter(name + '_max').value
        wanted = self.target[idx] + amount if command == 'move_axis' else amount
        new = min(max(wanted, lo), hi)
        if new != wanted:
            self.get_logger().warn(
                f'{name}: {wanted:.2f} ausserhalb [{lo}, {hi}], begrenzt auf {new:.2f}')
        self.target[idx] = new

        cmd = ArmCommand()
        cmd.joint1_deg, cmd.joint2_deg, cmd.joint3_mm = self.target
        self.pub.publish(cmd)
        self.get_logger().info(
            'Ziel: j1=%.2f j2=%.2f j3=%.2f' % tuple(self.target))


def main():
    rclpy.init()
    node = ScratchAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
