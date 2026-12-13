import rclpy
from rclpy.node import Node
from robot_messages.msg import ArmCommand


class ControlNode(Node):
    def __init__(self):
        super().__init__('control_node')
        self.pub_safe = self.create_publisher(ArmCommand, '/arm_command_safe', 10)
        self.declare_parameter('joint1_deg_min', -90.0)
        self.declare_parameter('joint1_deg_max', 90.0)
        self.declare_parameter('joint2_deg_min', -90.0)
        self.declare_parameter('joint2_deg_max', 90.0)
        self.declare_parameter('joint3_mm_min', 0.0)
        self.declare_parameter('joint3_mm_max', 50.0)

        self.create_subscription(ArmCommand, '/arm_command', self.on_command, 10)
        self.get_logger().info('control_node gestartet')

    def in_limits(self, value, name):
        lo = self.get_parameter(name + '_min').value
        hi = self.get_parameter(name + '_max').value
        return lo <= value <= hi

    def on_command(self, msg):
        if not self.in_limits(msg.joint1_deg, 'joint1_deg'):
            self.get_logger().warn('joint1 außerhalb der Grenzen, ignoriert')
            return
        if not self.in_limits(msg.joint2_deg, 'joint2_deg'):
            self.get_logger().warn('joint2 außerhalb der Grenzen, ignoriert')
            return
        if not self.in_limits(msg.joint3_mm, 'joint3_mm'):
            self.get_logger().warn('joint3 außerhalb der Grenzen, ignoriert')
            return
        self.get_logger().info(
            f'OK: j1={msg.joint1_deg} j2={msg.joint2_deg} j3={msg.joint3_mm}')
        self.pub_safe.publish(msg)


def main():
    rclpy.init()
    node = ControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
