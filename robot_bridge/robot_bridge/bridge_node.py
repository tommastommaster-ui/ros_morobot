import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from robot_messages.msg import ArmCommand
import serial


class BridgeNode(Node):


    def __init__(self):
        super().__init__('robot_bridge')
        self.declare_parameter('port', '')   # in bridge.yaml port bestimmung
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('feedback_timeout', 1.0) 

        self.ser = None
        self.rx = b''
        self.last_feedback = None   #Zeitpunkt der letzten Rueckmeldung
        self.status = ''

        self.create_subscription(
            ArmCommand, '/arm_command_safe', self.on_command, 10)
        self.pub_js = self.create_publisher(JointState, '/joint_states', 10)
        self.pub_status = self.create_publisher(String, '/morobot/status', 10)

        self.create_timer(0.01, self.read_serial)    #100 Hz lesen
        self.create_timer(1.0, self.check_health)    #1 Hz Status/Reconnect
        self.open_serial()

    #verbindung
    def open_serial(self):
        port = self.get_parameter('port').value
        baud = self.get_parameter('baudrate').value
        if not port:
            self.ser = None
            return
        try:
            # serial_for_url kann normale Ports UND socket://host:port
            self.ser = serial.serial_for_url(port, baudrate=baud, timeout=0)
            self.rx = b''
            self.get_logger().info(f'Verbunden: {port} @ {baud}')
        except (serial.SerialException, OSError, ValueError) as e:
            self.ser = None
            self.get_logger().warn(f'Port nicht offen ({port}): {e}')

    def close_serial(self):
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None

    def on_command(self, msg):
        if self.ser is None:
            self.get_logger().warn('Keine Verbindung, Befehl verworfen')
            return
        line = f'J,{msg.joint1_deg:.2f},{msg.joint2_deg:.2f},{msg.joint3_mm:.2f}\n'
        try:
            self.ser.write(line.encode('ascii'))
            self.get_logger().info(f'Gesendet: {line.strip()}')
        except (serial.SerialException, OSError) as e:
            self.get_logger().error(f'Schreibfehler: {e}')
            self.close_serial()

    def read_serial(self):
        if self.ser is None:
            return
        try:
            self.rx += self.ser.read(256)
        except (serial.SerialException, OSError) as e:
            self.get_logger().error(f'Lesefehler: {e}')
            self.close_serial()
            return
        if len(self.rx) > 4096:   
            self.rx = b''
        while b'\n' in self.rx:
            line, self.rx = self.rx.split(b'\n', 1)
            self.parse_feedback(line.decode('ascii', errors='ignore').strip())

    def parse_feedback(self, line):
        if not line or line.startswith('#'):   
            return
        p = line.split(',')
        if len(p) != 4 or p[0] != 'S':
            self.get_logger().warn(f'Unbekannte Zeile: {line!r}')
            return
        try:
            j1, j2, j3 = (float(x) for x in p[1:])
        except ValueError:
            self.get_logger().warn(f'Ungueltige Zahlen: {line!r}')
            return
        self.last_feedback = self.get_clock().now()

        js = JointState()
        js.header.stamp = self.last_feedback.to_msg()
        js.name = ['joint_1', 'joint_2', 'joint_3']
        js.position = [math.radians(j1), math.radians(j2), j3 / 1000.0]
        self.pub_js.publish(js)

    def check_health(self):
        if not self.get_parameter('port').value:
            self.set_status("ERROR: Parameter 'port' fehlt in bridge.yaml")
            return
        if self.ser is None:
            self.set_status('ERROR: Verbindung getrennt')
            self.open_serial()   # Reconnect-Versuch
            return
        timeout = self.get_parameter('feedback_timeout').value
        if self.last_feedback is None:
            self.set_status('WARN: noch keine Rueckmeldung der Firmware')
            return
        age = (self.get_clock().now() - self.last_feedback).nanoseconds / 1e9
        if age > timeout:
            self.set_status(f'ERROR: Timeout, {age:.1f} s keine Rueckmeldung')
        else:
            self.set_status('OK')

    def set_status(self, text):
        if text != self.status:
            self.status = text
            self.get_logger().info(f'Status: {text}')
        self.pub_status.publish(String(data=text))


def main():
    rclpy.init()
    node = BridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
