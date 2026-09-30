import rclpy
from rclpy.node import Node
from mako_safety_msgs.msg import RiskScore
import serial

class ESP32WatchdogNode(Node):
    def __init__(self):
        super().__init__('esp32_watchdog_node')
        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baudrate', 115200)
        
        port = self.get_parameter('port').get_parameter_value().string_value
        baudrate = self.get_parameter('baudrate').get_parameter_value().integer_value
        
        try:
            self.ser = serial.Serial(port, baudrate, timeout=1.0)
            self.get_logger().info(f"Connected to ESP32 on port: {port}")
        except Exception as e:
            self.get_logger().error(f"Failed to connect to serial port {port}: {e}")
            self.ser = None

        self.latest_state = 'NORMAL'
        
        self.subscription = self.create_subscription(
            RiskScore,
            '/safety/risk_score',
            self.risk_callback,
            10
        )
        
        # Stream the current state to the ESP32 every 0.2 seconds
        self.timer = self.create_timer(0.2, self.send_serial_command)

    def risk_callback(self, msg):
        self.latest_state = msg.safety_state

    def send_serial_command(self):
        if self.ser and self.ser.is_open:
            cmd = f"{self.latest_state}\n"
            try:
                self.ser.write(cmd.encode('utf-8'))
            except Exception as e:
                self.get_logger().error(f"Serial write error: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = ESP32WatchdogNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.ser and node.ser.is_open:
            node.ser.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
