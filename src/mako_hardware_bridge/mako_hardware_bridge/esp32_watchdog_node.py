#!/usr/bin/env python3
import glob
import serial
import time
import rclpy
from rclpy.node import Node
from mako_safety_msgs.msg import RiskScore

def get_esp32_port():
    """Automatically scan for available ESP32 serial ports."""
    ports = glob.glob('/dev/ttyUSB*')
    for p in sorted(ports):
        try:
            s = serial.Serial(p, 115200, timeout=0.1)
            s.close()
            return p
        except (serial.SerialException, OSError):
            continue
    return None

class ESP32WatchdogNode(Node):
    def __init__(self):
        super().__init__('esp32_watchdog')

        target_port = get_esp32_port()
        if target_port:
            self.get_logger().info(f'Connected to ESP32 on {target_port}')
            try:
                self.ser = serial.Serial(target_port, 115200, timeout=0.1)
                # Release DTR and RTS lines so ESP32 boots cleanly out of reset
                self.ser.dtr = False
                self.ser.rts = False
                time.sleep(0.5)
            except Exception as e:
                self.get_logger().error(f'Failed to open serial port {target_port}: {e}')
                self.ser = None
        else:
            self.get_logger().warn('No ESP32 detected on /dev/ttyUSB*. Activating dry-run mode.')
            self.ser = None

        # Subscribe to safety risk state
        self.sub_risk = self.create_subscription(
            RiskScore,
            '/safety/risk_score',
            self.risk_callback,
            10
        )

        # 10Hz Heartbeat timer
        self.timer = self.create_timer(0.1, self.send_heartbeat)
        self.current_state = 'NORMAL'

    def risk_callback(self, msg):
        self.current_state = msg.safety_state
        self.get_logger().info(f'Received Safety State: {self.current_state}, Risk: {msg.risk_scalar:.2f}')

    def send_heartbeat(self):
        if self.ser and self.ser.is_open:
            try:
                cmd = f"{self.current_state}\n"
                self.ser.write(cmd.encode('utf-8'))
            except Exception as e:
                self.get_logger().error(f'Serial write error: {e}')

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
        rclpy.shutdown()

if __name__ == '__main__':
    main()
