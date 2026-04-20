#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from pynput import keyboard
import threading
import time

class KeyboardTeleop(Node):
    def __init__(self):
        super().__init__('keyboard_teleop_hold')
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.linear_speed = 1.0
        self.angular_speed = 0.5
        self.active_keys = set()
        self.running = True
        self.timer = threading.Thread(target=self.publish_loop)
        self.timer.start()
        listener = keyboard.Listener(on_press=self.on_press, on_release=self.on_release)
        listener.start()

    def publish_loop(self):
        rate = self.create_rate(100)  # 100 Hz
        while rclpy.ok() and self.running:
            twist = Twist()

            # Logic for pressed keys
            if 'w' in self.active_keys:
                twist.linear.x = self.linear_speed
            elif 's' in self.active_keys:
                twist.linear.x = -self.linear_speed

            if 'a' in self.active_keys:
                twist.angular.z = self.angular_speed
            elif 'd' in self.active_keys:
                twist.angular.z = -self.angular_speed

            # Only publish if something is moving
            if twist.linear.x != 0.0 or twist.angular.z != 0.0:
                self.publisher.publish(twist)
            else:
                # Send stop if no keys pressed
                self.publisher.publish(Twist())

            time.sleep(0.1)

    def on_press(self, key):
        try:
            k = key.char.lower()
            if k in ['w', 'a', 's', 'd']:
                self.active_keys.add(k)
            elif k == 'q':
                self.get_logger().info("Quitting teleop...")
                self.running = False
                rclpy.shutdown()
        except AttributeError:
            pass

    def on_release(self, key):
        try:
            k = key.char.lower()
            self.active_keys.discard(k)
        except AttributeError:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardTeleop()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
