#!/usr/bin/env python3
"""HC-SR04 ultrasonic sensor on Raspberry Pi GPIO (real robot, Mission 2).

    /amr/range  sensor_msgs/Range, 25 Hz; inf = no echo (as ultrasonic_sim.py)

25 Hz (40 ms) is the fastest safe rate: with no echo the module holds its
echo pin high for about 38 ms and ignores a new trigger until then.

Each cycle publishes the echo of the previous trigger, then triggers again.
The echo edges are timed by lgpio in the kernel (nanosecond ticks), so
Python timing jitter does not enter the distance.

The echo pin gives 5 V: use a voltage divider to 3.3 V.  Pins are BCM
numbers: trigger GPIO11 (header pin 23), echo GPIO8 (header pin 24).  GPIO8
is SPI0 CE0: SPI must be off (dtparam=spi=off in /boot/firmware/config.txt).  gpio_chip: 0 on the Pi 4 and on the Pi 5 with a current kernel
(older Pi 5 kernels: 4).  Needs python3-lgpio.

Parameters: config/robot_hw.yaml.
"""

import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Range

try:
    import lgpio
except ImportError:
    lgpio = None

SPEED_OF_SOUND = 343.0           # m/s at 20 C


class HCSR04Driver(Node):
    def __init__(self):
        super().__init__('hcsr04_driver')
        p = self.declare_parameter
        chip = p('gpio_chip', 0).value
        self.trigger = p('trigger_pin', 11).value
        self.echo = p('echo_pin', 8).value
        rate = p('rate', 25.0).value
        self.min_range = p('min_range', 0.03).value
        self.max_range = p('max_range', 4.0).value
        self.fov = p('field_of_view', 0.26).value

        self.gpio = lgpio.gpiochip_open(chip)
        lgpio.gpio_claim_output(self.gpio, self.trigger, 0)
        lgpio.gpio_claim_alert(self.gpio, self.echo, lgpio.BOTH_EDGES)
        self.callback = lgpio.callback(self.gpio, self.echo, lgpio.BOTH_EDGES,
                                       self.on_edge)
        self.rise = None
        self.width = None                # echo pulse of the last trigger [ns]
        self.pub = self.create_publisher(Range, '/amr/range', 10)
        self.create_timer(1.0 / rate, self.on_timer)
        self.get_logger().info(
            f'HC-SR04 on gpiochip{chip}: trigger GPIO{self.trigger}, echo GPIO{self.echo}')

    def on_edge(self, chip, gpio, level, tick):
        if level == 1:
            self.rise = tick
        elif level == 0 and self.rise is not None:
            self.width = tick - self.rise
            self.rise = None

    def on_timer(self) -> None:
        distance = math.inf
        if self.width is not None:
            distance = self.width * 1e-9 * SPEED_OF_SOUND / 2.0
            if not self.min_range <= distance < self.max_range:
                distance = math.inf
        msg = Range(radiation_type=Range.ULTRASOUND, field_of_view=self.fov,
                    min_range=self.min_range, max_range=self.max_range,
                    range=float(distance))
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'ultrasonic_link'
        self.pub.publish(msg)

        self.width = self.rise = None
        lgpio.gpio_write(self.gpio, self.trigger, 1)
        time.sleep(10e-6)
        lgpio.gpio_write(self.gpio, self.trigger, 0)

    def close(self) -> None:
        self.callback.cancel()
        lgpio.gpiochip_close(self.gpio)


def main():
    if lgpio is None:
        print('hcsr04_driver: python3-lgpio is not installed (sudo apt install python3-lgpio)')
        return
    rclpy.init()
    node = HCSR04Driver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
