import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


def main():
    rclpy.init()
    node = Node("a200_ramp_test")

    publisher = node.create_publisher(
        Float64MultiArray,
        "/a200_safe_controller/commands",
        10,
    )

    try:
        # Начальный переход: от 0 до +20% за 2 секунды.
        start = time.monotonic()

        while time.monotonic() - start < 4.0:
            msg = Float64MultiArray()
            msg.data = [20.0, 20.0, 2.0]

            publisher.publish(msg)
            time.sleep(0.2)

        # Второй переход: от +20% до -20% за 4 секунды.
        start = time.monotonic()

        while time.monotonic() - start < 5.0:
            msg = Float64MultiArray()
            msg.data = [-20.0, -20.0, 4.0]

            publisher.publish(msg)
            time.sleep(0.2)

    finally:
        # Явно отправляем нулевую команду.
        msg = Float64MultiArray()
        msg.data = [0.0, 0.0, 0.0]
        publisher.publish(msg)

        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()