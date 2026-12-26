import argparse
from pathlib import Path

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path as RosPath


class TrajectoryRecorder(Node):
    def __init__(self, output):
        super().__init__("trajectory_recorder")
        self.output = Path(output).expanduser()
        self.output.parent.mkdir(parents=True, exist_ok=True)

        self.subscription = self.create_subscription(
            RosPath, "/genz/trajectory", self.callback, 10
        )
        self.count = 0

        self.get_logger().info("Recording /genz/trajectory")
        self.get_logger().info(f"Output: {self.output}")

    def callback(self, msg):
        if not msg.poses:
            return

        with open(self.output, "w") as file:
            for pose in msg.poses:
                stamp = pose.header.stamp
                timestamp = stamp.sec + stamp.nanosec * 1e-9
                p = pose.pose.position
                q = pose.pose.orientation

                file.write(
                    f"{timestamp:.9f} "
                    f"{p.x:.9f} {p.y:.9f} {p.z:.9f} "
                    f"{q.x:.9f} {q.y:.9f} {q.z:.9f} {q.w:.9f}\n"
                )

        self.count = len(msg.poses)

    def destroy_node(self):
        self.get_logger().info(f"Final saved pose count: {self.count}")
        super().destroy_node()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--output",
        default="~/odometry_assignment/results/genz_icp_trajectory.tum"
    )
    args = parser.parse_args()

    rclpy.init()
    node = TrajectoryRecorder(args.output)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
