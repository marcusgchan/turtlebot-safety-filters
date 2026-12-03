"""ROS 2 node: publishes /robot_pose (PoseStamped) from the map -> base_link tf.

Needs a localisation stack already publishing that transform (map_server + amcl, or any
other localiser). hj_filter's reach_filter_node (turtlebot-hj-safety-filter repo) subscribes
to /robot_pose; this node is the only thing bridging it to our own localisation.
"""
import rclpy
import rclpy.time
import tf2_ros
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from tf2_ros import TransformException


class RobotPosePublisher(Node):
    def __init__(self):
        super().__init__("robot_pose_publisher")
        self.declare_parameter("update_rate", 30.0)
        self.declare_parameter("source_frame_id", "base_link")
        self.declare_parameter("target_frame_id", "map")
        self.declare_parameter("pose_topic", "/robot_pose")

        self.source_frame_id = self.get_parameter("source_frame_id").value
        self.target_frame_id = self.get_parameter("target_frame_id").value
        self.pose_pub = self.create_publisher(PoseStamped, self.get_parameter("pose_topic").value, 10)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_timer(1.0 / float(self.get_parameter("update_rate").value), self.on_timer)

    def on_timer(self):
        try:
            transform = self.tf_buffer.lookup_transform(self.target_frame_id, self.source_frame_id, rclpy.time.Time())
        except TransformException as e:
            self.get_logger().warn(f"Could not transform pose: {e}", throttle_duration_sec=5.0)
            return
        pose = PoseStamped()
        pose.header.stamp = transform.header.stamp
        pose.header.frame_id = self.target_frame_id
        pose.pose.position.x = transform.transform.translation.x
        pose.pose.position.y = transform.transform.translation.y
        pose.pose.position.z = transform.transform.translation.z
        pose.pose.orientation = transform.transform.rotation
        self.pose_pub.publish(pose)


def main():
    rclpy.init()
    node = RobotPosePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
