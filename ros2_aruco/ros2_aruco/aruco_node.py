"""
This node locates Aruco AR markers in images and publishes their ids and poses.

Subscriptions:
   /camera/image_raw (sensor_msgs.msg.Image, raw transport)
   /camera/image_raw/compressed (sensor_msgs.msg.CompressedImage, compressed transport)
   /camera/camera_info (sensor_msgs.msg.CameraInfo)

Published Topics:
    /aruco_poses (geometry_msgs.msg.PoseArray)
       Pose of all detected markers (suitable for rviz visualization)

    /aruco_markers (ros2_aruco_interfaces.msg.ArucoMarkers)
       Provides an array of all poses along with the corresponding
       marker ids.

Parameters:
    marker_size - size of the markers in meters (default .0625)
    aruco_dictionary_id - dictionary that was used to generate markers
                          (default DICT_5X5_250)
    image_topic - base image topic (default /camera/image_raw)
    image_transport - raw or compressed (default raw); compressed mode appends
                      /compressed unless already present in image_topic
    camera_info_topic - camera info topic to subscribe to
                         (default /camera/camera_info)
    code_version - read-only version of this node
    code_sha256 - read-only SHA-256 of the module file at startup

Author: Nathan Sprague
Original version: 10/26/2020

"""

import hashlib
from pathlib import Path

import rclpy
import rclpy.node
from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy, qos_profile_sensor_data
from cv_bridge import CvBridge, CvBridgeError
import numpy as np
import cv2
from transforms3d.quaternions import mat2quat
from sensor_msgs.msg import CameraInfo
from sensor_msgs.msg import Image, CompressedImage
from geometry_msgs.msg import PoseArray, Pose
from ros2_aruco_interfaces.msg import ArucoMarkers
from rcl_interfaces.msg import ParameterDescriptor, ParameterType


CODE_VERSION = "1.1.0"


class ArucoNode(rclpy.node.Node):
    def __init__(self):
        super().__init__("aruco_node")

        # Record the source identity once at startup, independent of overlays.
        source_path = Path(__file__).resolve()
        code_sha256 = hashlib.sha256(source_path.read_bytes()).hexdigest()

        for name, value, description in (
            ("code_version", CODE_VERSION, "Version of the ArUco node."),
            ("code_sha256", code_sha256, "SHA-256 of the module file at startup."),
        ):
            self.declare_parameter(
                name=name,
                value=value,
                descriptor=ParameterDescriptor(
                    type=ParameterType.PARAMETER_STRING,
                    description=description,
                    read_only=True,
                ),
                ignore_override=True,
            )

        self.get_logger().info(f"ArUco node version: {CODE_VERSION}")
        self.get_logger().info(f"Source SHA-256: {code_sha256}")
        self.get_logger().info(f"Source file: {source_path}")

        # Declare and read parameters
        self.declare_parameter(
            name="marker_size",
            value=0.0625,
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_DOUBLE,
                description="Size of the markers in meters.",
            ),
        )

        self.declare_parameter(
            name="aruco_dictionary_id",
            value="DICT_5X5_250",
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_STRING,
                description="Dictionary that was used to generate markers.",
            ),
        )

        self.declare_parameter(
            name="image_topic",
            value="/camera/image_raw",
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_STRING,
                description="Base image topic; may include /compressed in compressed mode.",
            ),
        )

        self.declare_parameter(
            name="image_transport",
            value="raw",
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_STRING,
                description="Image transport: raw or compressed (set at startup).",
                read_only=True,
            ),
        )

        self.declare_parameter(
            name="camera_info_topic",
            value="/camera/camera_info",
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_STRING,
                description="Camera info topic to subscribe to.",
            ),
        )

        self.declare_parameter(
            name="camera_frame",
            value="",
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_STRING,
                description="Camera optical frame to use.",
            ),
        )

        self.marker_size = (
            self.get_parameter("marker_size").get_parameter_value().double_value
        )
        self.get_logger().info(f"Marker size: {self.marker_size}")

        dictionary_id_name = (
            self.get_parameter("aruco_dictionary_id").get_parameter_value().string_value
        )
        self.get_logger().info(f"Marker type: {dictionary_id_name}")

        image_topic = (
            self.get_parameter("image_topic").get_parameter_value().string_value
        )
        self.image_transport = self.get_parameter("image_transport").value
        if self.image_transport not in ("raw", "compressed"):
            raise ValueError("image_transport must be 'raw' or 'compressed'")

        if self.image_transport == "compressed":
            image_topic = image_topic.rstrip("/")
            if not image_topic.endswith("/compressed"):
                image_topic += "/compressed"
            image_msg_type = CompressedImage
        else:
            if image_topic.rstrip("/").endswith("/compressed"):
                raise ValueError(
                    "A /compressed image topic requires image_transport:=compressed"
                )
            image_msg_type = Image

        self.get_logger().info(f"Image transport: {self.image_transport}")
        self.get_logger().info(f"Image topic: {image_topic}")

        info_topic = (
            self.get_parameter("camera_info_topic").get_parameter_value().string_value
        )
        self.get_logger().info(f"Image info topic: {info_topic}")

        self.camera_frame = (
            self.get_parameter("camera_frame").get_parameter_value().string_value
        )

        # Make sure we have a valid dictionary id:
        try:
            dictionary_id = cv2.aruco.__getattribute__(dictionary_id_name)
            if type(dictionary_id) != type(cv2.aruco.DICT_5X5_100):
                raise AttributeError
        except AttributeError:
            self.get_logger().error(
                "bad aruco_dictionary_id: {}".format(dictionary_id_name)
            )
            options = "\n".join([s for s in dir(cv2.aruco) if s.startswith("DICT")])
            self.get_logger().error("valid options: {}".format(options))

        # Set up subscriptions
        self.info_sub = self.create_subscription(
            CameraInfo, info_topic, self.info_callback, qos_profile_sensor_data
        )

        # Prefer current frames to queued or retransmitted stale images.
        image_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.image_sub = self.create_subscription(
            image_msg_type, image_topic, self.image_callback, image_qos
        )

        # Set up publishers
        self.poses_pub = self.create_publisher(PoseArray, "aruco_poses", 10)
        self.markers_pub = self.create_publisher(ArucoMarkers, "aruco_markers", 10)

        # Set up fields for camera parameters
        self.info_msg = None
        self.intrinsic_mat = None
        self.distortion = None

        self.aruco_dictionary = cv2.aruco.Dictionary_get(dictionary_id)
        self.aruco_parameters = cv2.aruco.DetectorParameters_create()
        self.aruco_parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.get_logger().info("Corner refinement: SUBPIX")
        self.bridge = CvBridge()

    def info_callback(self, info_msg):
        self.info_msg = info_msg
        self.intrinsic_mat = np.reshape(np.array(self.info_msg.k), (3, 3))
        self.distortion = np.array(self.info_msg.d)
        # Assume that camera parameters will remain the same...
        self.destroy_subscription(self.info_sub)

    def image_callback(self, img_msg):
        if self.info_msg is None:
            self.get_logger().warn("No camera info has been received!")
            return

        try:
            if self.image_transport == "compressed":
                cv_image = self.bridge.compressed_imgmsg_to_cv2(
                    img_msg, desired_encoding="mono8"
                )
            else:
                cv_image = self.bridge.imgmsg_to_cv2(
                    img_msg, desired_encoding="mono8"
                )
        except (CvBridgeError, cv2.error) as exc:
            self.get_logger().warn(
                f"Unable to decode image: {exc}", throttle_duration_sec=5.0
            )
            return

        if cv_image is None or cv_image.size == 0:
            self.get_logger().warn("Empty image received", throttle_duration_sec=5.0)
            return
        markers = ArucoMarkers()
        pose_array = PoseArray()
        if self.camera_frame == "":
            markers.header.frame_id = self.info_msg.header.frame_id
            pose_array.header.frame_id = self.info_msg.header.frame_id
        else:
            markers.header.frame_id = self.camera_frame
            pose_array.header.frame_id = self.camera_frame

        markers.header.stamp = img_msg.header.stamp
        pose_array.header.stamp = img_msg.header.stamp

        corners, marker_ids, rejected = cv2.aruco.detectMarkers(
            cv_image, self.aruco_dictionary, parameters=self.aruco_parameters
        )
        if marker_ids is not None:
            if cv2.__version__ > "4.0.0":
                rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(
                    corners, self.marker_size, self.intrinsic_mat, self.distortion
                )
            else:
                rvecs, tvecs = cv2.aruco.estimatePoseSingleMarkers(
                    corners, self.marker_size, self.intrinsic_mat, self.distortion
                )
            for i, marker_id in enumerate(marker_ids):
                pose = Pose()
                pose.position.x = tvecs[i][0][0]
                pose.position.y = tvecs[i][0][1]
                pose.position.z = tvecs[i][0][2]

                rot_matrix = np.eye(4)
                rot_matrix[0:3, 0:3] = cv2.Rodrigues(np.array(rvecs[i][0]))[0]
                quat = mat44_to_quat_xyzw(rot_matrix)

                pose.orientation.x = quat[0]
                pose.orientation.y = quat[1]
                pose.orientation.z = quat[2]
                pose.orientation.w = quat[3]

                pose_array.poses.append(pose)
                markers.poses.append(pose)
                markers.marker_ids.append(marker_id[0])

            self.poses_pub.publish(pose_array)
            self.markers_pub.publish(markers)

def mat44_to_quat_xyzw(T):
    # source: https://docs.ros.org/en/jazzy/p/tf_transformations/#context
    mat33 = T[:3, :3] # matrice 4x4 to matrice 3x3 (remove the translation part)
    q = mat2quat(mat33)
    return [q[1], q[2], q[3], q[0]] # quaternion wxyz to quaternion xyzw

def main():
    rclpy.init()
    node = ArucoNode()
    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
