"""
This node detects Aruco markers in images and publishes their IDs, poses, and additional information. It supports three types of markers: 
Canonical Aruco markers, ChArUco diamond markers, and ChArUco boards. The type of marker to detect is specified via the `marker_type` parameter.

Subscriptions:
   /camera/image_raw (sensor_msgs.msg.Image)
      - Subscribes to the raw image stream from the camera.
   /camera/camera_info (sensor_msgs.msg.CameraInfo)
      - Subscribes to the camera calibration data.

Published Topics:
   /items (optimus_msgs.msg.ItemArray)
      - Publishes an array of detected markers, including their IDs, poses, and additional metadata like position, orientation, and color.
   /item_markers (visualization_msgs.msg.MarkerArray)
      - Publishes a MarkerArray for RViz visualization of detected markers as 3D objects.

Parameters:
   marker_size (float)
      - Size of the Aruco markers in meters (default: 0.0625).
   aruco_dictionary_id (string)
      - Dictionary used for detecting Aruco markers (default: DICT_5X5_250).
   image_topic (string)
      - The image topic to subscribe to for input images (default: /camera/image_raw).
   camera_info_topic (string)
      - The camera info topic for receiving camera calibration data (default: /camera/camera_info).
   camera_frame (string)
      - The frame of reference for the camera (default: determined by camera_info message).
   marker_type (enum)
      - Specifies the type of markers to detect. Can be one of the following values:
        - `Canonical`: Standard Aruco markers.
        - `ChArUcoDiamond`: ChArUco diamond markers (composed of four Aruco markers).
        - `ChArUcoBoard`: ChArUco boards, a grid of Aruco markers with interpolated corner points.

Features:
   - Detects standard Aruco markers and publishes their IDs and poses.
   - Detects ChArUco diamond markers and publishes a single item for the diamond, containing all four IDs.
   - Detects ChArUco boards and publishes the interpolated corner poses and IDs.
   - Publishes transforms for each detected marker to allow visualization in tools like RViz.
   - Publishes MarkerArray messages for easy visualization of detected markers as 3D objects in RViz.
"""
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rcl_interfaces.msg import ParameterDescriptor, ParameterType
from enum import Enum
from cv_bridge import CvBridge
import numpy as np
import cv2
import tf_transformations
from sensor_msgs.msg import CameraInfo, Image
from geometry_msgs.msg import Pose, TransformStamped
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA
from optimus_msgs.msg import ItemArray, Item  # Importing from optimus_msgs
import tf2_ros

class MarkerType(Enum):
    Canonical = 1
    ChArUcoBoard = 2
    ChArUcoDiamond = 3

class ArucoNode(rclpy.node.Node):
    def __init__(self):
        super().__init__("aruco_node")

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
                description="Image topic to subscribe to.",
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

        # Declare marker_type parameter with enum values
        self.declare_parameter(
            name="marker_type",
            value="Canonical",
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_STRING,
                description="Marker type: Canonical, ChArUcoBoard, ChArUcoDiamond.",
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

        # Fetch parameter values
        self.marker_size = self.get_parameter("marker_size").get_parameter_value().double_value
        dictionary_id_name = self.get_parameter("aruco_dictionary_id").get_parameter_value().string_value
        marker_type_str = self.get_parameter("marker_type").get_parameter_value().string_value
        self.marker_type = MarkerType[marker_type_str]  # Convert string to MarkerType enum

        self.camera_frame = self.get_parameter("camera_frame").get_parameter_value().string_value
        image_topic = self.get_parameter("image_topic").get_parameter_value().string_value
        info_topic = self.get_parameter("camera_info_topic").get_parameter_value().string_value

        # Define QoS profiles
        qos_sub_profile = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE
        )
        
        qos_pub_profile = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        # Dictionary ID validation
        try:
            dictionary_id = cv2.aruco.__getattribute__(dictionary_id_name)
            if not isinstance(dictionary_id, int):
                raise AttributeError
        except AttributeError:
            self.get_logger().error(f"Invalid aruco_dictionary_id: {dictionary_id_name}")
            return

        self.aruco_dictionary = cv2.aruco.getPredefinedDictionary(dictionary_id)
        self.aruco_parameters = cv2.aruco.DetectorParameters()
        self.bridge = CvBridge()

        # Publishers and Subscribers with QoS profiles
        self.info_sub = self.create_subscription(CameraInfo, info_topic, self.info_callback, qos_sub_profile)
        self.image_sub = self.create_subscription(Image, image_topic, self.image_callback, qos_sub_profile)
        self.items_pub = self.create_publisher(ItemArray, "items", qos_pub_profile)
        self.markers_pub = self.create_publisher(MarkerArray, "item_markers", qos_pub_profile)

        # Set up fields for camera parameters
        self.info_msg = None
        self.intrinsic_mat = None
        self.distortion = None

        # TF broadcaster
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

    def info_callback(self, info_msg):
        self.info_msg = info_msg
        self.intrinsic_mat = np.reshape(np.array(info_msg.k), (3, 3))
        self.distortion = np.array(info_msg.d)
        self.destroy_subscription(self.info_sub)

    def image_callback(self, img_msg):
        if self.info_msg is None:
            self.get_logger().warn("No camera info has been received!")
            return

        cv_image = self.bridge.imgmsg_to_cv2(img_msg, desired_encoding="mono8")
        item_array = ItemArray()
        marker_array = MarkerArray()

        item_array.header.frame_id = self.camera_frame or self.info_msg.header.frame_id
        item_array.header.stamp = img_msg.header.stamp

        # Handle marker type detection based on the marker_type parameter
        if self.marker_type == MarkerType.Canonical:
            self.detect_aruco_markers(cv_image, item_array, marker_array, img_msg)
        elif self.marker_type == MarkerType.ChArUcoDiamond:
            self.detect_charuco_diamond_markers(cv_image, item_array, marker_array, img_msg)
        elif self.marker_type == MarkerType.ChArUcoBoard:
            self.detect_charuco_board_markers(cv_image, item_array, marker_array, img_msg)

        # Publish detected items and markers
        self.items_pub.publish(item_array)
        self.markers_pub.publish(marker_array)

    def detect_aruco_markers(self, cv_image, item_array, marker_array, img_msg):
        corners, marker_ids, rejected = cv2.aruco.detectMarkers(cv_image, self.aruco_dictionary, parameters=self.aruco_parameters)
        if marker_ids is not None:
            rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(corners, self.marker_size, self.intrinsic_mat, self.distortion)
            for i, marker_id in enumerate(marker_ids):
                item = self.create_item(marker_id[0], corners[i], tvecs[i], rvecs[i], img_msg)
                item_array.items.append(item)

                marker = self.create_marker(marker_id[0], item, img_msg)
                marker_array.markers.append(marker)

                self.publish_transform(item, marker_id[0], img_msg)

    def detect_charuco_diamond_markers(self, cv_image, item_array, marker_array, img_msg):
        # Detect standard ArUco markers
        corners, marker_ids, rejected = cv2.aruco.detectMarkers(cv_image, self.aruco_dictionary, parameters=self.aruco_parameters)
        
        # Detect ChArUco diamonds from the detected ArUco markers
        diamond_corners, diamond_ids = cv2.aruco.detectCharucoDiamond(cv_image, corners, marker_ids, self.marker_size / 2, self.intrinsic_mat, self.distortion)
        
        if diamond_ids is not None:
            # Estimate pose for each detected diamond marker
            rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(diamond_corners, self.marker_size, self.intrinsic_mat, self.distortion)
            
            # Process each detected diamond
            for i, diamond_id in enumerate(diamond_ids):
                diamond_name = f"Diamond_{diamond_id[0]}_{diamond_id[1]}_{diamond_id[2]}_{diamond_id[3]}"
                
                # Create item for the diamond marker with the pose information
                item = self.create_item(diamond_name, diamond_corners[i], tvecs[i], rvecs[i], img_msg, is_diamond=True)
                item_array.items.append(item)

                # Create marker for visualization
                marker = self.create_marker(diamond_name, item, img_msg)
                marker_array.markers.append(marker)

                # Publish transform for RViz visualization
                self.publish_transform(item, diamond_name, img_msg)


    def detect_charuco_board_markers(self, cv_image, item_array, marker_array, img_msg):
        # Assuming you have a ChArUco board detection logic
        # For simplicity, we assume you have already defined your ChArUco board parameters
        # You can define your board size, square size, and marker size when initializing the board
        charuco_board = cv2.aruco.CharucoBoard_create(5, 7, 0.04, 0.02, self.aruco_dictionary)  # Example size
        corners, ids, rejected = cv2.aruco.detectMarkers(cv_image, self.aruco_dictionary, parameters=self.aruco_parameters)
        if ids is not None:
            _, charuco_corners, charuco_ids = cv2.aruco.interpolateCornersCharuco(corners, ids, cv_image, charuco_board)
            if charuco_ids is not None:
                rvec, tvec = cv2.aruco.estimatePoseCharucoBoard(charuco_corners, charuco_ids, charuco_board, self.intrinsic_mat, self.distortion)
                item = self.create_item(f"ChArUcoBoard_{charuco_ids.flatten()}", charuco_corners, tvec, rvec, img_msg)
                item_array.items.append(item)

                marker = self.create_marker(f"ChArUcoBoard_{charuco_ids.flatten()}", item, img_msg)
                marker_array.markers.append(marker)

                self.publish_transform(item, f"ChArUcoBoard_{charuco_ids.flatten()}", img_msg)

    def create_item(self, marker_id, corners, tvec, rvec, img_msg, is_diamond=False):
        item = Item()
        item.id = marker_id if not is_diamond else -1  # Use -1 for diamonds since it is not a single ID
        item.pose.position.x = tvec[0][0]
        item.pose.position.y = tvec[0][1]
        item.pose.position.z = tvec[0][2]

        rot_matrix = np.eye(4)
        rot_matrix[0:3, 0:3] = cv2.Rodrigues(np.array(rvec[0]))[0]
        quat = tf_transformations.quaternion_from_matrix(rot_matrix)

        item.pose.orientation.x = quat[0]
        item.pose.orientation.y = quat[1]
        item.pose.orientation.z = quat[2]
        item.pose.orientation.w = quat[3]

        item.name = f"Marker_{marker_id}" if not is_diamond else f"Diamond_{marker_id}"
        item.confidence = 1.0
        item.color = ColorRGBA(1.0, 0.0, 0.0, 1.0)
        item.pixel.x = corners[0][0][0]
        item.pixel.y = corners[0][0][1]

        return item

    def create_marker(self, marker_id, item, img_msg):
        marker = Marker()
        marker.header.frame_id = self.camera_frame or img_msg.header.frame_id
        marker.header.stamp = img_msg.header.stamp
        marker.ns = "aruco_marker"
        marker.id = marker_id if isinstance(marker_id, int) else hash(marker_id)  # Use hash for diamond names
        marker.type = Marker.CUBE
        marker.action = Marker.ADD
        marker.pose = item.pose
        marker.scale.x = self.marker_size
        marker.scale.y = self.marker_size
        marker.scale.z = 0.01
        marker.color = ColorRGBA(0.0, 1.0, 0.0, 1.0)
        marker.lifetime = rclpy.duration.Duration(seconds=0.5).to_msg()
        return marker

    def publish_transform(self, item, marker_id, img_msg):
        transform = TransformStamped()
        transform.header.stamp = img_msg.header.stamp
        transform.header.frame_id = self.camera_frame or img_msg.header.frame_id
        transform.child_frame_id = f"aruco_marker_{marker_id}"
        transform.transform.translation.x = item.pose.position.x
        transform.transform.translation.y = item.pose.position.y
        transform.transform.translation.z = item.pose.position.z
        transform.transform.rotation = item.pose.orientation
        self.tf_broadcaster.sendTransform(transform)

def main():
    rclpy.init()
    node = ArucoNode()
    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
