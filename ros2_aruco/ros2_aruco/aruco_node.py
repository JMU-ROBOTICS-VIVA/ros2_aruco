"""
This node detects Aruco markers in images and publishes their IDs, poses, and additional information as Items and MArkers.
It supports three types of markers: Canonical Aruco markers, ChArUco diamond markers, and ChArUco boards.
The type of marker to detect is specified via the `marker_type` parameter.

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
      - Dictionary used for detecting Aruco markers (default: DICT_6X6_250).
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
from geometry_msgs.msg import Pose, TransformStamped, Point32
from visualization_msgs.msg import Marker, MarkerArray
from vision_msgs.msg import BoundingBox2D, Pose2D, Point2D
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
            value="DICT_6X6_250",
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
                description="Marker type: Canonical, ChArUcoDiamond, ChArUcoBoard.",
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

        # Create a publisher for annotated image
        self.annotated_image_pub = self.create_publisher(Image, "aruco_annotated_image", 10)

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

        # Convert ROS Image message to OpenCV image
        cv_image = self.bridge.imgmsg_to_cv2(img_msg, desired_encoding="bgr8")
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

        # Publish the annotated image
        annotated_image_msg = self.bridge.cv2_to_imgmsg(cv_image, encoding="bgr8")
        annotated_image_msg.header.stamp = img_msg.header.stamp
        self.annotated_image_pub.publish(annotated_image_msg)

    def detect_aruco_markers(self, cv_image, item_array, marker_array, img_msg):
        corners, marker_ids, rejected = cv2.aruco.detectMarkers(cv_image, self.aruco_dictionary, parameters=self.aruco_parameters)
        if marker_ids is not None:
            # Draw detected markers on the image
            cv2.aruco.drawDetectedMarkers(cv_image, corners, marker_ids)
            
            rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(corners, self.marker_size, self.intrinsic_mat, self.distortion)
            for i, marker_id in enumerate(marker_ids):
                item = self.create_item(marker_id[0], f'ArUco-{marker_id[0]}', corners[i], tvecs[i], rvecs[i], img_msg)
                item_array.items.append(item)

                marker = self.create_marker(item, img_msg)
                marker_array.markers.append(marker)
                
                self.publish_transform(item, marker_id[0], img_msg)
                
                # Draw the axes for the detected diamond marker
                cv2.drawFrameAxes(cv_image, self.intrinsic_mat, self.distortion, rvecs[i], tvecs[i], 0.1)

    def detect_charuco_diamond_markers(self, cv_image, item_array, marker_array, img_msg):
        # Convert the image to grayscale
        gray_image = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)

        # Detect standard ArUco markers
        corners, marker_ids, rejected = cv2.aruco.detectMarkers(
            gray_image, self.aruco_dictionary, parameters=self.aruco_parameters
        )

        if marker_ids is not None and len(marker_ids) > 0:
            marker_ids = marker_ids.flatten()

            # Ensure marker size and square length are valid
            marker_length = self.marker_size  # Marker side length
            square_length = marker_length * 1.25  # ChArUco squares are larger than ArUco markers

            # Detect ChArUco diamonds
            diamond_corners, diamond_ids = cv2.aruco.detectCharucoDiamond(
                gray_image, corners, marker_ids, square_length / marker_length, 
                cameraMatrix=self.intrinsic_mat, distCoeffs=self.distortion
            )

            if diamond_ids is not None:
                # Draw the detected diamonds on the image
                cv2.aruco.drawDetectedDiamonds(cv_image, diamond_corners, diamond_ids)

                # Estimate the pose of the diamond markers
                rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(
                    diamond_corners, self.marker_size, self.intrinsic_mat, self.distortion
                )

                # Process each detected diamond
                for i, diamond_id in enumerate(diamond_ids):
                    # Flatten the diamond_id if it's a 2D array
                    flat_diamond_id = diamond_id.flatten()

                    # Ensure the diamond_id has 4 elements
                    if len(flat_diamond_id) == 4:
                        diamond_name = f"Diamond_{flat_diamond_id[0]}_{flat_diamond_id[1]}_{flat_diamond_id[2]}_{flat_diamond_id[3]}"

                        # Create item for the diamond marker
                        item = self.create_item(flat_diamond_id[0], diamond_name, diamond_corners[i], tvecs[i], rvecs[i], img_msg)
                        item_array.items.append(item)

                        # Create marker for visualization
                        marker = self.create_marker(item, img_msg)
                        marker_array.markers.append(marker)

                        # Publish transform for RViz visualization
                        self.publish_transform(item, diamond_name, img_msg)

                        # Draw the axes for the detected diamond marker
                        cv2.drawFrameAxes(cv_image, self.intrinsic_mat, self.distortion, rvecs[i], tvecs[i], 0.1)
                    else:
                        self.get_logger().warn(f"Diamond {i} has unexpected ID format: {diamond_id}")
            else:
                self.get_logger().warn("No ChArUco diamonds detected.")

    def detect_charuco_board_markers(self, cv_image, item_array, marker_array, img_msg):
        gray_image = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)

        # Detect ArUco markers in the image
        corners, marker_ids, rejected = cv2.aruco.detectMarkers(
            gray_image, self.aruco_dictionary, parameters=self.aruco_parameters
        )

        if marker_ids is not None and len(marker_ids) > 0:
            # Create the ChArUco board with the updated constructor
            charuco_board = cv2.aruco.CharucoBoard((5, 7), 0.04, 0.02, self.aruco_dictionary)

            # Interpolate ChArUco corners
            num_corners, charuco_corners, charuco_ids = cv2.aruco.interpolateCornersCharuco(
                corners, marker_ids, gray_image, charuco_board
            )

            if num_corners > 0:
                # Initialize rvec and tvec for pose estimation
                rvec = np.zeros((3, 1), dtype=np.float64)
                tvec = np.zeros((3, 1), dtype=np.float64)

                # Estimate the pose of the Charuco board
                retval, rvec, tvec = cv2.aruco.estimatePoseCharucoBoard(
                    charuco_corners, charuco_ids, charuco_board, 
                    self.intrinsic_mat, self.distortion, rvec, tvec
                )

                if retval:
                    # Draw the pose axes on the image
                    # Adjust axis size based on the board size or the scene
                    axis_size = 0.1
                    cv2.drawFrameAxes(cv_image, self.intrinsic_mat, self.distortion, rvec, tvec, axis_size)

                    # Publish data for each detected corner
                    for i, charuco_id in enumerate(charuco_ids):
                        item = self.create_item(
                            charuco_id[0], f"ChArUco_{charuco_id[0]}", 
                            charuco_corners[i], tvec, rvec, img_msg
                        )
                        item_array.items.append(item)
                        marker = self.create_marker(item, img_msg)
                        marker_array.markers.append(marker)

                    self.publish_transform(item, f"ChArUco_{charuco_id[0]}", img_msg)
                else:
                    self.get_logger().warn("Pose estimation for ChArUco board failed.")

    def create_item(self, marker_id, name, corners, tvec, rvec, img_msg):
        item = Item()
        item.id = int(marker_id)
        
        # Reshape tvec if necessary
        if tvec is not None and tvec.shape == (3, 1):
            tvec = tvec.reshape(1, 3)

        item.pose.position.x = tvec[0][0]
        item.pose.position.y = tvec[0][1]
        item.pose.position.z = tvec[0][2]

        # Reshape rvec if necessary
        if rvec is not None and rvec.shape == (3, 1):
            rvec = rvec.reshape(1, 3)

        # Convert rvec to quaternion
        rot_matrix = np.eye(4)
        rot_matrix[0:3, 0:3] = cv2.Rodrigues(np.array(rvec[0]))[0]
        quat = tf_transformations.quaternion_from_matrix(rot_matrix)

        item.pose.orientation.x = quat[0]
        item.pose.orientation.y = quat[1]
        item.pose.orientation.z = quat[2]
        item.pose.orientation.w = quat[3]

        item.name = name
        item.confidence = 1.0  # Assuming full confidence
        item.color = ColorRGBA(r=0.0, g=1.0, b=1.0, a=1.0) # Cyan color
        
        # Handle both types of corners (ChArUco board and ArUco markers)
        if len(corners) == 1:
            # For ChArUco board
            item.pixel = Point32(x=float(corners[0][0]), y=float(corners[0][1]), z=0.0)
        else:
            # For standard ArUco markers
            item.pixel = Point32(x=float(corners[0][0][0]), y=float(corners[0][0][1]), z=0.0)
        # Fill in additional item fields
        item.weight = 0.0  # Example weight in grams, adjust as needed

        # Euler angles (yaw, pitch, roll) computed from rotation matrix
        rpy = tf_transformations.euler_from_matrix(rot_matrix)
        item.euler_angles.yaw = rpy[0]
        item.euler_angles.pitch = rpy[1]
        item.euler_angles.roll = rpy[2]

        # Dimensions (width, height, depth)
        item.dimensions.width = self.marker_size
        item.dimensions.height = self.marker_size
        item.dimensions.depth = 0.001  # Thin Aruco marker assumed

        # Populate pixel and bounding box information
        item.pixel = Point32(x=float(corners[0][0][0]), y=float(corners[0][0][1]), z=0.0)
        
        # Compute bounding box from corners safely
        if len(corners) > 0:
            # Extract the x and y coordinates from the corners
            x_values = [corner[0][0] for corner in corners]
            y_values = [corner[0][1] for corner in corners]

            x_min = min(x_values)
            y_min = min(y_values)
            x_max = max(x_values)
            y_max = max(y_values)

            bbox_width = x_max - x_min
            bbox_height = y_max - y_min

            # Populate BoundingBox2D
            bbox = BoundingBox2D()
            bbox.center = Pose2D()
            bbox.center.position = Point2D()
            bbox.center.position.x = x_min + bbox_width / 2
            bbox.center.position.y = y_min + bbox_height / 2
            bbox.size_x = float(bbox_width)
            bbox.size_y = float(bbox_height)

            item.bbox = bbox
        else:
            self.get_logger().warn(f"Invalid or insufficient corner points for marker {marker_id}")

        return item

    def create_marker(self, item, img_msg):
        marker = Marker()
        marker.header.frame_id = self.camera_frame or img_msg.header.frame_id
        marker.header.stamp = img_msg.header.stamp
        marker.id = item.id
        marker.type = Marker.CUBE
        marker.action = Marker.ADD
        marker.pose = item.pose
        marker.scale.x = self.marker_size
        marker.scale.y = self.marker_size
        marker.scale.z = 0.001
        marker.color = item.color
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
