# ros2_aruco

ROS2 Wrapper for OpenCV Aruco Marker Tracking

This package depends on a recent version of OpenCV python bindings and the `transforms3d` library:

```
pip3 install opencv-contrib-python transforms3d
```

## ROS2 API for the ros2_aruco Node

This node locates Aruco markers in images and publishes their . It supports Canonical Aruco markers, ChArUco diamond markers, and ChArUco boards, which can be selected via the `marker_type` parameter.

### Subscribed Topics:
* `/camera/image_raw` (`sensor_msgs.msg.Image`) - Receives raw image data from the camera.
* `/camera/camera_info` (`sensor_msgs.msg.CameraInfo`) - Receives camera calibration data.

### Published Topics:
* `/items` (`optimus_msgs.msg.ItemArray`) - Publishes detected marker data, including their IDs, poses, and additional metadata like position, orientation, and color.
* `/item_markers` (`visualization_msgs.msg.MarkerArray`) - Publishes a MarkerArray for RViz visualization of detected markers as 3D objects.

### Parameters:
* `marker_size` - Size of the markers in meters (default: `0.0625`).
* `aruco_dictionary_id` - The dictionary used to generate markers (default: `DICT_5X5_250`).
* `image_topic` - Image topic to subscribe to (default: `/camera/image_raw`).
* `camera_info_topic` - Camera info topic to subscribe to (default: `/camera/camera_info`).
* `camera_frame` - Camera optical frame to use (default: the frame ID provided by the camera info message).
* `marker_type` - Specifies the type of marker to detect. Valid options include:
    - `Canonical`: Standard Aruco markers.
    - `ChArUcoDiamond`: ChArUco diamond markers (composed of four Aruco markers).
    - `ChArUcoBoard`: ChArUco boards, a grid of Aruco markers with interpolated corner points.

## Running Marker Detection

1. **Using the launch file** - parameters will be loaded from _aruco_parameters.yaml_:
```
ros2 launch ros2_aruco aruco_recognition.launch.py
```

2. **As a single ROS 2 node** - you can specify parameter values at startup by adding `--ros-args -p`:
```
ros2 run ros2_aruco aruco_node --ros-args -p marker_size:=0.05 -p marker_type:=ChArUcoDiamond
```

## Generating Marker Images

To generate Aruco marker images, use the following command:

```
ros2 run ros2_aruco aruco_generate_marker
```

Pass the `-h` flag for usage information:

```
usage: aruco_generate_marker [-h] [--id ID] [--size SIZE] [--dictionary]

Generate a .png image of a specified marker.

optional arguments:
  -h, --help     Show this help message and exit.
  --id ID        Marker ID to generate (default: 1).
  --size SIZE    Side length in pixels (default: 200).
  --dictionary   Dictionary to use. Valid options include:
                 DICT_4X4_100, DICT_4X4_1000,
                 DICT_4X4_250, DICT_4X4_50, DICT_5X5_100, DICT_5X5_1000, DICT_5X5_250,
                 DICT_5X5_50, DICT_6X6_100, DICT_6X6_1000, DICT_6X6_250, DICT_6X6_50,
                 DICT_7X7_100, DICT_7X7_1000, DICT_7X7_250, DICT_7X7_50, DICT_ARUCO_ORIGINAL
                 (default: DICT_5X5_250).
```