# ROS 2 Assignment: Face Detection with Image Topics & Custom Messages

**Course:** Design of Mechatronics systems(Lab 4)
**ROS 2 distribution:** Jazzy (Ubuntu 24.04)

A ROS 2 package (Python, `rclpy`) that builds a simple image-processing pipeline: one node publishes frames from a webcam, a second node detects faces with OpenCV, draws bounding boxes, and publishes both the annotated image and the detections as a **custom message** (`BBox` / `BBoxArray`) with a bonus estimated 3D `geometry_msgs/Pose`.

## Team

| Name | ID |
|------|----|
| Youssif Ahmed | 9522 |
| Yahia Haythem | 9613 |
| Adham Ramadan | 9598 |

## Repository contents
```
lab4_detection/
├── README.md
├── CMakeLists.txt
├── package.xml
├── msg/
│   ├── BBox.msg                      # one detection (pixels + bonus Pose)
│   └── BBoxArray.msg                 # header + BBox[] boxes
├── lab4_nodes/                       # Python module with the node code
│   ├── __init__.py
│   ├── image_publisher_node.py       # webcam -> /image_raw
│   └── detector_node.py              # /image_raw -> detections
├── scripts/
│   ├── image_publisher               # executable wrappers
│   └── detector
├── launch/
│   └── detection.launch.py           # publisher + detector + rqt_image_view
└── docs/                             # screenshots / video of the results
```

---

## Nodes and topics

| Node | Executable | Subscribes | Publishes |
|------|------------|------------|-----------|
| Image publisher | `image_publisher` | – | `/image_raw` |
| Face detector | `detector` | `/image_raw` | `/image_with_detection`, `/raw_detection` |

| Topic | Message type | Purpose |
|-------|--------------|---------|
| `/image_raw` | `sensor_msgs/Image` (`bgr8`) | Input frames from the webcam |
| `/image_with_detection` | `sensor_msgs/Image` (`bgr8`) | Frame with green bounding boxes and distance labels |
| `/raw_detection` | `lab4_detection/BBoxArray` | List of detected bounding boxes |

## Custom messages

**`msg/BBox.msg`**
```
float64 x          # top-left corner, pixels
float64 y
float64 w          # width, pixels
float64 h          # height, pixels
geometry_msgs/Pose pose   # BONUS: estimated 3D pose in the camera optical frame
```

**`msg/BBoxArray.msg`**
```
std_msgs/Header header    # copied from the image (same stamp and frame_id)
BBox[] boxes
```

Inspect them after building:
```bash
ros2 interface show lab4_detection/msg/BBox
ros2 interface show lab4_detection/msg/BBoxArray
```

---

## How it works

### Image publisher (`image_publisher_node.py`)
- Opens the webcam with OpenCV using the V4L2 backend and requests **MJPG** compressed frames (much higher frame rate than raw video over USB).
- A background thread reads frames as fast as the camera delivers them and publishes each one as a `sensor_msgs/Image` with encoding `bgr8`.
- `/image_raw` uses **best-effort QoS, depth 1**, so stale frames are dropped instead of queued.

### Detector (`detector_node.py`)
1. Receives a frame and converts the raw bytes into a NumPy array.
2. Downscales it to `detect_width` pixels wide (default 320) for speed.
3. Converts to grayscale, applies histogram equalization, and runs the **Haar cascade** face detector (`detectMultiScale`).
4. Scales the boxes back to the original resolution.
5. For every face builds a `BBox`, including the estimated pose (see below).
6. Draws the boxes and the distance on the image and publishes it on `/image_with_detection`.
7. Publishes all boxes of the frame as one `BBoxArray` on `/raw_detection`.

### Bonus: estimated pose (pinhole camera model)
```
Z = f · W / w_px              (distance from the camera)
X = (cx - img_w/2) · Z / f    (right of the image centre)
Y = (cy - img_h/2) · Z / f    (below the image centre)
```
`f` is the focal length in pixels, `W` the real face width, `w_px` the box width and `(cx, cy)` the box centre. The result is in the camera **optical frame** (x right, y down, z forward). Orientation is the identity quaternion (not estimated).

---

## Dependencies

```bash
sudo apt update
sudo apt install ros-jazzy-rqt-image-view ros-jazzy-rosidl-default-generators \
  python3-opencv opencv-data python3-numpy
```

`opencv-data` provides the Haar cascade file used by the detector:
`/usr/share/opencv4/haarcascades/haarcascade_frontalface_default.xml`

## Build


```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/Youssif-Ahmed/design_lab_assignment4
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select lab4_detection --symlink-install
source install/setup.bash
```

> Every new terminal needs `source ~/ros2_ws/install/setup.bash` before running the commands below.

---

## How to run

### Launch everything (camera + detector + viewer)
```bash
ros2 launch lab4_detection detection.launch.py
```
This starts both nodes and opens `rqt_image_view` on `/image_with_detection`. Use a different camera with:
```bash
ros2 launch lab4_detection detection.launch.py source:=1
```

### Or run the nodes separately (two terminals)
```bash
ros2 run lab4_detection image_publisher
ros2 run lab4_detection detector
```
and view the result with:
```bash
ros2 run rqt_image_view rqt_image_view     # select /image_with_detection
```

### Parameters

| Node | Parameter | Default | Description |
|------|-----------|---------|-------------|
| `image_publisher` | `source` | `0` | Camera index (`ls /dev/video*`) |
| `image_publisher` | `width`, `height` | `640`, `480` | Requested camera resolution |
| `image_publisher` | `frame_id` | `camera_optical_frame` | Frame label in the message header |
| `detector` | `detect_width` | `320` | Frame width used for detection (smaller = faster) |
| `detector` | `focal_length_px` | `600.0` | Camera focal length in pixels (for the pose) |
| `detector` | `object_width_m` | `0.16` | Assumed real face width in metres (for the pose) |

Example:
```bash
ros2 run lab4_detection image_publisher --ros-args -p source:=1 -p width:=1280 -p height:=720
ros2 run lab4_detection detector --ros-args -p detect_width:=480
```

---

## Testing and validation

```bash
# Topics exist
ros2 topic list

# Frame rates
ros2 topic hz /image_raw
ros2 topic hz /image_with_detection

# Bounding boxes in real time (a face must be in view)
ros2 topic echo /raw_detection

# Topic graph
rqt_graph
```

Example output of `/raw_detection` with one face in view:
```
header:
  stamp: {sec: 1765667000, nanosec: 123456789}
  frame_id: camera_optical_frame
boxes:
- x: 320.0
  y: 160.0
  w: 200.0
  h: 200.0
  pose:
    position: {x: 0.02, y: -0.01, z: 0.48}
    orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
```

## Results

Screenshots / video of the detection in `rqt_image_view`:

| Face detected | Distance estimate |
|---------------|-------------------|
| ![detection](docs/detection.png) | ![echo](docs/raw_detection.png) |

---

