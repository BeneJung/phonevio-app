# ROSBridge: the phone as a ROS 2 sensor

PhoneVIO publishes its camera, IMU and SLAM results as ROS 2 messages. ROS is not needed on the phone. There are three ways to get them onto a laptop:

| Way | On the laptop | Code |
|---|---|---|
| **Foxglove, live** | the Foxglove app opens `ws://<phone>:8765` | `FoxgloveServer.swift` |
| **rosbridge, live** | ROS 2 Humble or Jazzy with `rosbridge_server`; the phone connects to it and the topics become real ROS 2 topics | `ROSBridgeClient.swift` |
| **Bag file, offline** | a recording exported as a ROS 2 bag (MCAP); open it in Foxglove or play it with `ros2 bag play` | `ROSBagExport.swift`, `scripts/ros_export` |

Both live ways take their messages from one publisher (`ROSLivePublisher.swift`), which applies the rate limits. The bag export writes the same topics, frames and message bytes.

## Topics

| Topic | Type | frame_id | Live rate (default) |
|---|---|---|---|
| `/camera/image/compressed` | sensor_msgs/CompressedImage, grey JPEG, format `mono8; jpeg compressed mono8` | `camera_optical_frame` | at most 10 Hz |
| `/camera/camera_info` | sensor_msgs/CameraInfo (`plumb_bob`, R = I, P = [K 0]), sized for the sent image | `camera_optical_frame` | with each image |
| `/imu` | sensor_msgs/Imu: rad/s and m/s² (at rest +9.81 up); no orientation (`orientation_covariance[0] = -1`) | `imu_link` | at most 200 Hz |
| `/pose` | geometry_msgs/PoseStamped: pose of `camera_link` | `map` | at most 30 Hz |
| `/tf` | tf2_msgs/TFMessage: `map -> camera_link` | | with each pose |
| `/path` | nav_msgs/Path: the poses so far, thinned to at most 2000 | `map` | at most 1 Hz |
| `/tf_static` | tf2_msgs/TFMessage: `camera_link -> camera_optical_frame -> imu_link` | | once, latched |
| `/map_points` | sensor_msgs/PointCloud2, x y z float32, at most 200 000 points | `map` | at most 0.5 Hz, latched |

The bag export also has `/camera/image_raw` (mono8) with `--raw-images`. It writes every image, IMU sample and pose, with no rate limits.

## Frames

The axes follow REP 103 and the names REP 105.

```
map                    world, z up. Live: the SLAM world turned by setMapFromWorld (see below).
 └ camera_link         the camera as a body: x forward, y left, z up in the image
    └ camera_optical_frame   the same point with OpenCV axes: x right, y down, z forward
       └ imu_link      the IMU axes, from the calibration's T_imu_cam
```

`camera_link -> camera_optical_frame` is the usual fixed turn, q (x y z w) = (-0.5, 0.5, -0.5, 0.5).

**What `map` is:**
- **Live, visual-inertial:** after ORB-SLAM3's IMU initialisation its world already has z up, so keep `setMapFromWorld(.identity)`.
- **Live, monocular (and inertial before initialisation):** the world is the first camera's optical frame. `ROSLivePublisher.opticalWorldToMap` turns it so that z is the image's up.
- **Bag export:** by default the trajectory is turned to z up using the accelerometer. The origin is the first camera.
- **Scale:** monocular has an unknown scale.

**Stamps:**
- **Live:** you give each call the time since boot in ns (ARKit and Core Motion use this clock). Set `stampOffsetNs = ROSLivePublisher.uptimeToUnixOffsetNs()` so the stamps are Unix time, which ROS 2 on the laptop expects. Keep the phone and laptop clocks synced (both on NTP).
- **Bag:** the recording's own ns.

## Foxglove (live)

1. Phone and laptop must be on the same Wi-Fi. The app starts `FoxgloveServer` (port 8765) and shows its address (`FoxgloveServer.localAddresses()`).
2. On the laptop, open the **Foxglove desktop app**, then Open connection → Foxglove WebSocket → `ws://<phone-ip>:8765`. The web app at app.foxglove.dev is served over https, and browsers usually block plain `ws://` to another machine from an https page.
3. Panels to add:
   - **3D:** fixed frame `map`. Turn on `/tf`, `/path`, `/map_points`. For the camera frustum, give the camera_info topic in the image settings.
   - **Image:** `/camera/image/compressed`.
   - **Plot:** e.g. `/imu.linear_acceleration.z`.

How the server works:
- Messages go as ROS 2 CDR. Each channel carries its `ros2msg` definition, so Foxglove decodes them without ROS.
- The server sends `time`, so Foxglove's clock follows the data.
- Several laptops can connect at once. Each gets only the topics it subscribed to.
- A new subscriber gets `/tf_static` and the last `/map_points` at once.
- One subscription per channel and client, as the protocol says; a second one gets an error status.
- A connection without the `foxglove.websocket.v1` subprotocol gets HTTP 400 and is closed. One that has not finished the handshake after 10 s is closed too.

## rosbridge with ROS 2 Humble or Jazzy (live)

On the laptop:

```bash
sudo apt install ros-$ROS_DISTRO-rosbridge-server ros-$ROS_DISTRO-compressed-image-transport
source /opt/ros/$ROS_DISTRO/setup.bash
ros2 launch rosbridge_server rosbridge_websocket_launch.xml      # listens on port 9090
```

In the app, connect `ROSBridgeClient` to `ws://<laptop-ip>:9090`. The topics then show up on the laptop:

```bash
ros2 topic list                       # /camera/image/compressed /imu /pose /tf /tf_static ...
ros2 topic hz /imu
ros2 topic echo /pose
rviz2                                 # Fixed Frame: map; add TF, Path (/path), PointCloud2 (/map_points),
                                      # Image (topic /camera/image, transport "compressed")
ros2 bag record -s mcap /imu /camera/image/compressed /camera/camera_info /tf /tf_static /pose
# raw images for nodes that want sensor_msgs/Image:
ros2 run image_transport republish compressed raw --ros-args \
    -r in/compressed:=/camera/image/compressed -r out:=/camera/image_raw
```

How the client works:
- It advertises each topic as `pkg/msg/Type`, with `latch: true` for `/tf_static` and `/map_points`. rosbridge then offers those two as transient local, so late subscribers still get them.
- It publishes messages as JSON. `uint8[]` fields (image and cloud data) are base64, and float fields are always written as JSON floats, because rclpy rejects an integer there.
- If the connection drops, it reconnects every 2 s, advertises again and resends the latched messages. Messages sent during the gap are lost.

rosbridge's JSON costs more than Foxglove's binary CDR, on the wire and in rosbridge's Python on the laptop. If you only want to look at the data, Foxglove is the lighter way. Use rosbridge when ROS 2 nodes, RViz2 or `ros2 bag` should get the data.

## Offline: bag export

```bash
scripts/ros_export/build.sh /tmp/ros_export
/tmp/ros_export code/runs/<rec> out.mcap --trajectory code/runs/<rec>/f_inertial.txt [--ply map.ply]
```

- **Foxglove:** opens `out.mcap` directly.
- **ROS 2 Iron and later:** `ros2 bag play out.mcap`.
- **Humble:** wants a bag folder with a `metadata.yaml` (`ros2 bag reindex <folder> -s mcap`). Not tried.

Options are listed in the header of `scripts/ros_export/main.swift`.

## Limits and load

| Setting (`ROSLivePublisher.Options`) | Default | Note |
|---|---|---|
| `imageMaxHz`, `maxImageWidth`, `jpegQuality` | 10 Hz, 640 px, 0.75 | Larger images are shrunk by a whole factor (box mean); ARKit's 1920×1440 becomes 640×480. About 20–50 KiB per frame here, so roughly 0.2–0.5 MB/s. |
| `imuMaxHz` | 200 Hz | Phones give about 100 Hz, so nothing is dropped. |
| `poseMaxHz` | 30 Hz | Applies to /pose and /tf. |
| `pathMaxHz`, `pathMaxPoses` | 1 Hz, 2000 | When the path is full, every second pose is dropped. The path always ends at the newest pose. |
| `mapMaxHz`, `mapMaxPoints` | 0.5 Hz, 200 000 | 12 bytes per point: 50 000 points are 0.6 MB per message, about a third more over rosbridge. |

Every limit counts in message time. A value ≤ 0 turns the topic off, and `.infinity` removes the limit. If a frame comes while the previous one is still being encoded, it is dropped.

When a link is slow:
- **Foxglove:** each client has its own queue. Above 8 MiB queued, that client misses messages until it catches up. The other clients are not affected.
- **rosbridge:** the limit is 4 MiB.
- `/tf_static` is never dropped.

`statistics()` on the publisher, `clientStatistics()` on the server and `statistics()` on the client give the sent and dropped counts.

## Using it in the app (not wired in yet)

```swift
var o = ROSLivePublisher.Options()
o.stampOffsetNs = ROSLivePublisher.uptimeToUnixOffsetNs()
let ros = ROSLivePublisher(options: o)
let fox = FoxgloveServer();  try fox.start();  ros.add(fox)
let bridge = ROSBridgeClient(url: URL(string: "ws://192.168.1.20:9090")!);  bridge.connect();  ros.add(bridge)
ros.setCalibration(ROSLiveCalibration(camera: cam, T_imu_cam: T_imu_cam), stampNs: now)
// per ARFrame / CMDeviceMotion / SLAM result:
ros.publishCameraFrame(ns: Int64(frame.timestamp * 1e9), pixelBuffer: frame.capturedImage)
ros.publishIMU(ns: t, gyro: g, accel: -9.81 * a)          // Core Motion: g units, opposite sign
ros.publishPose(ns: t, T_world_body: Twc, body: .camera)  // or Twb with body: .imu
ros.publishMapPoints(ns: t, points: mapPoints)
```

Every call may come from any thread and returns at once. A pixel buffer is copied, and shrunk, before the call returns, so ARKit's buffer pool is not held.

To do before it runs on a phone:
- Add the folder's files to the Xcode target. They use only Foundation, Network, CoreVideo, CoreGraphics, ImageIO and simd, and target iOS 15 with Swift 5.
- Add `NSLocalNetworkUsageDescription` to `Info.plist`. iOS 14 and later asks for local network access, for both the server and the client, and without it the connections fail.
- ATS does not apply to Network.framework, so the Foxglove server is not affected. For the rosbridge client, an IP address should work; a name such as `laptop.local` may need `NSAllowsLocalNetworking`.
- Both live ways only work while the app is in the foreground: iOS suspends the sockets in the background.
- The project is in Swift 5 mode, which the files need: Swift 6 mode's strict concurrency checks report errors in them.

## What was tested (Mac only; no phone, no ROS 2, no Foxglove app)

`scripts/ros_live_check/run_check.sh <run> <trajectory> <out> [ply]` replays a recording through the publisher in real time, sending to the Foxglove server and the rosbridge client at once. Two checkers run against it.

**`foxglove_check.py`** connects four clients:
- **full** checks:
  - serverInfo and advertise;
  - that exactly the messages the rate limits let through arrive;
  - that every message decodes, both with mcap-ros2-support using the advertised schema and with rosbags' own Humble types;
  - CDR byte equality with the bag export for imu, camera_info, tf_static and map_points, and for pose and tf within 1e-12;
  - images against the PNGs, paths, rates and `time`.
- **partial** unsubscribes and checks that no more messages come. It also sends a bad op and a bad subscribe, which get status replies.
- **late** joins mid-run and must get the latched topics at once.
- **slow** stops reading. Its messages are dropped while the others get everything.

**`mock_rosbridge.py`** stands in for rosbridge_server:
- It checks every op strictly against the rosbridge v2 fields and every message against the ROS 2 Humble definitions: JSON types (int vs float), array lengths and base64.
- It rebuilds each message with rosbags, writes it as CDR and compares it with the bag.
- It drops the connection once, to check the reconnect.

An independent check (December 2026) added edge cases, all on the Mac:
- Foxglove: a client that resets TCP mid-stream, a client that stops reading and then resets, 30 connections reset during the handshake, a bare TCP connect with no request, a client without the subprotocol, a 2 MiB incoming frame (closed with 1009), a duplicate subscription, a late joiner, and 2.4 MB `/map_points` messages (200k points). A steady client still got every message.
- rosbridge: server not up at start, TCP reset by the server, a server that stops reading for 8 s (the client drops messages instead of growing), and 3.2 MB `/map_points` JSON. After `disconnect()` the client object is freed.
- Every MCAP record was checked against the spec, and every CDR message was round-tripped through rosbags byte for byte. That includes a fuzz run of 3600 messages with odd string lengths and empty sequences.

`ros_live_replay --selftest` covers pixel buffers (420f, 420v, BGRA), CameraInfo scaling, IMU-body poses, path thinning, the JSON writer and the rate limiter.

All checks passed on 9559250e9a (mono, with a test PLY), 76f5cdbb01 (inertial, binary PLY), advio-15 (inertial, 853×480 images shrunk to 426×240) and iphone-lego1 (inertial).

**Not tested:**
- a real rosbridge_server and ROS 2 (RViz2, `ros2 topic`);
- the Foxglove app itself;
- running on an iPhone: Wi-Fi throughput, the local network prompt, background behaviour;
- ARKit buffers from a real camera (only synthetic pixel buffers).
- On `disconnect()` the rosbridge client's URLSessionWebSocketTask does not seem to get a close frame out before the socket closes (the test server saw none). rosbridge_server should treat this like a dropped connection; not checked with the real server.
