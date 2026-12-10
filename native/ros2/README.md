# QuestNav ROS 2 on the headset

The Android scene starts a native Cyclone DDS writer on `/quest/odom` in domain 0.
The type is `nav_msgs/msg/Odometry`. Unity samples the center-eye pose once per
rendered frame while position tracking is valid. The Android ROS mode uses local
VIO and runs independently of NT4, AprilTag alignment, and the FRC web server.
The screen reports local tracked frame rate, wired IP, and matched DDS readers.
The stock FRC startup path is still available by clearing **Use Ros2 On Headset**
on the QuestNav scene controller before building.

## Connect and verify

Use a USB-C Ethernet dongle on the robot network or configure a direct USB data
cable as an NCM network interface. The app prefers USB NCM, then wired Ethernet,
and checks for link changes once per second. The ROS subscriber must participate
in DDS discovery on that interface. On multi-interface hosts configure the RMW
to use the wired address. As an example with Cyclone DDS, start RViz and ROS
tools from a shell configured after bringing up the direct USB network:

```sh
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface address="192.168.218.1"/></Interfaces></General></Domain></CycloneDDS>'
ros2 topic hz /quest/odom --wall-time
```

The writer uses volatile durability, depth one and reliable delivery with a 1 ms
maximum writer blocking time. RViz can use reliable or best-effort subscriptions.
For best-effort-only delivery set `reliable` to false and select **Best Effort**
on each subscriber. Domain, topic, child frame, interface and variances can be
configured in the app's external files directory. For example, save this as
`ros2.json`, copy it after first launch, and restart the app:

```json
{
  "domainId": 0,
  "topic": "/quest/odom",
  "childFrame": "quest_link",
  "interfaceAddress": "",
  "reliable": true,
  "poseVariance": [1, 1, 1, 1, 1, 1],
  "twistVariance": [1, 1, 1, 1, 1, 1]
}
```

```sh
adb -d push ros2.json /sdcard/Android/data/gg.QuestNav.QuestNav/files/ros2.json
```

A blank address selects the wired interface automatically. Each headset sharing
a ROS domain needs a unique topic and child frame. The native publisher appears
in ROS graph tools as a bare DDS endpoint.

## Timestamps, frames and covariance

The header stamp anchors the app's monotonic sample time to the headset wall
clock at the start of each tracking segment. It represents the application's
pose read. For one-way latency measurements synchronize headset and subscriber
clocks independently. Tracking loss, recenter, link changes and gaps longer
than one second start a new `quest_local_<id>` frame. Samples are suppressed
while tracking is unavailable. The child frame follows the headset with X
forward, Y left and Z up. Apply static platform mounting extrinsics separately.

Both 6×6 matrices contain configurable diagonal variances in ROS order
`x, y, z, roll, pitch, yaw`. Pose units are m² and rad², twist units are
(m/s)² and (rad/s)². Off-diagonals are zero. The defaults reproduce the
existing driver's uncalibrated assumptions. Fit them against ground truth for
your mount and tracking conditions. The first sample and gaps of 250 ms or
more report zero twist and a twist covariance diagonal of 1e6. Subsequent
twists are finite differences in the headset's child frame.

## Rebuild or test the native library

The ARM64 Android plugin is included in the Unity project. Its source uses the
ROS DDS wire layout for Odometry and embeds unmodified Eclipse Cyclone DDS
11.0.1. The APK contains the third-party license and notices in StreamingAssets.
To rebuild the plugin on Linux, source a ROS install with Cyclone DDS 11 and
`idlc`, set `ANDROID_NDK_ROOT` (r27c) and `CYCLONEDDS_SOURCE` (tag 11.0.1),
then run `native/ros2/build-android.sh /tmp/questnav-android-build`.

Build the host variant to run the DDS interoperability test independently of
Unity. Select an unused domain and an IPv4 address on the host's DDS interface:

```sh
cmake -S native/ros2 -B /tmp/questnav-dds-host -G Ninja
cmake --build /tmp/questnav-dds-host
ROS_DOMAIN_ID=89 python3 native/ros2/test_interop.py /tmp/questnav-dds-host/libquestnav_ros2.so --address "$HOST_WIRED_IPV4"
```
