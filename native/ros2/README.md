# QuestNav ROS 2 on the headset

The Android scene starts a native DDS writer (Cyclone DDS by default) on `/quest/odom` in domain 0.
The type is `nav_msgs/msg/Odometry`. Unity publishes the first center-eye anchor update per rendered frame while
position tracking is valid. Network discovery, control polling and the HUD run
after the pose callback. Frame names cross the native boundary once per segment. The Android ROS mode uses local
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
  "ddsVendor": "cyclone",
  "discoveryPeer": "",
  "adaptiveCovariance": true,
  "reliable": true,
  "poseVariance": [1, 1, 1, 1, 1, 1],
  "twistVariance": [1, 1, 1, 1, 1, 1]
}
```

```sh
adb -d push ros2.json /sdcard/Android/data/gg.QuestNav.QuestNav/files/ros2.json
```

Select `"ddsVendor": "cyclone"` or `"ddsVendor": "fastdds"` in the **same APK**.
Restart the app to change vendors. Both use UDPv4 on the selected interface.
A blank interface selects the wired address automatically. An optional IPv4
`discoveryPeer` seeds unicast discovery alongside normal discovery, for example
`192.168.218.1` for direct USB. Configure the host to discover the headset on
the same network and domain. On Humble, Jazzy and Lyrical, host processes can
independently use `rmw_cyclonedds_cpp` or `rmw_fastrtps_cpp` through
`RMW_IMPLEMENTATION`. Set it before starting each process. Restart the ROS CLI
daemon when changing middleware in an existing shell.

Each headset sharing a ROS domain needs a unique topic and child frame. The native publisher appears
in ROS graph tools as a bare DDS endpoint.

## Robot namespaces and synchronized headers

Set `rosNamespace` to the robot namespace (for example `fleet/alpha`) and use
the relative topic `quest/odom` to publish `/fleet/alpha/quest/odom`. An
explicit absolute topic preserves its full name. An omitted child frame is
`fleet/alpha/quest_link` and segment names begin `fleet/alpha/quest_local_`.
An explicitly configured child frame is used verbatim. The default empty
namespace retains `/quest/odom`, `quest_link`, and `quest_local_<id>`.

Set `alignClock` to `true` and launch the matching host profile with
`namespace:=fleet/alpha clock_alignment:=true` to stamp direct DDS odometry
in robot system time. The robot sends a probe once per second. Both DDS
vendors use volatile, best-effort `std_msgs/String` on the odometry topic's
`/clock_request` and `/clock_reply` subtopics (or `/q` and `/r` on long topic
names). The Unity pose callback reads Android `CLOCK_BOOTTIME`. The headset
records incoming probes on the DDS listener thread, replies in LateUpdate,
and applies the affine model to each sample
locally. Enabled mode withholds poses until a valid model arrives and again
after expiry. Leave this option disabled when using an older host package.

## Timestamps, frames and covariance

By default the header stamp anchors the app's monotonic sample time to the headset wall
clock at the start of each tracking segment. It represents the application's
pose read. For one-way latency measurements synchronize headset and subscriber
clocks independently. Tracking loss, recenter, link changes and gaps longer
than one second start a new `quest_local_<id>` frame. Samples are suppressed
while tracking is unavailable. The child frame follows the headset with X
forward, Y left and Z up. Apply static platform mounting extrinsics separately.

Both matrices use ROS diagonal order `x, y, z, roll, pitch, yaw`. Pose uses
m² and rad² in parent-frame axes. Twist uses (m/s)² and (rad/s)² in child-frame
axes. Off-diagonals are zero. Defaults retain the conservative variance floor
of 1 on each axis. The first sample or a gap of at least 250 ms reports zero
twist with variance 1e6 on each axis and clears the model history.

With `adaptiveCovariance: true`, the model compares successive velocities in
world coordinates. The difference multiplied by the latest sample interval
is a constant-velocity prediction residual. The model adds exponentially
weighted squared pose and twist residuals (0.25 s time constant) to their
respective floors. Twist residuals are rotated into the current child axes.
Acceleration and tracking jitter can both increase the estimate. Absolute
position error and steady drift require an independent reference. Meta does
not supply the reported matrix. Fit the variance floors against reference data
for the intended platform and environment.

### Live ROS overrides

The companion `questnav_odom` package exposes `mode`, `pose_floor`, and
`twist_floor` as ROS parameters. `adaptive` applies the floors plus residuals,
`fixed` applies the diagonals directly, and `headset` restores APK settings.
The node publishes a complete JSON snapshot in `std_msgs/msg/String` on
`<odom topic>/covariance_config` with reliable, transient-local, keep-last-one
QoS. Topics longer than 235 characters use the suffix `/c` to fit the DDS name limit.
One control node per stream is sufficient. An active writer replays its
snapshot to reconnecting headsets. The headset checks for updates at 10 Hz and
rejects unknown modes and invalid diagonals. The control process may be
stopped while tracking continues with its last applied settings. A subsequent
headset restart uses `ros2.json` until another control snapshot arrives.

## Rebuild or test the native library

The included ARM64 plugin statically links Eclipse Cyclone DDS 11.0.1 and
eProsima Fast DDS 3.6.3. It uses the same odometry model and configuration
parser with both backends. Third-party notices ship in StreamingAssets.
Use Android NDK r27c, Ninja, CMake (tested with 3.22), and host Cyclone 11
`idlc` on PATH. Build the native dependencies and the Unity plugin with:

```sh
git clone --branch v3.6.3 --recurse-submodules https://github.com/eProsima/Fast-DDS.git /tmp/quest-fastdds
git clone --branch v0.7-4 https://github.com/foonathan/memory.git /tmp/quest-memory
git clone --branch 11.0.1 https://github.com/eclipse-cyclonedds/cyclonedds.git /tmp/quest-cyclone
export FASTDDS_SOURCE=/tmp/quest-fastdds FOONATHAN_SOURCE=/tmp/quest-memory
export CYCLONEDDS_SOURCE=/tmp/quest-cyclone
export ANDROID_NDK_ROOT=/path/to/android-ndk-r27c
native/ros2/build-fastdds-android.sh /tmp/quest-fast-build
export FASTDDS_PREFIX=/tmp/quest-fast-build/install
native/ros2/build-android.sh /tmp/quest-android-build
```

Build the host variant to run the DDS interoperability test independently of
Unity on a build host with Cyclone DDS 11, Fast DDS 3.6, Fast CDR 2 and
nlohmann JSON headers (e.g. Lyrical). Subscriber machines only need ROS.
Select an unused domain and an IPv4 address on the host's DDS interface:

```sh
cmake -S native/ros2 -B /tmp/questnav-dds-host -G Ninja -DQUESTNAV_TEST_PUBLISHER=ON
cmake --build /tmp/questnav-dds-host
ROS_DOMAIN_ID=89 python3 native/ros2/test_interop.py /tmp/questnav-dds-host/interop_publisher --vendor fastdds --address "$HOST_WIRED_IPV4"
```

Repeat with `--vendor cyclone`. For a cross-device test, run the Python script
without a publisher argument on the ROS host. On the headset run the ARM64
`interop_publisher DOMAIN HEADSET_IP /questnav_test/odom VENDOR HOST_IP`
alongside the plugin with `LD_LIBRARY_PATH` set to its directory. An isolated
domain lets the production scene continue publishing throughout the test. The
subscriber checks pose and body twist, adaptive residuals, a live JSON fixed
override, alternating quaternion signs, and tracking segment resets.

On 10 December 2026 the ARM64 library passed this bidirectional test on a Quest
3S over USB NCM with all twelve combinations of headset vendor, host RMW and
ROS distribution (Humble, Jazzy and Lyrical). The standalone source uses
synthetic poses. In a separate fixed-rate test both writers delivered 960 of
960 samples at 120 Hz over eight seconds. The USB matrix does not exercise a
physical Ethernet dongle or measure the new Unity scene's tracking latency.
