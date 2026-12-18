# QuestNav ROS 2 on the headset

The Android scene publishes headset odometry (`nav_msgs/msg/Odometry`) on
`/quest/odom` and [controller poses](#handheld-controllers) in domain 0.
Unity samples the first center-eye anchor update per rendered frame while
position tracking is valid. Network discovery, control polling and the HUD run
after the pose callback. Frame names cross the native boundary once per segment. The Android ROS mode uses local
VIO and runs independently of NT4, AprilTag alignment, and the FRC web server.
The screen reports local tracked frame rate, wired IP, protocol and either
the matched DDS reader count or a Zenoh match indicator.
The stock FRC startup path is still available by clearing **Use Ros2 On Headset**
on the QuestNav scene controller before building.

## Connect and verify

Use a USB-C Ethernet dongle on the robot network or configure a direct USB data
cable as an NCM network interface. The app prefers USB NCM, then wired Ethernet,
and checks for link changes once per second. On multi-interface hosts configure the RMW
to use the wired address. For a cold USB link, the companion host command
`ros2 run questnav_odom wake prepare-usb` verifies both NCM addresses before a
participant binds to either one. Use the same subnet and headset serial as
the host profile. After preparation, configure Cyclone DDS and start the profile
and ROS tools in shells with the same environment.

```sh
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface address="192.168.218.1"/></Interfaces></General></Domain></CycloneDDS>'
ros2 launch questnav_odom profile.launch.xml transport:=usb_native
# In a second shell with the same exports
ros2 topic hz /quest/odom --wall-time
```

The pose writers default to reliable QoS with volatile durability and depth one.
DDS writers set a 1 ms maximum blocking time. RViz can use reliable or best-effort subscriptions.
For best-effort-only delivery set `reliable` to false and select **Best Effort**
on each subscriber. Domain, topic, child frame, interface and variances can be
configured in the app's external files directory. For example, save this as
`ros2.json`, copy it after first launch, and restart the app:

```json
{
  "domainId": 0,
  "topic": "quest/odom",
  "publishOdometry": true,
  "publishHeadsetPose": false,
  "headsetPoseTopic": "quest/headset/pose",
  "trackControllers": true,
  "reportTrackingState": false,
  "leftControllerTopic": "quest/left_controller/pose",
  "rightControllerTopic": "quest/right_controller/pose",
  "childFrame": "quest_link",
  "interfaceAddress": "",
  "middleware": "cyclone",
  "wireProtocol": "udp",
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

### Choose the headset outputs

Set the two booleans in `ros2.json` and restart the app. Match the host
profile's `headset_output` launch argument to the selected row.

| Host setting | `publishOdometry` | `publishHeadsetPose` | Center-eye output |
| --- | --- | --- | --- |
| `odom` (default) | true | false | `nav_msgs/msg/Odometry` on `/quest/odom` |
| `both` | true | true | Odometry and the stamped pose |
| `pose` | false | true | `geometry_msgs/msg/PoseStamped` on `/quest/headset/pose` |

Use odometry for body velocity, covariance and the child frame. Choose
stamped poses for a uniform interface to the headset and grips. With
`both`, the header and pose are copied from one normalized center-eye
sample. Treat the pair as one measurement in a state estimator.
`trackControllers` works independently in all three modes.

The app rejects two disabled headset outputs and overlapping stream names.
Relative topics inherit `rosNamespace`, and absolute topics keep their names.
Keep `topic` distinct from `headsetPoseTopic` even in pose-only mode.
`topic` still determines the clock endpoints. Pose-only mode creates no
odometry writer or covariance reader. The host profile uses the headset
pose for wake confirmation, so give each robot a unique pose topic.

Optionally set `reportTrackingState` to true and launch the host with
`tracking_status:=true`. At up to 4 Hz, QuestNav publishes a best-effort
`std_msgs/msg/String` JSON report on `<topic>/tracking_state` (or `/s` as
the suffix for base names over 235 characters). The `headset`, `left`
and `right` fields indicate `tracked`, `lost`, `unknown` or `disabled`.
`clock_ready` indicates whether alignment allows pose output. A pose with
nonfinite coordinates or an invalid quaternion counts as lost even when
OpenXR still flags it as tracked. A write failure leaves the source state
unchanged. The host independently measures message freshness. A paused
app may stop sending both reports and poses.

### Handheld controllers

Quest 3S Touch Plus controllers publish `geometry_msgs/msg/PoseStamped` on
`/quest/left_controller/pose` and `/quest/right_controller/pose` by default.
Each pose describes the [OpenXR grip](https://docs.unity3d.com/Packages/com.unity.xr.openxr@1.16/manual/features/oculustouchcontrollerprofile.html)
in the same tracking space as the center eye. Positions use metres with
X forward, Y left and Z up. Orientations are unit quaternions. Each grip
copies the headset header, including any clock correction and the current
`quest_local_<id>` frame. Match both fields to compare poses from one frame.

With the app focused, wake the controllers and check each stream.

```sh
ros2 topic echo /quest/left_controller/pose --qos-reliability best_effort --once
ros2 topic echo /quest/right_controller/pose --qos-reliability best_effort --once
```

Each controller needs both position and rotation tracking. An unavailable
grip stops publishing independently until tracking returns. Bare hands
are excluded. Loss of headset tracking suspends every pose stream. The HUD
shows which grips the last local write included. The DDS reader count
includes the enabled headset writers. Check freshness at the subscriber.

Set `trackControllers` to `false` to disable both grip writers.
Relative `leftControllerTopic` and `rightControllerTopic` names follow
`rosNamespace`. Absolute names stay absolute. Use distinct names for all
three streams and match the host RViz remaps when overriding the defaults.

### Display rate and pose rate

QuestNav samples once per rendered frame. On Quest 3S the ROS publisher
waits for the XR session to gain focus before requesting 120 Hz. It reads
back the active rate on a later frame, tries at most three times per
focused session and checks again on resume. It skips unsupported modes
and pauses requests when the SDK reports power saving. This behavior is
part of the APK and requires no host override after a reboot.

If the HUD stays at 72 Hz, check **Settings → General → Power → Battery
Saver** inside the headset. [Quest Battery Saver](https://developers.meta.com/vr/essentials/battery-saver-mode/)
can limit a session to 72 Hz even when OpenXR accepts a 120 Hz request
and Android reports battery saver off. Turn it off and return to QuestNav
to allow 120 Hz. [Meta's runtime](https://developers.meta.com/vr/documentation/unity/unity-set-disp-freq/)
can still lower the rate for thermal protection. Other apps choose their
own rates.

The HUD shows the local tracking rate. On the host, measure each topic
while holding both controllers in view.

```sh
ros2 run questnav_odom measure_rate --seconds 10 --target 115
ros2 run questnav_odom measure_rate --controller left --seconds 10 --target 115
ros2 run questnav_odom measure_rate --controller right --seconds 10 --target 115
```

### Middleware and transport

Restart the app after changing the file. A blank `interfaceAddress` selects
the wired address automatically. To pin a link, enter its dotted-decimal
IPv4 address. The app waits while that address is unavailable. A change
of interface index triggers a reconnect even if USB gets its old address
back. Opening and closing run on workers. Pause stops frame delivery
immediately, and resume waits for the previous publisher to close before
opening a new one.

`middleware` takes precedence over the old
`ddsVendor` field, which remains supported. The default is Cyclone DDS over UDP.
Give each headset a distinct topic and child frame. Set `RMW_IMPLEMENTATION`
and `ROS_DOMAIN_ID` before starting each robot process and restart the ROS
CLI daemon when changing middleware.

| `middleware` | `wireProtocol` | `discoveryPeer` | Robot RMW |
| --- | --- | --- | --- |
| `cyclone` | `udp` | Optional robot IPv4 | Cyclone DDS or Fast DDS |
| `fastdds` | `udp` (default) | Optional robot IPv4 | Cyclone DDS or Fast DDS |
| `fastdds` | `tcp` | Empty | `rmw_fastrtps_cpp` with TCP profile |
| `zenoh` | `tcp` (default) or `udp` | Required router IPv4 | `rmw_zenoh_cpp` |

For UDP discovery both DDS vendors interoperate with `rmw_cyclonedds_cpp`
and `rmw_fastrtps_cpp`. They appear as bare DDS endpoints. For Fast DDS TCP
the headset listens on `fastddsTcpPort` (default 5100). Use the robot's
`questnav_odom/config/fastdds_tcp.xml`
with the intended robot allowlist and headset peer. Set
`FASTDDS_DEFAULT_PROFILES_FILE` (older versions use `FASTRTPS_DEFAULT_PROFILES_FILE`)
and `ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT` before starting the robot nodes.

### Zenoh

The APK runs a unicast zenoh-pico client on the headset. It implements the
[ROS 2 Zenoh protocol](https://github.com/ros2/rmw_zenoh/blob/lyrical/docs/design.md)
directly, including ROS graph liveliness, CDR payloads, type hashes, source
timestamps, sequence numbers and publisher IDs. ROS nodes see
`questnav_headset` under `rosNamespace`. All consumers use `rmw_zenoh_cpp`.
No DDS bridge or additional odometry publisher is required.

For the default USB NCM link use the following configuration. For Ethernet
change `discoveryPeer` to the robot router's wired address. Set
`zenohHumble` to true on Humble, which uses `TypeHashNotSupported` keys.
Leave it false with Jazzy and Lyrical.

```json
{
  "middleware": "zenoh",
  "wireProtocol": "tcp",
  "discoveryPeer": "192.168.218.1",
  "zenohPort": 7447,
  "zenohHumble": false,
  "reliable": true
}
```

With ROS sourced, run one router on the robot. Use the same exports in the
other shells for the platform profile, RViz and ROS CLI.

```sh
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
ros2 run rmw_zenoh_cpp rmw_zenohd
```

```sh
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
ros2 launch questnav_odom profile.launch.xml transport:=usb_native native_backend:=zenoh
```

For UDP set `"wireProtocol": "udp"`. Once the wired address is available,
use this command in place of the router command above. Keep the loopback
TCP listener for local robot clients. Adjust the wired IP and port as needed.

```sh
ZENOH_CONFIG_OVERRIDE='listen/endpoints=["tcp/127.0.0.1:7447","tcp/192.168.218.1:7447","udp/192.168.218.1:7447"]' \
  ros2 run rmw_zenoh_cpp rmw_zenohd
```

The `reliable` boolean controls the advertised pose QoS independently
of the wire protocol. Choose TCP for reliable Zenoh delivery. The [RMW
reliability policy](https://github.com/ros2/rmw_zenoh/blob/lyrical/docs/design.md#quality-of-service)
cannot retransmit over a UDP-only link. Best effort over TCP keeps TCP's
ordered delivery. The low-latency keep-last publisher can drop old data
under congestion. A router outage triggers a fresh session, segment and
clock fit after the client detects the disconnect.

## Robot namespaces and synchronized headers

Set `rosNamespace` to the robot namespace (for example `fleet/alpha`) and use
the relative topic `quest/odom` to publish `/fleet/alpha/quest/odom`. An
explicit absolute topic preserves its full name. An omitted child frame is
`fleet/alpha/quest_link` and segment names begin `fleet/alpha/quest_local_`.
An explicitly configured child frame is used verbatim. The default empty
namespace retains `/quest/odom`, `quest_link`, and `quest_local_<id>`.

Set `alignClock` to `true` and launch the matching host profile with
`namespace:=fleet/alpha clock_alignment:=true` to stamp native odometry
in robot system time. The robot sends a probe once per second. All three
backends use volatile, best-effort `std_msgs/String` on the odometry topic's
`/clock_request` and `/clock_reply` subtopics (or `/q` and `/r` on long topic
names). The Unity pose callback reads Android `CLOCK_BOOTTIME`. The headset
records incoming probes on the middleware listener thread, replies in LateUpdate,
and applies the affine model to each sample
locally. Enabled mode withholds poses until a valid model arrives and again
at five seconds from the newest measurement used in the fit. The writer
checks expiry when Unity processes the probe and when it stamps a pose.
Malformed probes leave the current fit and pending sample trace intact.
A probe for a previous session gets the current session ID so the host
can restart alignment. A valid null model withdraws the fit.
Leave this option disabled when using an older host package.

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

Before recording a clock sample, the writer requires a finite nonnegative
time representable in nanoseconds, increasing within a segment, and finite
positions in Unity's float range. It normalizes quaternions with a norm
strictly between 0.95 and 1.05 and rejects the rest. A rejected pose produces
no message or clock trace entry. The next valid pose retains the segment's
clock anchor and restarts with the configured pose floors and unknown twist.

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

The included ARM64 plugin statically links Eclipse Cyclone DDS 11.0.1,
eProsima Fast DDS 3.6.3 and Eclipse zenoh-pico 1.10.2. The three backends
share the odometry model and configuration parser. Fast DDS and Zenoh also
share the CDR serializer. Third-party notices ship in StreamingAssets.

Use Android NDK r27c, Ninja, CMake 3.20+, GNU `patch`, the host xxHash
header (`libxxhash-dev`) and host Cyclone 11 `idlc` on PATH. The xxHash header
provides inline XXH3 for ROS graph endpoint IDs. CMake applies
[the Pico fixes](zenoh-pico-1.10.2.patch) to build-local source copies to
order handshake byte reads, drain retained queries before shutdown and
release the unicast session on close. Rebuild the plugin before the Unity
APK whenever the C ABI or middleware changes.

```sh
git clone --branch v3.6.3 --recurse-submodules https://github.com/eProsima/Fast-DDS.git /tmp/quest-fastdds
git clone --branch v0.7-4 https://github.com/foonathan/memory.git /tmp/quest-memory
git clone --branch 11.0.1 https://github.com/eclipse-cyclonedds/cyclonedds.git /tmp/quest-cyclone
git clone --branch 1.10.2 --depth 1 https://github.com/eclipse-zenoh/zenoh-pico.git /tmp/quest-zenoh-pico
export FASTDDS_SOURCE=/tmp/quest-fastdds FOONATHAN_SOURCE=/tmp/quest-memory
export CYCLONEDDS_SOURCE=/tmp/quest-cyclone
export ZENOH_PICO_SOURCE=/tmp/quest-zenoh-pico
export ANDROID_NDK_ROOT=/path/to/android-ndk-r27c
native/ros2/build-fastdds-android.sh /tmp/quest-fast-build
export FASTDDS_PREFIX=/tmp/quest-fast-build/install
native/ros2/build-android.sh /tmp/quest-android-build
```

Build the Linux variant without Unity on a host with Cyclone DDS 11, Fast
DDS 3.6, Fast CDR 2 and nlohmann JSON headers (e.g. Lyrical). Set
`ZENOH_PICO_SOURCE` as above. The subscriber machine needs ROS with the chosen
RMW. Select an unused domain and configure loopback discovery for local tests.

```sh
cmake -S native/ros2 -B /tmp/questnav-host -G Ninja -DCMAKE_BUILD_TYPE=Release -DQUESTNAV_TEST_PUBLISHER=ON
cmake --build /tmp/questnav-host
ctest --test-dir /tmp/questnav-host --output-on-failure
export ROS_DOMAIN_ID=89
python3 native/ros2/test_interop.py /tmp/questnav-host/interop_publisher --vendor fastdds --peer 127.0.0.1
```

Repeat with `--vendor cyclone`. For Fast DDS TCP, use
`--vendor fastdds --protocol tcp --port 5100` without `--peer` and configure the host's
participant XML with loopback addresses. For Zenoh start a local router
with TCP and UDP listeners on `127.0.0.1` and run the following commands.

```sh
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
python3 native/ros2/test_interop.py /tmp/questnav-host/interop_publisher --vendor zenoh --peer 127.0.0.1 --protocol tcp
python3 native/ros2/test_interop.py /tmp/questnav-host/interop_publisher --vendor zenoh --peer 127.0.0.1 --protocol udp --best-effort
```

Add or remove `--best-effort` to test either QoS. Use `--headset-output both`
or `--headset-output pose` to change the default odometry-only test and
`--no-controllers` to disable the grip writers. Use `--strict` on loopback
to require every expected frame, including all 351 center-eye measurements.
The test matches the two headset outputs by frame and timestamp, checks
their pose fields, and verifies that disabled publishers are absent.
CTest also injects simultaneous writer failures, replays wired interface
changes, and tests clock expiry, malformed probes and session recovery.
The native CI job runs CTest and a strict Cyclone DDS loopback test, then
compares the exported `qn_` symbols in the Android and Linux plugins.

The `questnav_odom` package also has clock, graph and router restart tests. Set
`QUESTNAV_TEST_CLOCK_LIBRARY=/tmp/questnav-host/libquestnav_ros2.so`
when running its test suite.

For a cross-device test, run the Python script
without a publisher argument on the ROS host. On the headset run the ARM64
`interop_publisher DOMAIN HEADSET_IP /questnav_test/odom VENDOR PEER [RELIABLE PORT UDP HUMBLE [MODE CONTROLLERS]]`
alongside the plugin with `LD_LIBRARY_PATH` set to its directory. Supply
the transport options together, then optionally select `odom`, `both` or
`pose` and the controller flag. Boolean fields take 0 or 1. Match these
choices with the host's `--headset-output` and `--no-controllers` options.
Use the robot address for the Zenoh peer and an empty peer for Fast DDS TCP.
An isolated domain lets the production scene keep publishing during the test. The
subscriber checks pose and body twist, retained configuration at startup,
adaptive residuals, a live fixed override, alternating quaternion signs
and tracking segment resets. It also checks the two grip topics
`/questnav_test/left_controller/pose` and `/questnav_test/right_controller/pose`
for matching headers, independent dropouts, invalid samples and recovery.
The two grip topics and `/questnav_test/headset/pose` stay fixed when
overriding `--topic` for odometry.

### Headset recovery checks

Enable both headset outputs, controller tracking, tracking reports and clock
alignment. Record headers and the tracking report on the host.

1. Disconnect and reconnect USB NCM using the same subnet. Repeat with
   `interfaceAddress` pinned. With the pinned address absent, the app
   should wait for it even when another wired interface is available.
2. Pause and resume during a connection attempt, then repeat while streaming.
   For Zenoh, also restart the router. Check that each recovery produces
   one active publisher per enabled topic.
3. Confirm that poses resume only after clock alignment. The first odometry
   message should have a new parent frame and unknown twist. For each sample,
   the headset and visible grips should share the odometry header. Check
   the active display rate and the received pose rate separately.

### Previous test runs

On 18 December 2026 the reconnect and clock changes passed the same 84
strict Lyrical loopback cases listed below, plus 32 clock and restart
cases with the host package. The Unity editor passed 224 tests. Hardware
recovery checks remain pending for this revision.

On 15 December 2026 the selectable-output build passed 84 strict local
interop runs on Lyrical. All seven transport combinations ran with both
reliability settings, all three output modes and controllers on and off.

On the same day, Quest 3S build `0.1.6-headset-pose-dev` ran in `both`
mode over USB NCM with Cyclone DDS and RViz on ROS 2 Lyrical. A 20-second
check with both controllers moving matched 2,399 complete sets of
odometry, headset pose and both grips at 119.95 Hz. All matched headset
poses were identical to their odometry poses. The longest callback gap
was 14.36 ms. The other modes still need hardware checks on this build.

On 10 December 2026 the earlier DDS-only ARM64 library passed this test on a Quest
3S over USB NCM with all twelve combinations of DDS writer, host DDS RMW and
ROS distribution (Humble, Jazzy and Lyrical). The standalone source uses
synthetic poses. In a separate fixed-rate test both writers delivered 960 of
960 samples at 120 Hz over eight seconds. The USB matrix does not exercise a
physical Ethernet dongle or measure the new Unity scene's tracking latency.

The rebuilt Linux plugin delivered 351 synthetic poses in each of 42
loopback tests on Humble, Jazzy and Lyrical. Each distribution tested
both reliability settings for all four DDS writer/subscriber pairings
over UDP, Fast DDS over TCP, and Zenoh over TCP and UDP.

On 11 December 2026 the ARM64 `0.1.3-zenoh-dev` APK ran on a Quest 3S
with reliable Zenoh over TCP, clock alignment and ROS 2 Lyrical. RViz
subscribed directly to the headset writer. USB NCM and a wired Ethernet
dongle each delivered 1,200 poses in a 10 s window. A further 60 s on
Ethernet delivered 7,199 consecutive poses in one tracking segment. All
60 clock reports confirmed synchronization. Zenoh UDP and Fast DDS TCP
still require on-device validation.
