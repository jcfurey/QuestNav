using System;
using System.Collections.Generic;
using System.IO;
using System.Net;
using System.Net.Sockets;
using System.Runtime.InteropServices;
using System.Text;
using System.Text.RegularExpressions;
using System.Threading.Tasks;
using UnityEngine;

[assembly: System.Runtime.CompilerServices.InternalsVisibleTo("QuestNav.Tests.EditMode")]

namespace QuestNav.Network
{
    /// <summary>Direct wired DDS or Zenoh transport for local visual-inertial odometry.</summary>
    public sealed class RosOdometry : IDisposable
    {
        [Serializable]
        public class Settings
        {
            public int domainId = 0;
            public string rosNamespace = "";
            public string topic = "quest/odom";
            public bool publishOdometry = true;
            public bool publishHeadsetPose = false;
            public string headsetPoseTopic = "quest/headset/pose";
            public bool trackControllers = true;
            public bool reportTrackingState = false;
            public string leftControllerTopic = "quest/left_controller/pose";
            public string rightControllerTopic = "quest/right_controller/pose";
            public string childFrame = "";
            public bool alignClock = false;
            public string interfaceAddress = "";
            public string discoveryPeer = "";

            // An omitted middleware preserves the original ddsVendor configuration.
            public string middleware = "";
            public string ddsVendor = "cyclone";
            public string wireProtocol = "";
            public int fastddsTcpPort = 5100;
            public int zenohPort = 7447;
            public bool zenohHumble = false;
            public bool adaptiveCovariance = true;
            public bool reliable = true;
            public double[] poseVariance = { 1, 1, 1, 1, 1, 1 };
            public double[] twistVariance = { 1, 1, 1, 1, 1, 1 };

            public static Settings Load()
            {
                string path = Path.Combine(Application.persistentDataPath, "ros2.json");
                return Parse(File.Exists(path) ? File.ReadAllText(path) : "{}");
            }

            public static Settings Parse(string json)
            {
                var settings = new Settings();
                JsonUtility.FromJsonOverwrite(json, settings);
                if (string.IsNullOrEmpty(settings.middleware))
                    settings.middleware = settings.ddsVendor;
                if (string.IsNullOrEmpty(settings.wireProtocol))
                    settings.wireProtocol = settings.middleware == "zenoh" ? "tcp" : "udp";
                if (settings.wireProtocol != "tcp" && settings.wireProtocol != "udp")
                    throw new ArgumentException("wireProtocol must be tcp or udp");
                if (settings.middleware == "zenoh")
                {
                    if (
                        string.IsNullOrEmpty(settings.discoveryPeer)
                        || settings.zenohPort < 1
                        || settings.zenohPort > 65535
                    )
                        throw new ArgumentException(
                            "Zenoh requires discoveryPeer and zenohPort (1-65535)"
                        );
                }
                else if (settings.middleware != "cyclone" && settings.middleware != "fastdds")
                    throw new ArgumentException("middleware must be cyclone, fastdds or zenoh");
                else if (settings.wireProtocol == "tcp")
                {
                    if (settings.middleware == "cyclone")
                        throw new ArgumentException("This Cyclone DDS build supports UDP only");
                    if (
                        !string.IsNullOrEmpty(settings.discoveryPeer)
                        || settings.fastddsTcpPort < 1
                        || settings.fastddsTcpPort > 65535
                    )
                        throw new ArgumentException(
                            "Fast DDS TCP listens on fastddsTcpPort (1-65535). Leave discoveryPeer empty"
                        );
                }
                string ns = (settings.rosNamespace ?? "").Trim('/');
                if (
                    ns.Length > 0
                    && !Regex.IsMatch(ns, @"^[A-Za-z_][A-Za-z_0-9]*(/[A-Za-z_][A-Za-z_0-9]*)*\z")
                )
                    throw new ArgumentException("Invalid ROS namespace");
                settings.rosNamespace = ns;
                string prefix = ns.Length == 0 ? "" : ns + "/";
                if (!settings.publishOdometry && !settings.publishHeadsetPose)
                    throw new ArgumentException(
                        "Enable publishOdometry or publishHeadsetPose for headset wake detection"
                    );
                settings.topic = ResolveTopic(prefix, settings.topic);
                settings.headsetPoseTopic = ResolveTopic(prefix, settings.headsetPoseTopic);
                // Keep the odometry topic reserved even in pose-only mode. It
                // remains the base for clock traffic and must never change type.
                var topics = new HashSet<string> { settings.topic };
                bool shortNames = settings.topic.Length > 235;
                if (settings.publishOdometry)
                    topics.Add(settings.topic + (shortNames ? "/c" : "/covariance_config"));
                if (settings.alignClock)
                {
                    topics.Add(settings.topic + (shortNames ? "/q" : "/clock_request"));
                    topics.Add(settings.topic + (shortNames ? "/r" : "/clock_reply"));
                }
                if (settings.reportTrackingState)
                    topics.Add(settings.topic + (shortNames ? "/s" : "/tracking_state"));
                if (settings.publishHeadsetPose && !topics.Add(settings.headsetPoseTopic))
                    throw new ArgumentException("Headset pose needs a distinct topic");
                if (settings.trackControllers)
                {
                    settings.leftControllerTopic = ResolveTopic(
                        prefix,
                        settings.leftControllerTopic
                    );
                    settings.rightControllerTopic = ResolveTopic(
                        prefix,
                        settings.rightControllerTopic
                    );
                    if (
                        !topics.Add(settings.leftControllerTopic)
                        || !topics.Add(settings.rightControllerTopic)
                    )
                        throw new ArgumentException(
                            "Headset and controller topics must be distinct"
                        );
                }
                if (string.IsNullOrEmpty(settings.childFrame))
                    settings.childFrame = prefix + "quest_link";
                if (
                    settings.domainId < 0
                    || settings.domainId > 232
                    || string.IsNullOrWhiteSpace(settings.childFrame)
                    || !OptionalIPv4(settings.discoveryPeer)
                    || !OptionalIPv4(settings.interfaceAddress)
                )
                    throw new ArgumentException("Invalid ROS domain, child frame or IPv4 address");
                ValidateVariance(settings.poseVariance);
                ValidateVariance(settings.twistVariance);
                return settings;
            }

            // Match inet_pton. IPAddress.TryParse also accepts shorthand and hex.
            private static bool OptionalIPv4(string value) =>
                string.IsNullOrEmpty(value)
                || (
                    IPAddress.TryParse(value, out var ip)
                    && ip.AddressFamily == AddressFamily.InterNetwork
                    && ip.ToString() == value
                );

            private static string ResolveTopic(string prefix, string name)
            {
                if (!string.IsNullOrEmpty(name) && !name.StartsWith("/"))
                    name = "/" + prefix + name;
                if (
                    string.IsNullOrEmpty(name)
                    || name.Length > 250
                    || !Regex.IsMatch(name, @"^(/[A-Za-z_][A-Za-z_0-9]*)+\z")
                )
                    throw new ArgumentException($"Invalid ROS topic: {name}");
                return name;
            }

            private static void ValidateVariance(double[] values)
            {
                if (
                    values == null
                    || values.Length != 6
                    || Array.Exists(values, x => double.IsNaN(x) || double.IsInfinity(x) || x < 0)
                )
                    throw new ArgumentException(
                        "Provide six finite, nonnegative covariance diagonals"
                    );
            }
        }

        [StructLayout(LayoutKind.Sequential)]
        private struct Sample
        {
            public double seconds,
                x,
                y,
                z,
                qx,
                qy,
                qz,
                qw;

            // Unity right/up/forward to ROS forward/left/up, including handedness.
            public Sample(double time, Vector3 position, Quaternion rotation)
            {
                seconds = time;
                x = position.z;
                y = -position.x;
                z = position.y;
                qx = -rotation.z;
                qy = rotation.x;
                qz = -rotation.y;
                qw = rotation.w;
            }

            // An absent grip has a zero quaternion, rejected independently by the plugin.
            public static Sample Grip(double time, Pose? grip) =>
                grip.HasValue
                    ? new Sample(time, grip.Value.position, grip.Value.rotation)
                    : default;
        }

        private const string Library = "questnav_ros2";

        [DllImport(Library)]
        private static extern uint qn_wired_interface(
            string address,
            StringBuilder output,
            int size
        );

        [DllImport(Library)]
        private static extern int qn_open_dds_outputs(
            int domain,
            string address,
            string topic,
            string peer,
            int reliable,
            int fast,
            int tcpPort,
            int adaptive,
            double[] poseVariance,
            double[] twistVariance,
            int publishOdometry,
            string headsetPoseTopic
        );

        [DllImport(Library)]
        private static extern int qn_open_zenoh_outputs(
            int domain,
            string address,
            string topic,
            string rosNamespace,
            string router,
            int port,
            int udp,
            int reliable,
            int humble,
            int adaptive,
            double[] poseVariance,
            double[] twistVariance,
            int publishOdometry,
            string headsetPoseTopic
        );

        [DllImport(Library)]
        private static extern int qn_controllers_open(string left, string right, int reliable);

        [DllImport(Library)]
        private static extern int qn_write_frame(
            ref Sample head,
            ref Sample left,
            ref Sample right,
            out int published
        );

        [DllImport(Library)]
        private static extern int qn_segment(string parent, string child);

        [DllImport(Library)]
        private static extern int qn_poll_control();

        [DllImport(Library)]
        private static extern int qn_readers();

        [DllImport(Library)]
        private static extern int qn_tracking_open();

        [DllImport(Library)]
        private static extern int qn_tracking_send(string text);

        [DllImport(Library)]
        private static extern int qn_clock_open(string topic, string session);

        [DllImport(Library)]
        private static extern void qn_clock_tick();

        [DllImport(Library)]
        private static extern int qn_clock_ready();

        [DllImport(Library)]
        private static extern double qn_sample_seconds();

        public double SampleTime() =>
            settings.alignClock ? qn_sample_seconds() : Time.realtimeSinceStartupAsDouble;

        [DllImport(Library)]
        private static extern void qn_close();

        private readonly Settings settings;
        private readonly StringBuilder addressBuffer = new StringBuilder(16);
        private readonly Func<(string address, uint index)> resolve;
        private readonly Func<string, int> open;
        private readonly Action close;
        private readonly Func<int> readers;
        private string parentFrame;
        private double nextControlCheck;
        private double nextTrackingReport;
        private double lastSample;
        private double nextNetworkCheck;
        private Task<int> opening;
        private Task closing;
        private (string address, uint index) link;
        private bool paused;
        private int lastWriteError;
        private bool Zenoh => settings.middleware == "zenoh";
        private int publishedGrips;
        public bool TrackControllers => settings.trackControllers;
        public string GripStatus =>
            !TrackControllers || Address == null
                ? ""
                : publishedGrips switch
                {
                    1 => "  |  Left grip",
                    2 => "  |  Right grip",
                    3 => "  |  Both grips",
                    _ => "  |  No grips",
                };
        public string Address { get; private set; }
        public string Status { get; private set; } = "Waiting for wired link";

        public RosOdometry(Settings settings)
            : this(settings, null, null, qn_close, qn_readers) { }

        internal RosOdometry(
            Settings settings,
            Func<(string address, uint index)> resolve,
            Func<string, int> open,
            Action close,
            Func<int> readers
        )
        {
            this.settings = settings;
            this.resolve = resolve ?? WiredLink;
            this.open = open ?? Open;
            this.close = close;
            this.readers = readers;
        }

        private (string address, uint index) WiredLink()
        {
            addressBuffer.Clear();
            uint index = qn_wired_interface(
                settings.interfaceAddress,
                addressBuffer,
                addressBuffer.Capacity
            );
            return index == 0 ? default : (addressBuffer.ToString(), index);
        }

        public void ResetSegment()
        {
            parentFrame = null;
            publishedGrips = 0;
        }

        private int Open(string address)
        {
            int result = Zenoh
                ? qn_open_zenoh_outputs(
                    settings.domainId,
                    address,
                    settings.topic,
                    settings.rosNamespace,
                    settings.discoveryPeer,
                    settings.zenohPort,
                    settings.wireProtocol == "udp" ? 1 : 0,
                    settings.reliable ? 1 : 0,
                    settings.zenohHumble ? 1 : 0,
                    settings.adaptiveCovariance ? 1 : 0,
                    settings.poseVariance,
                    settings.twistVariance,
                    settings.publishOdometry ? 1 : 0,
                    settings.publishHeadsetPose ? settings.headsetPoseTopic : null
                )
                : qn_open_dds_outputs(
                    settings.domainId,
                    address,
                    settings.topic,
                    settings.discoveryPeer ?? "",
                    settings.reliable ? 1 : 0,
                    settings.middleware == "fastdds" ? 1 : 0,
                    settings.wireProtocol == "tcp" ? settings.fastddsTcpPort : 0,
                    settings.adaptiveCovariance ? 1 : 0,
                    settings.poseVariance,
                    settings.twistVariance,
                    settings.publishOdometry ? 1 : 0,
                    settings.publishHeadsetPose ? settings.headsetPoseTopic : null
                );
            if (result != 0)
                return result;
            try
            {
                if (TrackControllers)
                    result = qn_controllers_open(
                        settings.leftControllerTopic,
                        settings.rightControllerTopic,
                        settings.reliable ? 1 : 0
                    );
                if (result == 0 && settings.reportTrackingState)
                    result = qn_tracking_open();
                if (result == 0 && settings.alignClock)
                    result = qn_clock_open(settings.topic, Guid.NewGuid().ToString("N"));
            }
            catch
            {
                close();
                throw;
            }
            if (result != 0)
                close();
            return result;
        }

        // Only the main thread transfers ownership of the singleton native publisher.
        // While a worker owns it, callbacks see no Address and cannot use its writers.
        private void Disconnect()
        {
            if (opening != null)
            {
                var pending = opening;
                opening = null;
                closing = Task.Run(async () =>
                {
                    if (await pending.ConfigureAwait(false) == 0)
                        close();
                });
            }
            else if (Address != null)
                closing = Task.Run(close);
            Address = null;
            link = default;
            ResetSegment();
        }

        public void SetPaused(bool value)
        {
            paused = value;
            if (paused)
                Disconnect();
            else
                nextNetworkCheck = 0;
        }

        private void CheckNetwork()
        {
            var current = resolve();
            if (Address != null && current != link)
            {
                Disconnect();
                nextNetworkCheck = 0;
                Status = "Waiting for wired link";
                return;
            }
            if (current.address == null)
            {
                Status = "Waiting for wired link";
                return;
            }
            if (Address == null)
            {
                Status = $"Connecting {settings.middleware} {settings.wireProtocol}";
                link = current;
                opening = Task.Run(() => open(current.address));
                return;
            }
            int count = readers();
            if (count < 0 && Zenoh)
            {
                Disconnect();
                Status = "Zenoh disconnected, retrying";
                return;
            }
            lastWriteError = 0;
            Status = Zenoh
                ? $"Zenoh {settings.wireProtocol} {(count > 0 ? "matched" : "waiting for reader")}"
                : $"{settings.middleware} {settings.wireProtocol} readers: {count}";
        }

        public void Maintain(double now)
        {
            if (paused)
                return;
            if (closing != null)
            {
                if (!closing.IsCompleted)
                    return;
                FinishClose();
            }
            if (opening != null)
            {
                if (!opening.IsCompleted)
                    return;
                var task = opening;
                opening = null;
                int result = task.GetAwaiter().GetResult();
                if (result != 0)
                {
                    Status = $"{settings.middleware} open failed ({result})";
                    nextNetworkCheck = now + 1;
                    return;
                }
                Address = link.address;
                nextTrackingReport = 0;
                // Recheck even a fast handshake before making the publisher available.
                nextNetworkCheck = 0;
            }
            if (now >= nextNetworkCheck)
            {
                nextNetworkCheck = now + 1;
                CheckNetwork();
            }
            if (Address != null && settings.alignClock)
                qn_clock_tick();
            if (!settings.publishOdometry || Address == null || now < nextControlCheck)
                return;
            nextControlCheck = now + 0.1;
            if (qn_poll_control() < 0)
                Debug.LogWarning("Ignored invalid ROS covariance configuration");
        }

        [Serializable]
        public struct TrackingState
        {
            public string headset;
            public string left;
            public string right;
            public bool clock_ready;

            // Mirror native normalize_pose for source diagnostics. A transport
            // failure cannot tell us whether an OpenXR pose was usable.
            internal static bool ValidPose(Vector3 position, Quaternion rotation)
            {
                double norm2 =
                    (double)rotation.x * rotation.x
                    + (double)rotation.y * rotation.y
                    + (double)rotation.z * rotation.z
                    + (double)rotation.w * rotation.w;
                return float.IsFinite(position.x)
                    && float.IsFinite(position.y)
                    && float.IsFinite(position.z)
                    && norm2 > 0.95 * 0.95
                    && norm2 < 1.05 * 1.05;
            }

            internal static TrackingState FromPoses(
                Pose? head,
                Pose? left,
                Pose? right,
                bool controllers,
                bool inputFocus,
                bool clockReady
            )
            {
                static bool Valid(Pose? pose) =>
                    pose.HasValue && ValidPose(pose.Value.position, pose.Value.rotation);
                return new TrackingState(
                    Valid(head),
                    controllers,
                    inputFocus,
                    Valid(left),
                    Valid(right),
                    clockReady
                );
            }

            public TrackingState(
                bool tracking,
                bool controllers,
                bool inputFocus,
                bool leftTracked,
                bool rightTracked,
                bool clockReady
            )
            {
                string Grip(bool tracked)
                {
                    if (!controllers)
                        return "disabled";
                    if (!tracking || !inputFocus)
                        return "unknown";
                    return tracked ? "tracked" : "lost";
                }
                headset = tracking ? "tracked" : "lost";
                left = Grip(leftTracked);
                right = Grip(rightTracked);
                clock_ready = clockReady;
            }
        }

        public void Update(
            double now,
            bool tracking,
            Vector3 position,
            Quaternion rotation,
            Pose? left = null,
            Pose? right = null,
            bool inputFocus = true
        )
        {
            bool ready = Address != null && (!settings.alignClock || qn_clock_ready() != 0);
            if (tracking && ready)
                WriteFrame(now, position, rotation, left, right);
            else
                ResetSegment();

            // Serialize the low-rate diagnostic only after delivering the poses.
            if (settings.reportTrackingState && Address != null && now >= nextTrackingReport)
            {
                nextTrackingReport = now + 0.25;
                var state = TrackingState.FromPoses(
                    tracking ? new Pose(position, rotation) : null,
                    left,
                    right,
                    TrackControllers,
                    inputFocus,
                    !settings.alignClock || qn_clock_ready() != 0
                );
                qn_tracking_send(JsonUtility.ToJson(state));
            }
        }

        private void WriteFrame(
            double now,
            Vector3 position,
            Quaternion rotation,
            Pose? left,
            Pose? right
        )
        {
            bool newSegment = parentFrame == null || now - lastSample > 1;
            if (newSegment)
            {
                // There is no velocity history to interrupt yet. Wait for a usable
                // first pose before allocating a frame ID and installing it natively.
                if (!TrackingState.ValidPose(position, rotation))
                {
                    ResetSegment();
                    return;
                }
                string prefix =
                    settings.rosNamespace.Length == 0 ? "" : settings.rosNamespace + "/";
                parentFrame = prefix + "quest_local_" + Guid.NewGuid().ToString("N");
                if (qn_segment(parentFrame, settings.childFrame) < 0)
                    throw new ArgumentException("Invalid ROS frame");
            }
            var head = new Sample(now, position, rotation);
            var leftGrip = Sample.Grip(now, left);
            var rightGrip = Sample.Grip(now, right);
            int result = qn_write_frame(ref head, ref leftGrip, ref rightGrip, out publishedGrips);
            if (result == 1)
            {
                ResetSegment();
                return;
            }
            // An accepted frame may already be visible on another topic.
            // Preserve its segment and acquisition time on partial delivery.
            if (result != 0 && result != lastWriteError)
            {
                lastWriteError = result;
                Status =
                    result == 2
                        ? $"{settings.middleware} partial headset delivery"
                        : $"{settings.middleware} write failed ({result})";
            }
            if (result < 0 && publishedGrips == 0)
            {
                if (newSegment)
                    ResetSegment();
                return;
            }
            lastSample = now;
        }

        private void FinishClose()
        {
            var task = closing;
            closing = null;
            task?.GetAwaiter().GetResult();
        }

        public void Dispose()
        {
            // Drain workers only on final destruction, before another scene can open.
            SetPaused(true);
            FinishClose();
        }
    }
}
