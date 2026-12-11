using System;
using System.IO;
using System.Net;
using System.Net.Sockets;
using System.Runtime.InteropServices;
using System.Text;
using System.Text.RegularExpressions;
using UnityEngine;

namespace QuestNav.Network
{
    /// <summary>Direct wired DDS transport for the headset's local visual-inertial odometry.</summary>
    public sealed class RosOdometry : IDisposable
    {
        [Serializable]
        public class Settings
        {
            public int domainId = 0;
            public string rosNamespace = "";
            public string topic = "quest/odom";
            public string childFrame = "";
            public bool alignClock = false;
            public string interfaceAddress = "";
            public string discoveryPeer = "";
            public string ddsVendor = "cyclone";
            public bool adaptiveCovariance = true;
            public bool reliable = true;
            public double[] poseVariance = { 1, 1, 1, 1, 1, 1 };
            public double[] twistVariance = { 1, 1, 1, 1, 1, 1 };

            public static Settings Load()
            {
                var settings = new Settings();
                string path = Path.Combine(Application.persistentDataPath, "ros2.json");
                if (File.Exists(path))
                    JsonUtility.FromJsonOverwrite(File.ReadAllText(path), settings);
                string ns = (settings.rosNamespace ?? "").Trim('/');
                if (ns.Length > 0 && !Regex.IsMatch(ns, @"^[A-Za-z_][A-Za-z_0-9]*(/[A-Za-z_][A-Za-z_0-9]*)*$"))
                    throw new ArgumentException("Invalid ROS namespace");
                settings.rosNamespace = ns;
                string prefix = ns.Length == 0 ? "" : ns + "/";
                if (!string.IsNullOrEmpty(settings.topic) && !settings.topic.StartsWith("/"))
                    settings.topic = "/" + prefix + settings.topic;
                if (string.IsNullOrEmpty(settings.childFrame))
                    settings.childFrame = prefix + "quest_link";
                if (
                    settings.domainId < 0
                    || settings.domainId > 232
                    || string.IsNullOrEmpty(settings.topic)
                    || settings.topic.Length > 250
                    || !Regex.IsMatch(settings.topic, @"^(/[A-Za-z_][A-Za-z_0-9]*)+$")
                    || string.IsNullOrWhiteSpace(settings.childFrame)
                    || (
                        !string.IsNullOrEmpty(settings.discoveryPeer)
                        && (
                            !IPAddress.TryParse(settings.discoveryPeer, out var peer)
                            || peer.AddressFamily != AddressFamily.InterNetwork
                        )
                    )
                    || (settings.ddsVendor != "cyclone" && settings.ddsVendor != "fastdds")
                    || (
                        !string.IsNullOrEmpty(settings.interfaceAddress)
                        && (
                            !IPAddress.TryParse(settings.interfaceAddress, out var ip)
                            || ip.AddressFamily != AddressFamily.InterNetwork
                        )
                    )
                )
                    throw new ArgumentException(
                        "Invalid ROS domain, topic, child frame or IPv4 address"
                    );
                ValidateVariance(settings.poseVariance);
                ValidateVariance(settings.twistVariance);
                return settings;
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
        }

        private const string Library = "questnav_ros2";

        [DllImport(Library)]
        private static extern int qn_wired_address(StringBuilder output, int size);

        [DllImport(Library)]
        private static extern int qn_open(
            int domain,
            string address,
            string topic,
            string peer,
            int reliable,
            int fast,
            int adaptive,
            double[] poseVariance,
            double[] twistVariance
        );

        [DllImport(Library)]
        private static extern int qn_write(ref Sample sample);

        [DllImport(Library)]
        private static extern int qn_segment(string parent, string child);

        [DllImport(Library)]
        private static extern int qn_poll_control();

        [DllImport(Library)]
        private static extern int qn_readers();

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
        private string parentFrame;
        private double nextControlCheck;
        private double lastSample;
        private double nextNetworkCheck;
        public string Address { get; private set; }
        public string Status { get; private set; } = "Waiting for wired link";

        public RosOdometry(Settings settings)
        {
            this.settings = settings;
        }

        public void ResetSegment() => parentFrame = null;

        private void CheckNetwork()
        {
            string address = settings.interfaceAddress;
            if (string.IsNullOrEmpty(address))
            {
                addressBuffer.Clear();
                address =
                    qn_wired_address(addressBuffer, addressBuffer.Capacity) != 0
                        ? addressBuffer.ToString()
                        : null;
            }
            if (address != Address)
            {
                Dispose();
                if (address != null)
                {
                    int result = qn_open(
                        settings.domainId,
                        address,
                        settings.topic,
                        settings.discoveryPeer ?? "",
                        settings.reliable ? 1 : 0,
                        settings.ddsVendor == "fastdds" ? 1 : 0,
                        settings.adaptiveCovariance ? 1 : 0,
                        settings.poseVariance,
                        settings.twistVariance
                    );
                    if (result == 0 && settings.alignClock)
                    {
                        result = qn_clock_open(settings.topic, Guid.NewGuid().ToString("N"));
                        if (result != 0)
                            qn_close();
                    }
                    if (result != 0)
                    {
                        Status = $"DDS open failed ({result})";
                        return;
                    }
                    Address = address;
                }
            }
            Status =
                Address == null
                    ? "Waiting for wired link"
                    : $"{settings.ddsVendor} readers: {qn_readers()}";
        }

        public void Maintain(double now)
        {
            if (now >= nextNetworkCheck)
            {
                nextNetworkCheck = now + 1;
                CheckNetwork();
            }
            if (Address != null && settings.alignClock)
                qn_clock_tick();
            if (Address == null || now < nextControlCheck)
                return;
            nextControlCheck = now + 0.1;
            if (qn_poll_control() < 0)
                Debug.LogWarning("Ignored invalid ROS covariance configuration");
        }

        public void Update(double now, bool tracking, Vector3 position, Quaternion rotation)
        {
            if (!tracking || Address == null || (settings.alignClock && qn_clock_ready() == 0))
            {
                ResetSegment();
                return;
            }
            bool newSegment = parentFrame == null || now - lastSample > 1;
            if (newSegment)
            {
                string prefix = settings.rosNamespace.Length == 0 ? "" : settings.rosNamespace + "/";
                parentFrame = prefix + "quest_local_" + Guid.NewGuid().ToString("N");
                if (qn_segment(parentFrame, settings.childFrame) < 0)
                    throw new ArgumentException("Invalid ROS frame");
            }
            // Unity right/up/forward to ROS forward/left/up, including handedness.
            var sample = new Sample
            {
                seconds = now,
                x = position.z,
                y = -position.x,
                z = position.y,
                qx = -rotation.z,
                qy = rotation.x,
                qz = -rotation.y,
                qw = rotation.w,
            };
            int result = qn_write(ref sample);
            if (result == 1)
            {
                ResetSegment();
                return;
            }
            if (result < 0)
            {
                Status = $"DDS write failed ({result})";
                if (newSegment)
                    ResetSegment();
                return;
            }
            lastSample = now;
        }

        public void Dispose()
        {
            if (Address != null)
                qn_close();
            Address = null;
            ResetSegment();
        }
    }
}
