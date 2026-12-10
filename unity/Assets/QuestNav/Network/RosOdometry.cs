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
            public string topic = "/quest/odom";
            public string childFrame = "quest_link";
            public string interfaceAddress = "";
            public bool reliable = true;
            public double[] poseVariance = { 1, 1, 1, 1, 1, 1 };
            public double[] twistVariance = { 1, 1, 1, 1, 1, 1 };

            public static Settings Load()
            {
                var settings = new Settings();
                string path = Path.Combine(Application.persistentDataPath, "ros2.json");
                if (File.Exists(path))
                    JsonUtility.FromJsonOverwrite(File.ReadAllText(path), settings);
                if (
                    settings.domainId < 0
                    || settings.domainId > 232
                    || string.IsNullOrEmpty(settings.topic)
                    || settings.topic.Length > 250
                    || !Regex.IsMatch(settings.topic, @"^(/[A-Za-z_][A-Za-z_0-9]*)+$")
                    || string.IsNullOrWhiteSpace(settings.childFrame)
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
            int reliable,
            double[] poseVariance,
            double[] twistVariance
        );

        [DllImport(Library)]
        private static extern int qn_write(
            string parent,
            string child,
            ref Sample sample,
            int newSegment
        );

        [DllImport(Library)]
        private static extern int qn_readers();

        [DllImport(Library)]
        private static extern void qn_close();

        private readonly Settings settings;
        private readonly StringBuilder addressBuffer = new StringBuilder(16);
        private string parentFrame;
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
                        settings.reliable ? 1 : 0,
                        settings.poseVariance,
                        settings.twistVariance
                    );
                    if (result != 0)
                    {
                        Status = $"DDS open failed ({result})";
                        return;
                    }
                    Address = address;
                }
            }
            Status = Address == null ? "Waiting for wired link" : $"DDS readers: {qn_readers()}";
        }

        public void Update(double now, bool tracking, Vector3 position, Quaternion rotation)
        {
            if (now >= nextNetworkCheck)
            {
                nextNetworkCheck = now + 1;
                CheckNetwork();
            }
            if (!tracking || Address == null)
            {
                ResetSegment();
                return;
            }
            bool newSegment = parentFrame == null || now - lastSample > 1;
            if (newSegment)
                parentFrame = "quest_local_" + Guid.NewGuid().ToString("N");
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
            int result = qn_write(parentFrame, settings.childFrame, ref sample, newSegment ? 1 : 0);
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
