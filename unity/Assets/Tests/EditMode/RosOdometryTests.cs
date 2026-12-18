using System;
using System.Threading;
using NUnit.Framework;
using QuestNav.Network;
using UnityEngine;
using UnityEngine.TestTools.Constraints;
using Is = UnityEngine.TestTools.Constraints.Is;

namespace QuestNav.Tests
{
    public class RosOdometryTests
    {
        private const string Address = "192.168.218.2";

        [Test]
        public void InvalidSourcePosesAreIndependentOfClockAndTransport()
        {
            var pose = Pose.identity;
            var invalid = new Pose(Vector3.zero, default);
            var state = RosOdometry.TrackingState.FromPoses(pose, invalid, pose, true, true, false);
            Assert.AreEqual("tracked", state.headset);
            Assert.AreEqual("lost", state.left);
            Assert.AreEqual("tracked", state.right);
            Assert.IsFalse(state.clock_ready);
            invalid = new Pose(new Vector3(0, float.NaN, 0), Quaternion.identity);
            state = RosOdometry.TrackingState.FromPoses(invalid, pose, pose, true, true, true);
            Assert.AreEqual("lost", state.headset);
            Assert.AreEqual("unknown", state.left);
            Assert.AreEqual("unknown", state.right);
            Assert.IsTrue(state.clock_ready);
        }

        [TestCase("interfaceAddress", "127.1")]
        [TestCase("interfaceAddress", "192.168.001.2")]
        [TestCase("discoveryPeer", "0x7f000001")]
        [TestCase("discoveryPeer", "::1")]
        public void RejectsAddressesUnsupportedByNativePlugin(string field, string address)
        {
            Assert.Throws<ArgumentException>(() =>
                RosOdometry.Settings.Parse($"{{\"{field}\":\"{address}\"}}")
            );
        }

        private static RosOdometry.Settings Settings(string middleware = "cyclone") =>
            new()
            {
                middleware = middleware,
                wireProtocol = middleware == "zenoh" ? "tcp" : "udp",
                interfaceAddress = Address,
                publishOdometry = false,
                publishHeadsetPose = true,
            };

        // Workers can finish in any order relative to a frame. Advance Unity's
        // clock only when the test explicitly asks for the next network poll.
        private static void Pump(RosOdometry ros, double now, Func<bool> done)
        {
            Assert.IsTrue(
                SpinWait.SpinUntil(
                    () =>
                    {
                        ros.Maintain(now);
                        return done();
                    },
                    5000
                ),
                ros.Status
            );
        }

        [Test]
        public void InvalidFirstPosesDoNotStartANativeSegment()
        {
            using var ros = new RosOdometry(
                Settings(),
                () => (Address, 1),
                _ => 0,
                () => { },
                () => 1
            );
            Pump(ros, 0, () => ros.Address != null);
            string status = ros.Status;
            ros.Update(0, true, Vector3.zero, default);
            Assert.That(
                () =>
                {
                    for (int i = 1; i <= 120; ++i)
                        ros.Update(i / 120.0, true, Vector3.zero, default);
                },
                Is.Not.AllocatingGCMemory()
            );
            Assert.AreSame(status, ros.Status);
            StringAssert.Contains("No grips", ros.GripStatus);
        }

        [Test]
        public void ReopensWhenTheSameAddressReturnsOnANewInterface()
        {
            uint index = 3;
            int opens = 0,
                closes = 0;
            using var ros = new RosOdometry(
                Settings(),
                () => index == 0 ? default : (Address, index),
                _ =>
                {
                    ++opens;
                    return 0;
                },
                () => ++closes,
                () => 1
            );
            Pump(ros, 0, () => ros.Address == Address);
            index = 7;
            ros.Maintain(1);
            Assert.IsNull(ros.Address);
            Pump(ros, 1, () => ros.Address == Address);
            Assert.AreEqual(2, opens);
            Assert.AreEqual(1, closes);
            index = 0;
            ros.Maintain(2);
            Assert.IsNull(ros.Address);
            ros.Dispose();
            Assert.AreEqual(2, closes);
        }

        [TestCase("cyclone")]
        [TestCase("zenoh")]
        public void PauseDuringOpenDefersReconnectionUntilTheOldPublisherCloses(string middleware)
        {
            using var started = new ManualResetEventSlim();
            using var releaseOpen = new ManualResetEventSlim();
            using var closing = new ManualResetEventSlim();
            using var releaseClose = new ManualResetEventSlim();
            int opens = 0,
                closes = 0;
            using var ros = new RosOdometry(
                Settings(middleware),
                () => (Address, 1),
                _ =>
                {
                    Interlocked.Increment(ref opens);
                    started.Set();
                    if (!releaseOpen.Wait(5000))
                        throw new TimeoutException("Unity blocked on open");
                    return 0;
                },
                () =>
                {
                    closing.Set();
                    if (!releaseClose.Wait(5000))
                        throw new TimeoutException("Unity blocked on close");
                    ++closes;
                },
                () => 0
            );
            try
            {
                ros.Maintain(0);
                Assert.IsTrue(started.Wait(5000));
                ros.SetPaused(true);
                ros.Maintain(10);
                Assert.IsNull(ros.Address);
                ros.SetPaused(false);
                ros.Maintain(10);
                releaseOpen.Set();
                Assert.IsTrue(closing.Wait(5000));
                ros.Maintain(11);
                Assert.IsNull(ros.Address);
                Assert.AreEqual(1, opens);
            }
            finally
            {
                releaseOpen.Set();
                releaseClose.Set();
            }
            Pump(ros, 11, () => ros.Address == Address);
            Assert.AreEqual(2, opens);
            Assert.AreEqual(1, closes);
            ros.SetPaused(true);
            ros.Maintain(20);
            Assert.IsNull(ros.Address);
            ros.Dispose();
            Assert.AreEqual(2, closes);
        }

        [Test]
        public void DiscardsOpenIfLinkChangedBeforeTheNextFrame()
        {
            uint index = 3;
            int opens = 0,
                closes = 0,
                polls = 0;
            using var ros = new RosOdometry(
                Settings(),
                () => (Address, index),
                _ =>
                {
                    ++opens;
                    return 0;
                },
                () => ++closes,
                () => ++polls
            );
            ros.Maintain(0);
            index = 4;
            Pump(ros, 0.01, () => ros.Address != null);
            Assert.AreEqual(2, opens);
            Assert.AreEqual(1, closes);
            Assert.AreEqual(1, polls);
        }

        [Test]
        public void RetriesFailedOpenAndRouterLossOncePerSecond()
        {
            int opens = 0,
                closes = 0,
                readers = 1;
            using var ros = new RosOdometry(
                Settings("zenoh"),
                () => (Address, 1),
                _ => ++opens == 1 ? -1 : 0,
                () => ++closes,
                () => readers
            );
            Pump(ros, 0, () => ros.Status.Contains("failed"));
            ros.Maintain(0.99);
            Assert.AreEqual(1, opens);
            Pump(ros, 1, () => ros.Address == Address);
            Assert.AreEqual(0, closes);
            readers = -1;
            ros.Maintain(2);
            Assert.IsNull(ros.Address);
            readers = 0;
            Pump(ros, 3, () => ros.Address == Address);
            Assert.AreEqual(1, closes);
            Assert.AreEqual(3, opens);
        }
    }
}
