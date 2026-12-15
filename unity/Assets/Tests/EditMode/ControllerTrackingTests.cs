using System;
using NUnit.Framework;
using QuestNav.Core;
using QuestNav.Network;
using UnityEngine;
using UnityEngine.InputSystem;
using UnityEngine.InputSystem.XR;
using UnityEngine.XR.OpenXR.Features.Interactions;
using InputTrackingState = UnityEngine.XR.InputTrackingState;

namespace QuestNav.Tests
{
    public class ControllerTrackingTests : InputTestFixture
    {
        [Test]
        public void ResolvesRelativeTopicsAndPreservesExplicitNames()
        {
            var settings = RosOdometry.Settings.Parse(
                "{\"rosNamespace\":\"/lab/rig\",\"rightControllerTopic\":\"/custom/right\"}"
            );
            Assert.IsTrue(settings.trackControllers);
            Assert.IsTrue(settings.publishOdometry);
            Assert.IsFalse(settings.reportTrackingState);
            Assert.IsFalse(settings.publishHeadsetPose);
            Assert.AreEqual("/lab/rig/quest/headset/pose", settings.headsetPoseTopic);
            Assert.AreEqual("/lab/rig/quest/odom", settings.topic);
            Assert.AreEqual("/lab/rig/quest/left_controller/pose", settings.leftControllerTopic);
            Assert.AreEqual("/custom/right", settings.rightControllerTopic);
            var disabled = RosOdometry.Settings.Parse("{\"trackControllers\":false}");
            Assert.IsFalse(disabled.trackControllers);
        }

        [Test]
        public void DistinguishesLostGripsFromDisabledAndUnknownTracking()
        {
            var state = new RosOdometry.TrackingState(true, true, true, true, false, true);
            Assert.AreEqual("tracked", state.headset);
            Assert.AreEqual("tracked", state.left);
            Assert.AreEqual("lost", state.right);
            Assert.IsTrue(state.clock_ready);
            state = new RosOdometry.TrackingState(true, false, false, false, false, false);
            Assert.AreEqual("disabled", state.left);
            Assert.IsFalse(state.clock_ready);
            state = new RosOdometry.TrackingState(true, true, false, false, false, true);
            Assert.AreEqual("unknown", state.right);
            state = new RosOdometry.TrackingState(false, true, false, false, false, true);
            Assert.AreEqual("lost", state.headset);
            Assert.AreEqual("unknown", state.left);
            Assert.Throws<ArgumentException>(
                () => RosOdometry.Settings.Parse(
                    "{\"reportTrackingState\":true,\"leftControllerTopic\":\"quest/odom/tracking_state\"}"
                )
            );
        }

        [TestCase(false, false)]
        [TestCase(true, true)]
        [TestCase(true, false)]
        [TestCase(false, true)]
        public void SelectsHeadsetOutputsIndependentlyOfGrips(bool odom, bool controllers)
        {
            var settings = RosOdometry.Settings.Parse(
                "{\"rosNamespace\":\"rig\",\"publishHeadsetPose\":true,"
                    + "\"headsetPoseTopic\":\"/custom/head\","
                    + $"\"publishOdometry\":{odom.ToString().ToLowerInvariant()},"
                    + $"\"trackControllers\":{controllers.ToString().ToLowerInvariant()}}}"
            );
            Assert.AreEqual(odom, settings.publishOdometry);
            Assert.IsTrue(settings.publishHeadsetPose);
            Assert.AreEqual("/custom/head", settings.headsetPoseTopic);
            Assert.AreEqual("/rig/quest/odom", settings.topic);
            Assert.AreEqual(controllers, settings.trackControllers);
        }

        [Test]
        public void RequiresHeadsetStreamForWake()
        {
            Assert.Throws<ArgumentException>(
                () => RosOdometry.Settings.Parse("{\"publishOdometry\":false}")
            );
        }

        [TestCase("/rig/quest/odom")]
        [TestCase("quest/left_controller/pose")]
        [TestCase("/rig/quest/right_controller/pose")]
        [TestCase("quest/odom/clock_request")]
        [TestCase("quest/odom/covariance_config")]
        [TestCase("bad name")]
        public void RejectsInvalidHeadsetTopicsAfterResolution(string topic)
        {
            Assert.Throws<ArgumentException>(
                () => RosOdometry.Settings.Parse(
                    "{\"rosNamespace\":\"rig\",\"alignClock\":true,\"publishHeadsetPose\":true,"
                        + $"\"headsetPoseTopic\":\"{topic}\"}}"
                )
            );
        }

        [TestCase("/quest/odom")]
        [TestCase("quest/right_controller/pose")]
        [TestCase("invalid topic")]
        public void RejectsAmbiguousOrMalformedGripTopics(string left)
        {
            Assert.Throws<ArgumentException>(
                () => RosOdometry.Settings.Parse($"{{\"leftControllerTopic\":\"{left}\"}}")
            );
        }

        [TestCase(typeof(OculusTouchControllerProfile.OculusTouchController))]
        [TestCase(typeof(MetaQuestTouchPlusControllerProfile.QuestTouchPlusController))]
        public void ReadsOnlyTrackedGripsInWorldSpace(Type layout)
        {
            // The EditMode fixture runs without the OpenXR loader.
            InputSystem.RegisterLayout<UnityEngine.XR.OpenXR.Input.HapticControl>("Haptic");
            InputSystem.RegisterLayout<PoseControl>("Pose");
            InputSystem.RegisterLayout(layout);
            var space = new GameObject("Tracking space").transform;
            try
            {
                space.SetPositionAndRotation(new Vector3(3, 1, 2), Quaternion.Euler(0, 90, 0));
                var left = (XRController)InputSystem.AddDevice(layout.Name);
                InputSystem.SetDeviceUsage(left, CommonUsages.LeftHand);
                var right = (XRController)InputSystem.AddDevice(layout.Name);
                InputSystem.SetDeviceUsage(right, CommonUsages.RightHand);
                Pose? Left() => ControllerTracking.Grip(space, CommonUsages.LeftHand);
                Pose? Right() => ControllerTracking.Grip(space, CommonUsages.RightHand);
                const int both = (int)(InputTrackingState.Position | InputTrackingState.Rotation);

                Set(left.devicePosition, Vector3.forward);
                Set(left.deviceRotation, Quaternion.Euler(10, 0, 0));
                Set(left.trackingState, both);
                Assert.IsNull(Left());
                Set(left.isTracked, 1f);
                Assert.IsNull(Right());
                var grip = Left().Value;
                Assert.Less(Vector3.Distance(new Vector3(4, 1, 2), grip.position), 1e-5f);
                Assert.Less(Quaternion.Angle(Quaternion.Euler(10, 90, 0), grip.rotation), 0.01f);

                Set(right.devicePosition, Vector3.back);
                Set(right.deviceRotation, Quaternion.identity);
                Set(right.isTracked, 1f);
                Set(right.trackingState, both);
                Set(left.trackingState, (int)InputTrackingState.Position);
                Assert.IsNull(Left());
                Set(left.trackingState, (int)InputTrackingState.Rotation);
                Assert.IsNull(Left());
                Assert.Less(Vector3.Distance(new Vector3(2, 1, 2), Right().Value.position), 1e-5f);
                InputSystem.RemoveDevice(right);
                Assert.IsNull(Right());
                Set(left.trackingState, both);
                Assert.IsTrue(Left().HasValue);
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(space.gameObject);
            }
        }
    }
}
