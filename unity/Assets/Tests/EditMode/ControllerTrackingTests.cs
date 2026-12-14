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
            Assert.AreEqual("/lab/rig/quest/odom", settings.topic);
            Assert.AreEqual("/lab/rig/quest/left_controller/pose", settings.leftControllerTopic);
            Assert.AreEqual("/custom/right", settings.rightControllerTopic);
            var disabled = RosOdometry.Settings.Parse("{\"trackControllers\":false}");
            Assert.IsFalse(disabled.trackControllers);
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
