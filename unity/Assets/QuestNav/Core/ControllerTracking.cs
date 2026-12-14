using UnityEngine;
using UnityEngine.InputSystem;
using UnityEngine.InputSystem.Utilities;
using UnityEngine.InputSystem.XR;
using InputTrackingState = UnityEngine.XR.InputTrackingState;

namespace QuestNav.Core
{
    /// <summary>Read a tracked OpenXR grip in the same world space as the center eye.</summary>
    public static class ControllerTracking
    {
        private const InputTrackingState Required =
            InputTrackingState.Position | InputTrackingState.Rotation;

        public static Pose? Grip(Transform trackingSpace, InternedString hand)
        {
            // Touch and Touch Plus use this layout. Rig hand anchors can also follow bare hands.
            var device = InputSystem.GetDevice<XRControllerWithRumble>(hand);
            if (device == null || !device.enabled || !device.isTracked.isPressed)
                return null;
            var state = (InputTrackingState)device.trackingState.ReadValue();
            if ((state & Required) != Required)
                return null;
            return new Pose(
                trackingSpace.TransformPoint(device.devicePosition.ReadValue()),
                trackingSpace.rotation * device.deviceRotation.ReadValue()
            );
        }
    }
}
