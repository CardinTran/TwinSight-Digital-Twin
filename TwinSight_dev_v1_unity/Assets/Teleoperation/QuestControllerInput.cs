using System.Collections.Generic;
using UnityEngine;
using UnityEngine.XR;
using UnityEngine.InputSystem;
using CommonUsages = UnityEngine.XR.CommonUsages;

namespace TwinSight.Teleoperation
{
    public class QuestControllerInput : TeleopInputSource
    {
        public Transform rightController;
        public bool allowDesktopInput = true;
        [Range(0, 0.5f)] public float stickDeadzone = 0.15f;
        public InputHelpers.Button enableButton = InputHelpers.Button.PrimaryButton;
        public InputHelpers.Button stopButton = InputHelpers.Button.SecondaryButton;
        public InputHelpers.Button modeButton = InputHelpers.Button.PrimaryButton;
        public InputHelpers.Button viewButton = InputHelpers.Button.SecondaryButton;
        public InputHelpers.Button armClutchButton = InputHelpers.Button.Grip;
        public bool requireLiveArmPose;
        public override string SourceLabel => DesktopActive ? "DESKTOP SIMULATION INPUT" : "Quest controllers";
        bool previousEnable, previousStop, previousMode, previousView, previousRecenter;
        bool xrObserved;
        readonly List<XRNodeState> headNodes = new List<XRNodeState>();
        public string HeadTrackingStatus { get; private set; } = "Waiting for input";
        // Losing Link must expose lost tracking, not silently authorize keyboard poses.
        bool DesktopActive => allowDesktopInput && Application.isEditor && !xrObserved && !XRSettings.isDeviceActive;
        public bool DesktopInputActive => DesktopActive;

        public override TeleopInputFrame Read()
        {
            xrObserved |= XRSettings.isDeviceActive;
            if (DesktopActive)
            {
                HeadTrackingStatus = "Desktop input";
                return ReadDesktop();
            }
            var left = InputDevices.GetDeviceAtXRNode(XRNode.LeftHand);
            var right = InputDevices.GetDeviceAtXRNode(XRNode.RightHand);
            var head = InputDevices.GetDeviceAtXRNode(XRNode.Head);
            var frame = new TeleopInputFrame {
                headTracked = ReadHeadTracking(head), leftTracked = Tracked(left), rightTracked = Tracked(right),
                rightPose = rightController ? new Pose(rightController.position, rightController.rotation) : Pose.identity
            };
            bool stickAvailable = left.TryGetFeatureValue(CommonUsages.primary2DAxis, out frame.moveStick);
            right.TryGetFeatureValue(CommonUsages.primary2DAxis, out frame.turnStick);
            bool chassisGripAvailable = left.TryGetFeatureValue(CommonUsages.gripButton, out frame.baseClutch);
            frame.chassisInputsValid = stickAvailable && chassisGripAvailable;
            bool clutchAvailable = TryReadButton(right, armClutchButton, out frame.armClutch);
            if (armClutchButton == InputHelpers.Button.Grip)
            {
                frame.analogGripValid = right.TryGetFeatureValue(CommonUsages.grip, out frame.armGripValue) &&
                    frame.armGripValue >= 0 && frame.armGripValue <= 1;
                clutchAvailable |= frame.analogGripValid;
            }
            bool triggerAvailable = right.TryGetFeatureValue(CommonUsages.trigger, out frame.gripper);
            frame.armInputsValid = clutchAvailable && triggerAvailable;
            if (requireLiveArmPose)
            {
                var parent = rightController ? rightController.parent : null;
                bool positionAvailable = right.TryGetFeatureValue(CommonUsages.devicePosition, out Vector3 position);
                bool rotationAvailable = right.TryGetFeatureValue(CommonUsages.deviceRotation, out Quaternion rotation);
                frame.armInputsValid &= parent && positionAvailable && rotationAvailable;
                if (frame.armInputsValid)
                    frame.rightPose = new Pose(parent.TransformPoint(position), parent.rotation * rotation);
            }
            frame.moveStick = Deadzone(frame.moveStick);
            frame.turnStick = Deadzone(frame.turnStick);
            frame.enable = Edge(Pressed(left, enableButton), ref previousEnable);
            frame.stop = Edge(Pressed(left, stopButton), ref previousStop);
            frame.switchMode = Edge(Pressed(right, modeButton), ref previousMode);
            frame.switchView = Edge(Pressed(right, viewButton), ref previousView);
            right.TryGetFeatureValue(CommonUsages.primary2DAxisClick, out bool recenter);
            frame.recenter = Edge(recenter, ref previousRecenter);
            return frame;
        }

        bool ReadHeadTracking(UnityEngine.XR.InputDevice head)
        {
            if (!XRSettings.isDeviceActive)
            {
                HeadTrackingStatus = "XR display inactive";
                return false;
            }
            if (head.TryGetFeatureValue(CommonUsages.userPresence, out bool present) && !present)
            {
                HeadTrackingStatus = "Headset reports not worn";
                return false;
            }
            if (head.TryGetFeatureValue(CommonUsages.isTracked, out bool tracked))
            {
                HeadTrackingStatus = tracked ? "OK" : "Runtime reports untracked";
                return tracked;
            }

            // Some runtimes expose the head pose through XR nodes without an isTracked device usage.
            // Require a live, tracked head or center-eye pose, never a cached camera transform.
            InputTracking.GetNodeStates(headNodes);
            foreach (var node in headNodes)
            {
                if ((node.nodeType == XRNode.Head || node.nodeType == XRNode.CenterEye) && node.tracked &&
                    node.TryGetPosition(out _) && node.TryGetRotation(out _))
                {
                    HeadTrackingStatus = "OK";
                    return true;
                }
            }
            HeadTrackingStatus = "No tracked headset pose";
            return false;
        }

        TeleopInputFrame ReadDesktop()
        {
            var keyboard = Keyboard.current;
            if (keyboard == null) return default;
            float x = (keyboard.dKey.isPressed ? 1 : 0) - (keyboard.aKey.isPressed ? 1 : 0);
            float y = (keyboard.wKey.isPressed ? 1 : 0) - (keyboard.sKey.isPressed ? 1 : 0);
            return new TeleopInputFrame {
                headTracked = true, leftTracked = true, rightTracked = true,
                rightPose = rightController ? new Pose(rightController.position, rightController.rotation) : Pose.identity,
                moveStick = new Vector2(x, y),
                turnStick = new Vector2((keyboard.eKey.isPressed ? 1 : 0) - (keyboard.qKey.isPressed ? 1 : 0), 0),
                armClutch = keyboard.spaceKey.isPressed, baseClutch = keyboard.leftShiftKey.isPressed,
                gripper = keyboard.gKey.isPressed ? 1 : 0,
                enable = keyboard.enterKey.wasPressedThisFrame, stop = keyboard.escapeKey.wasPressedThisFrame,
                switchMode = keyboard.tabKey.wasPressedThisFrame, switchView = keyboard.vKey.wasPressedThisFrame,
                recenter = keyboard.rKey.wasPressedThisFrame
            };
        }

        Vector2 Deadzone(Vector2 value) => value.magnitude < stickDeadzone ? Vector2.zero : Vector2.ClampMagnitude(value, 1);
        static bool Tracked(UnityEngine.XR.InputDevice device) => device.isValid && device.TryGetFeatureValue(CommonUsages.isTracked, out bool value) && value;
        static bool Edge(bool value, ref bool previous) { bool result = value && !previous; previous = value; return result; }
        static bool Pressed(UnityEngine.XR.InputDevice device, InputHelpers.Button button) =>
            TryReadButton(device, button, out bool pressed) && pressed;

        static bool TryReadButton(UnityEngine.XR.InputDevice device, InputHelpers.Button button, out bool pressed)
        {
            switch (button)
            {
                case InputHelpers.Button.PrimaryButton: return device.TryGetFeatureValue(CommonUsages.primaryButton, out pressed);
                case InputHelpers.Button.SecondaryButton: return device.TryGetFeatureValue(CommonUsages.secondaryButton, out pressed);
                case InputHelpers.Button.Grip: return device.TryGetFeatureValue(CommonUsages.gripButton, out pressed);
                case InputHelpers.Button.Trigger: return device.TryGetFeatureValue(CommonUsages.triggerButton, out pressed);
                default: pressed = false; return false;
            }
        }

        // Small mapping enum keeps the input adapter independent of the XRI sample version.
        public static class InputHelpers
        {
            public enum Button { PrimaryButton, SecondaryButton, Grip, Trigger }
        }
    }
}
