using UnityEngine;

namespace TwinSight.Teleoperation
{
    public struct TeleopInputFrame
    {
        public bool headTracked, leftTracked, rightTracked;
        public Pose rightPose;
        public Vector2 moveStick, turnStick;
        public bool armClutch, baseClutch;
        public bool armInputsValid;
        public bool analogGripValid;
        public float armGripValue;
        public bool chassisInputsValid;
        public float gripper;
        public bool enable, stop, switchMode, switchView, recenter;
    }

    public abstract class TeleopInputSource : MonoBehaviour
    {
        public abstract string SourceLabel { get; }
        public abstract TeleopInputFrame Read();
    }

}
