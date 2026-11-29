using UnityEngine;

namespace TwinSight.Teleoperation
{
    // Optional hand-tracking/replay adapter. A local XR hand provider may push poses here.
    // No hand provider is installed automatically, and tracking expires without updates.
    public class ExternalPoseInput : TeleopInputSource
    {
        public float trackingTimeout = 0.15f;
        public override string SourceLabel => "External local pose input (provider required)";
        TeleopInputFrame frame;
        double lastUpdate = double.NegativeInfinity;
        public void Submit(TeleopInputFrame value)
        {
            frame = value;
            lastUpdate = Time.realtimeSinceStartupAsDouble;
        }
        public override TeleopInputFrame Read()
        {
            if (!RobotConfiguration.Finite(trackingTimeout) || trackingTimeout <= 0 ||
                Time.realtimeSinceStartupAsDouble - lastUpdate > trackingTimeout) return default;
            var value = frame;
            frame.enable = frame.stop = frame.switchMode = frame.switchView = frame.recenter = false;
            return value;
        }
    }
}
