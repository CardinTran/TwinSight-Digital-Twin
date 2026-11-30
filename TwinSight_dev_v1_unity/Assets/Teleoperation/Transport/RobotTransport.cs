using System;
using UnityEngine;

namespace TwinSight.Teleoperation
{
    [Serializable]
    public class RobotConfiguration
    {
        public string[] names = { "base_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint", "wrist_roll_joint", "gripper_joint" };
        public double[] minimumRad = { -.5, -.35, -.4, -.35, -.5, -.15 };
        public double[] maximumRad = { .5, .35, .4, .35, .5, .3 };
        public double[] maxVelocity = { .25, .25, .25, .25, .25, .25 };
        public double[] maxAcceleration = { .5, .5, .5, .5, .5, .5 };
        public Vector3 maximumBaseVelocity = new Vector3(.3f, .2f, 1f);
        public Vector3 maximumBaseAcceleration = new Vector3(.5f, .5f, 1f);

        public void Validate()
        {
            int count = names == null ? 0 : names.Length;
            if (count == 0 || minimumRad == null || maximumRad == null || maxVelocity == null || maxAcceleration == null ||
                minimumRad.Length != count || maximumRad.Length != count || maxVelocity.Length != count || maxAcceleration.Length != count)
                throw new ArgumentException("Joint configuration arrays must be nonempty and have equal lengths.");
            var unique = new System.Collections.Generic.HashSet<string>();
            for (int i = 0; i < count; i++)
                if (string.IsNullOrWhiteSpace(names[i]) || !unique.Add(names[i]) || !Finite(minimumRad[i]) || !Finite(maximumRad[i]) ||
                    minimumRad[i] >= maximumRad[i] || !Finite(maxVelocity[i]) || !Finite(maxAcceleration[i]) || maxVelocity[i] <= 0 || maxAcceleration[i] <= 0)
                    throw new ArgumentException("Invalid joint name, bound, velocity, or acceleration.");
            for (int i = 0; i < 3; i++)
                if (!Finite(maximumBaseVelocity[i]) || !Finite(maximumBaseAcceleration[i]) || maximumBaseVelocity[i] <= 0 || maximumBaseAcceleration[i] <= 0)
                    throw new ArgumentException("Base speed and acceleration limits must be finite and positive.");
        }
        public bool ValidJoints(double[] values)
        {
            if (values == null || values.Length != names.Length) return false;
            for (int i = 0; i < values.Length; i++)
                if (!Finite(values[i]) || values[i] < minimumRad[i]-1e-6 || values[i] > maximumRad[i]+1e-6) return false;
            return true;
        }
        public bool ValidBase(Vector3 velocity)
        {
            for (int i = 0; i < 3; i++)
                if (!Finite(velocity[i]) || Math.Abs(velocity[i]) > maximumBaseVelocity[i] + 1e-6) return false;
            return true;
        }
        public static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }

    public class RobotCommand
    {
        public double sentAt, utcStamp;
        public long sequence;
        public double[] joints;
        // ROS body FLU: x forward m/s, y left m/s, z CCW yaw rad/s.
        public Vector3 baseVelocity;
        public RobotCommand Copy() => new RobotCommand { sentAt = sentAt, utcStamp = utcStamp, sequence = sequence,
            joints = joints == null ? null : (double[])joints.Clone(), baseVelocity = baseVelocity };
    }

    public class RobotFeedback
    {
        public double[] joints = Array.Empty<double>();
        public Vector3 basePosition, baseVelocity;
        public Quaternion baseRotation = Quaternion.identity;
        public double sourceUtc, receivedAt;
        public long connectionEpoch;
        public bool connected, enabled, faulted;
        public string status = "Disabled", source = "Unknown";
        public LifecycleSnapshot lifecycle;
    }

    public abstract class RobotTransport : MonoBehaviour
    {
        public abstract RobotFeedback Feedback { get; }
        public virtual LifecycleSnapshot Lifecycle => LifecycleSnapshot.Unsupported();
        public virtual bool RequestLifecycle(string action,bool confirmed=false)=>false;
        public abstract void Initialize(RobotConfiguration configuration);
        public abstract void Tick(double now, float dt);
        public abstract void RequestEnable(bool enabled);
        public abstract bool SendCommand(RobotCommand command);
        public abstract void Stop(string reason);
        public abstract void Shutdown();
    }

    public static class RosCoordinates
    {
        public static Vector3 Position(double x, double y, double z) => new Vector3((float)-y, (float)z, (float)x);
        public static Quaternion Rotation(double x, double y, double z, double w) => new Quaternion((float)y, (float)-z, (float)-x, (float)w).normalized;
        public static double UtcNow => (DateTime.UtcNow.Ticks - new DateTime(1970, 1, 1).Ticks) / (double)TimeSpan.TicksPerSecond;
    }
}
