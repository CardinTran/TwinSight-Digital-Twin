using System;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Sensor;
using RosMessageTypes.Geometry;
using RosMessageTypes.Nav;
using RosMessageTypes.Std;

namespace TwinSight.Teleoperation
{
    public class RosRobotTransport : RobotTransport
    {
        [Tooltip("Explicit commissioning gate. Keep off until geometry, calibration and base guard are verified.")]
        public bool hardwareConfigurationConfirmed;
        public bool expectMockArm = true;
        [Min(.1f)] public float feedbackTimeoutSeconds = .5f;
        public string armCommands = "/arm/joint_commands", jointStates = "/arm/joint_states", odometry = "/odom";
        public string baseCommands = "/base/cmd_vel_stamped";
        RobotConfiguration config;
        ROSConnection ros;
        RobotFeedback feedback = new RobotFeedback { source = "ROS", status = "Not initialized" };
        public override RobotFeedback Feedback => feedback;
        double now, jointReceived = double.NegativeInfinity, odomReceived = double.NegativeInfinity;
        double armStatusReceived = double.NegativeInfinity, baseStatusReceived = double.NegativeInfinity;
        double jointStamp, odomStamp;
        long lastSequence = -1;
        string armState = "", baseState = "";
        bool enableRequested, stopping;
        double enableRequestedAt;

        public override void Initialize(RobotConfiguration configuration)
        {
            config = configuration; config.Validate();
            ros = ROSConnection.GetOrCreateInstance();
            ros.RegisterPublisher<JointStateMsg>(armCommands, queue_size: 1);
            ros.RegisterPublisher<TwistStampedMsg>(baseCommands, queue_size: 1);
            ros.RegisterRosService<SetBoolRequest, SetBoolResponse>("/arm/enable");
            ros.RegisterRosService<SetBoolRequest, SetBoolResponse>("/base/enable");
            ros.RegisterRosService<TriggerRequest, TriggerResponse>("/arm/stop");
            ros.RegisterRosService<TriggerRequest, TriggerResponse>("/base/stop");
            ros.Subscribe<JointStateMsg>(jointStates, ReceiveJoints);
            ros.Subscribe<OdometryMsg>(odometry, ReceiveOdometry);
            ros.Subscribe<StringMsg>("/arm/status", value => { armState = value.data; armStatusReceived = now; });
            ros.Subscribe<StringMsg>("/base/status", value => { baseState = value.data; baseStatusReceived = now; });
            feedback = new RobotFeedback { joints = new double[config.names.Length], source = expectMockArm ? "ROS / MOCK ARM" : "ROS / hardware estimates", status = "Waiting for guarded controllers" };
        }

        bool FreshStamp(double stamp, double previous)
        {
            double age = RosCoordinates.UtcNow - stamp;
            return RobotConfiguration.Finite(stamp) && stamp > previous && age >= -.05 && age < feedbackTimeoutSeconds;
        }
        void ReceiveJoints(JointStateMsg message)
        {
            if (config == null || message.name == null || message.position == null || message.name.Length != message.position.Length) return;
            double stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9;
            if (!FreshStamp(stamp, jointStamp)) return;
            var values = new double[config.names.Length];
            var unique = new System.Collections.Generic.HashSet<string>(message.name);
            if (unique.Count != message.name.Length) return;
            for (int i = 0; i < values.Length; i++)
            {
                int index = Array.IndexOf(message.name, config.names[i]);
                if (index < 0) return;
                values[i] = message.position[index];
            }
            if (!config.ValidJoints(values)) return;
            feedback.joints = values; jointStamp = stamp; jointReceived = now;
            feedback.sourceUtc = stamp; feedback.receivedAt = now;
        }
        void ReceiveOdometry(OdometryMsg message)
        {
            double stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9;
            if (!FreshStamp(stamp, odomStamp)) return;
            var p = message.pose.pose.position; var q = message.pose.pose.orientation;
            var v = message.twist.twist;
            double[] values = { p.x, p.y, p.z, q.x, q.y, q.z, q.w, v.linear.x, v.linear.y, v.angular.z };
            foreach (double value in values) if (!RobotConfiguration.Finite(value)) return;
            double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
            if (norm < .5 || norm > 1.5) return;
            feedback.basePosition = RosCoordinates.Position(p.x, p.y, p.z);
            feedback.baseRotation = RosCoordinates.Rotation(q.x, q.y, q.z, q.w);
            feedback.baseVelocity = new Vector3((float)v.linear.x, (float)v.linear.y, (float)v.angular.z);
            odomStamp = stamp; odomReceived = now;
        }

        public override void Tick(double monotonicNow, float dt)
        {
            now = monotonicNow;
            if (ros == null) return;
            bool connected = !ros.HasConnectionError && ros.HasConnectionThread &&
                now - jointReceived < feedbackTimeoutSeconds && now - odomReceived < feedbackTimeoutSeconds &&
                now - armStatusReceived < feedbackTimeoutSeconds && now - baseStatusReceived < feedbackTimeoutSeconds &&
                RosCoordinates.UtcNow - jointStamp < feedbackTimeoutSeconds && RosCoordinates.UtcNow - odomStamp < feedbackTimeoutSeconds;
            if (connected != feedback.connected)
            {
                feedback.connectionEpoch++;
                if (!connected) Stop("Communication/feedback lost - enable required");
                else { enableRequested = false; feedback.status = "Connected - enable required"; }
            }
            feedback.connected = connected;
            feedback.faulted = armState.Contains("fault") || baseState.Contains("fault");
            string mode = expectMockArm ? "mock enabled" : "real enabled";
            bool controllersEnabled = armState == mode && baseState == (expectMockArm ? "base mock enabled" : "base real enabled");
            if (enableRequested && !controllersEnabled && now - enableRequestedAt > 2)
                Stop("Controller enable acknowledgement timed out - enable required");
            if (enableRequested && feedback.enabled && (!controllersEnabled || feedback.faulted))
                Stop("Controller stopped/faulted - enable required");
            feedback.enabled = connected && enableRequested && controllersEnabled && !feedback.faulted;
            if (feedback.enabled) feedback.status = "Enabled / ROS";
            else if (!connected) feedback.status = "Waiting for fresh joints, odometry and controller heartbeats";
        }
        public override void RequestEnable(bool enabled)
        {
            if (!enabled) { Stop("Disabled by operator"); return; }
            if (!feedback.connected || feedback.faulted || (!expectMockArm && !hardwareConfigurationConfirmed))
            { feedback.status = "Enable rejected: connection, fault or hardware commissioning gate"; return; }
            if (!armState.StartsWith(expectMockArm ? "mock " : "real ", StringComparison.Ordinal) ||
                !baseState.StartsWith(expectMockArm ? "base mock " : "base real ", StringComparison.Ordinal))
            { feedback.status = "Enable rejected: controller mock/hardware modes do not match"; return; }
            stopping = false; enableRequested = true; enableRequestedAt = now;
            ros.SendServiceMessage<SetBoolResponse>("/arm/enable", new SetBoolRequest(true), value => {
                if (!value.success && enableRequested) Stop("Arm enable rejected: " + value.message);
            });
            ros.SendServiceMessage<SetBoolResponse>("/base/enable", new SetBoolRequest(true), value => {
                if (!value.success && enableRequested) Stop("Base enable rejected: " + value.message);
            });
            feedback.status = "Enable requested - awaiting both controllers";
        }
        public override bool SendCommand(RobotCommand command)
        {
            if (command == null || !feedback.enabled || !feedback.connected || feedback.faulted) return false;
            double age = RosCoordinates.UtcNow - command.utcStamp;
            if (!RobotConfiguration.Finite(command.utcStamp) || !RobotConfiguration.Finite(command.sentAt) ||
                command.sentAt > now + 1e-5 || now - command.sentAt >= feedbackTimeoutSeconds || age < 0 || age >= feedbackTimeoutSeconds ||
                command.sequence <= lastSequence || !config.ValidBase(command.baseVelocity) ||
                (command.joints != null && !config.ValidJoints(command.joints)))
            { Stop("Invalid/stale outgoing command - enable required"); return false; }
            lastSequence = command.sequence;
            if (command.joints != null)
            {
                var message = new JointStateMsg { name = (string[])config.names.Clone(), position = (double[])command.joints.Clone() };
                Stamp(message.header.stamp, command.utcStamp);
                ros.Publish(armCommands, message);
            }
            var twist = new TwistStampedMsg(); Stamp(twist.header.stamp, command.utcStamp);
            twist.header.frame_id = "base_link";
            twist.twist.linear.x = command.baseVelocity.x; twist.twist.linear.y = command.baseVelocity.y; twist.twist.angular.z = command.baseVelocity.z;
            ros.Publish(baseCommands, twist);
            return true;
        }
        static void Stamp(RosMessageTypes.BuiltinInterfaces.TimeMsg stamp, double seconds)
        {
#if ROS2
            stamp.sec = (int)Math.Floor(seconds);
#else
            stamp.sec = (uint)Math.Floor(seconds);
#endif
            stamp.nanosec = (uint)((seconds - Math.Floor(seconds)) * 1e9);
        }
        public override void Stop(string reason)
        {
            enableRequested = false; feedback.enabled = false; feedback.status = reason;
            if (ros == null || stopping || ros.HasConnectionError) return;
            stopping = true;
            // Both services latch stopped. Their watchdogs remain authoritative if the link is gone.
            ros.SendServiceMessage<TriggerResponse>("/arm/stop", new TriggerRequest(), _ => { });
            ros.SendServiceMessage<TriggerResponse>("/base/stop", new TriggerRequest(), _ => { });
        }
        public override void Shutdown()
        {
            Stop("Transport shutdown");
            if (ros == null) return;
            ros.Unsubscribe(jointStates); ros.Unsubscribe(odometry); ros.Unsubscribe("/arm/status"); ros.Unsubscribe("/base/status");
            ros = null;
        }
        void OnDisable() { Shutdown(); }
    }
}
