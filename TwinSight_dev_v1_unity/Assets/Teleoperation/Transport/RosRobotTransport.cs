using System;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Sensor;
using RosMessageTypes.Geometry;
using RosMessageTypes.Nav;
using RosMessageTypes.Std;
using System.Globalization;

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
        LifecycleSnapshot lifecycle=LifecycleSnapshot.Unsupported();
        public override LifecycleSnapshot Lifecycle=>lifecycle;
        double now, jointReceived = double.NegativeInfinity, odomReceived = double.NegativeInfinity;
        double armStatusReceived = double.NegativeInfinity, baseStatusReceived = double.NegativeInfinity;
        double jointStamp, odomStamp;
        long lastSequence = -1;
        string armState = "", baseState = "";
        bool enableRequested, stopping;
        double enableRequestedAt;
        double lifecycleReceived=double.NegativeInfinity,lastLifecycleStamp,nextHeartbeat;

        public override void Initialize(RobotConfiguration configuration)
        {
            config = configuration; config.Validate();
            jointReceived=odomReceived=armStatusReceived=baseStatusReceived=double.NegativeInfinity;
            jointStamp=odomStamp=0;lastSequence=-1;armState=baseState="";
            enableRequested=stopping=false;
            lifecycle=LifecycleSnapshot.Unsupported();lifecycleReceived=double.NegativeInfinity;lastLifecycleStamp=0;nextHeartbeat=0;
            ros = ROSConnection.GetOrCreateInstance();
            ros.RegisterPublisher<JointStateMsg>(armCommands, queue_size: 1);
            ros.RegisterPublisher<TwistStampedMsg>(baseCommands, queue_size: 1);
            ros.RegisterPublisher<StringMsg>("/arm/heartbeat",queue_size:1);
            ros.RegisterRosService<SetBoolRequest, SetBoolResponse>("/arm/enable");
            ros.RegisterRosService<SetBoolRequest, SetBoolResponse>("/base/enable");
            ros.RegisterRosService<TriggerRequest, TriggerResponse>("/arm/stop");
            ros.RegisterRosService<TriggerRequest, TriggerResponse>("/base/stop");
            foreach(string action in new[]{"initialize","home","park","shutdown","reset_fault","cancel"})
                ros.RegisterRosService<TriggerRequest,TriggerResponse>("/arm/"+action);
            ros.RegisterRosService<SetBoolRequest,SetBoolResponse>("/arm/confirm_parked");
            ros.RegisterRosService<SetBoolRequest,SetBoolResponse>("/arm/confirm_support");
            ros.Subscribe<JointStateMsg>(jointStates, ReceiveJoints);
            ros.Subscribe<OdometryMsg>(odometry, ReceiveOdometry);
            ros.Subscribe<StringMsg>("/arm/status", value => { armState = value.data; armStatusReceived = now; });
            ros.Subscribe<StringMsg>("/base/status", value => { baseState = value.data; baseStatusReceived = now; });
            ros.Subscribe<StringMsg>("/arm/lifecycle",ReceiveLifecycle);
            feedback = new RobotFeedback { source = expectMockArm ? "ROS / MOCK ARM" : "ROS / hardware estimates", status = "Waiting for lifecycle authority" };
        }

        void ReceiveLifecycle(StringMsg message)
        {
            if(message==null||string.IsNullOrWhiteSpace(message.data))return;
            try
            {
                var value=JsonUtility.FromJson<LifecycleSnapshot>(message.data);
                if(value==null||value.schema_version!=1||string.IsNullOrEmpty(value.state)||!FreshStamp(value.stamp_sec,lastLifecycleStamp))return;
                if(value.mode!=(expectMockArm?"mock":"real"))return;
                if(value.joint_names==null||value.joint_names.Length!=config.names.Length)return;
                for(int i=0;i<config.names.Length;i++)if(value.joint_names[i]!=config.names[i])return;
                lifecycle=value;lastLifecycleStamp=value.stamp_sec;lifecycleReceived=now;feedback.lifecycle=lifecycle;
                if(!value.position_valid){feedback.joints=Array.Empty<double>();feedback.receivedAt=now;feedback.sourceUtc=value.stamp_sec;}
            }
            catch(ArgumentException){feedback.status="Malformed lifecycle status rejected";}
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
            if(ros.HasConnectionThread&&!ros.HasConnectionError&&now>=nextHeartbeat)
            {
                nextHeartbeat=now+.2;
                ros.Publish("/arm/heartbeat",new StringMsg(RosCoordinates.UtcNow.ToString("R",CultureInfo.InvariantCulture)));
            }
            bool connected = !ros.HasConnectionError && ros.HasConnectionThread &&
                now-lifecycleReceived<feedbackTimeoutSeconds && RosCoordinates.UtcNow-lifecycle.stamp_sec<feedbackTimeoutSeconds &&
                now - odomReceived < feedbackTimeoutSeconds && now - baseStatusReceived < feedbackTimeoutSeconds &&
                RosCoordinates.UtcNow - odomStamp < feedbackTimeoutSeconds &&
                (!lifecycle.position_valid||(now-jointReceived<feedbackTimeoutSeconds&&RosCoordinates.UtcNow-jointStamp<feedbackTimeoutSeconds));
            if (connected != feedback.connected)
            {
                feedback.connectionEpoch++;
                if (!connected) Stop("Communication/feedback lost - enable required");
                else { enableRequested = false; feedback.status = "Connected - enable required"; }
            }
            feedback.connected = connected;
            feedback.faulted = lifecycle.state=="FAULT"||lifecycle.state=="POWER_OFF" || baseState.Contains("fault");
            bool controllersEnabled = lifecycle.state=="TELEOPERATION"&&lifecycle.motion_enabled && baseState == (expectMockArm ? "base mock enabled" : "base real enabled");
            if (enableRequested && !controllersEnabled && now - enableRequestedAt > 2)
                Stop("Controller enable acknowledgement timed out - enable required");
            if (enableRequested && feedback.enabled && (!controllersEnabled || feedback.faulted))
                Stop("Controller stopped/faulted - enable required");
            feedback.enabled = connected && enableRequested && controllersEnabled && !feedback.faulted;
            if (feedback.enabled) feedback.status = "Enabled / ROS";
            else if (!connected) feedback.status = "Waiting for fresh lifecycle, odometry and applicable joint feedback";
            else feedback.status=lifecycle.state+(string.IsNullOrEmpty(lifecycle.fault_reason)?"":" / "+lifecycle.fault_reason);
            feedback.lifecycle=lifecycle;
        }
        public override void RequestEnable(bool enabled)
        {
            if (!enabled) { Stop("Disabled by operator"); return; }
            if (!feedback.connected || feedback.faulted || (!expectMockArm && !hardwareConfigurationConfirmed))
            { feedback.status = "Enable rejected: connection, fault or hardware commissioning gate"; return; }
            if (!lifecycle.Can("enable") || lifecycle.state!="READY" || !lifecycle.position_valid ||
                !baseState.StartsWith(expectMockArm ? "base mock " : "base real ", StringComparison.Ordinal))
            { feedback.status = "Enable rejected: robot lifecycle is not READY or modes do not match"; return; }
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
            if (command == null || !feedback.enabled || !feedback.connected || feedback.faulted || lifecycle.state!="TELEOPERATION") return false;
            double age = RosCoordinates.UtcNow - command.utcStamp;
            if (!RobotConfiguration.Finite(command.utcStamp) || !RobotConfiguration.Finite(command.sentAt) ||
                command.sentAt > now + 1e-5 || now - command.sentAt >= feedbackTimeoutSeconds || age < 0 || age >= feedbackTimeoutSeconds ||
                command.sequence <= lastSequence || !config.ValidBase(command.baseVelocity) ||
                (command.joints != null && !config.ValidJoints(command.joints)))
            { Stop("Invalid/stale outgoing command - enable required"); return false; }
            lastSequence = command.sequence;
            if (command.joints != null)
            {
                ros.Publish(armCommands, RosCommandMessages.Joints(config,command));
            }
            ros.Publish(baseCommands, RosCommandMessages.Base(config,command));
            return true;
        }
        public override bool RequestLifecycle(string action,bool confirmed=false)
        {
            action=LifecycleSnapshot.Canonical(action);
            if(ros==null||ros.HasConnectionError||now-lifecycleReceived>=feedbackTimeoutSeconds||!lifecycle.Can(action))return false;
            if(action=="enable"){RequestEnable(true);return enableRequested;}
            if(action=="disable")
            {
                enableRequested=false;feedback.enabled=false;
                ros.SendServiceMessage<SetBoolResponse>("/arm/enable",new SetBoolRequest(false),r=>{if(!r.success)feedback.status="Disable rejected: "+r.message;});
                ros.SendServiceMessage<TriggerResponse>("/base/stop",new TriggerRequest(),_=>{});return true;
            }
            if((action=="confirm_parked"||action=="confirm_support")&&!confirmed)return false;
            enableRequested=false;feedback.enabled=false;
            // A new asynchronous operation creates a new stop obligation (tracking may be lost during homing).
            if(action=="initialize"||action=="home"||action=="park"||action=="shutdown")stopping=false;
            ros.SendServiceMessage<TriggerResponse>("/base/stop",new TriggerRequest(),_=>{});
            if(action=="confirm_parked"||action=="confirm_support")
                ros.SendServiceMessage<SetBoolResponse>("/arm/"+action,new SetBoolRequest(true),r=>{if(!r.success)feedback.status="Lifecycle request rejected: "+r.message;});
            else if(Array.IndexOf(new[]{"initialize","home","park","shutdown","reset_fault","cancel"},action)>=0)
                ros.SendServiceMessage<TriggerResponse>("/arm/"+action,new TriggerRequest(),r=>{if(!r.success)feedback.status="Lifecycle request rejected: "+r.message;});
            else return false;
            return true;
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
            ros.Unsubscribe("/arm/lifecycle");
            if(ros.HasConnectionThread) ros.Disconnect();
            ros = null;
        }
        void OnDisable() { Shutdown(); }
    }
}
