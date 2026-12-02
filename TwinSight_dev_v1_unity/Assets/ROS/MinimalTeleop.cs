using System;
using System.Globalization;
using UnityEngine;
using UnityEngine.UI;
using UnityEngine.XR.ARFoundation;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Std;
using RosMessageTypes.Geometry;
using RosMessageTypes.Sensor;
using TwinSight.Teleoperation;

// Minimal hardware coordinator. Reuses Quest input, CAD IK, coordinate/message
// conversion and the existing robot-side watchdog/lifecycle authorities.
public sealed class MinimalTeleop : MonoBehaviour
{
    [Serializable] public class ArmStatus : LifecycleSnapshot
    {
        public bool calibration_ready;
        public bool feedback_fresh;
        public string controller_epoch;
        public double[] minimum_rad, maximum_rad, velocity_rad_s, acceleration_rad_s2;
    }
    public QuestControllerInput input;
    public ArmPreviewIK arm;
    public Transform trackingSpace;
    public Text hud;
    public bool explicitMock;
    [Tooltip("Start in ARM and disable all wheel publishing and mode switching.")]
    public bool armOnly = true;
    [Tooltip("Confirm the chassis is physically immobilized before a real arm-only session.")]
    public bool chassisImmobilized;
    [Tooltip("Keep off until actual CAD pivots, servo directions, mount and tool mapping are physically verified.")]
    public bool physicalGeometryConfirmed;
    [Tooltip("Optional opaque CAD fallback. Use only with an observer who can see the robot.")]
    public bool showFallbackArm;
    [Range(.01f, .5f)] public float handScale = .1f;
    ROSConnection ros;
    ArmStatus status;
    string baseStatus = "", notice = "Motion disabled: release grips, press X";
    double armAt = double.NegativeInfinity, baseAt = double.NegativeInfinity, nextSend;
    bool armMode, armed, enabling, clutch, needRelease = true, focused = true, paused;
    int requestGeneration, stopsPending;
    double enableDeadline, enabledStatusDeadline, stopDeadline;
    bool baseStopAcknowledged, baseWasReachable, loggedDriveCommand, loggedDriveMotion;
    bool configurationLoaded;
    string feedbackIssue = "Waiting for arm lifecycle status";
    double armEnableStamp, rateWindow, measuredRate;
    int publishedInWindow;
    bool stopOnReconnect;
    Pose handOrigin, toolOrigin, desired;
    Pose workspaceOrigin;
    float rollOrigin, gripTriggerOrigin, gripperTarget;
    bool gripperInputMoved;
    double[] held;
    RobotConfiguration config;
    string Mode => explicitMock ? "mock" : "real";
    bool Link => ros && ros.HasConnectionThread && !ros.HasConnectionError;
    bool FreshArm => status != null && Time.realtimeSinceStartupAsDouble-armAt < .5 &&
        RosCoordinates.UtcNow-status.stamp_sec >= -.05 && RosCoordinates.UtcNow-status.stamp_sec < .5 && status.mode == Mode;
    bool FreshBase => Time.realtimeSinceStartupAsDouble-baseAt < .5 && baseStatus.StartsWith("base " + Mode + " ", StringComparison.Ordinal);
    bool ReadyArm => ArmBlockReason() == null;
    string ArmBlockReason()
    {
        if(!Link) return "ROS-TCP disconnected";
        if(!FreshArm) return feedbackIssue;
        if(status.state=="FAULT") return "Arm fault: "+status.fault_reason;
        if(!status.calibration_ready) return "Saved arm calibration is unverified";
        if(!explicitMock && !physicalGeometryConfirmed) return "Physical geometry is unconfirmed";
        if(armOnly && !explicitMock && !chassisImmobilized) return "Immobilize chassis and confirm it in Inspector";
        if(status.state!="READY" && status.state!="TELEOPERATION") return "Arm lifecycle: "+status.state+"; run ready.sh";
        if(!configurationLoaded) return "Calibrated joint limits missing or invalid";
        if(!status.position_valid || !status.commanded_valid || !status.outputs_known || !status.outputs_enabled ||
            !status.feedback_fresh || !config.ValidJoints(status.commanded))
            return "Arm has no fresh valid commanded joint pose with known enabled outputs";
        return null;
    }
    bool DriveArmSafe => FreshArm ? status.state=="UNKNOWN" || status.state=="PARKED" || status.state=="READY" || status.state=="FAULT" || status.state=="POWER_OFF" :
        double.IsNegativeInfinity(armAt) || Time.realtimeSinceStartupAsDouble-armAt>1.5;
    bool LifecycleMoving => FreshArm && (status.state=="HOMING" || status.state=="PARKING" || status.state=="INITIALIZING" ||
        status.state=="PREFLIGHT_CHECK" || status.state=="SERVO_ENABLING");
    void Start()
    {
        ros = ROSConnection.GetOrCreateInstance();
        config = new RobotConfiguration();
        armMode=armOnly;
        ros.RegisterPublisher<JointStateMsg>("/arm/joint_commands", queue_size:1, latch:false);
        ros.RegisterPublisher<StringMsg>("/arm/heartbeat", queue_size:1, latch:false);
        ros.RegisterRosService<SetBoolRequest,SetBoolResponse>("/arm/enable");
        ros.RegisterRosService<TriggerRequest,TriggerResponse>("/arm/stop");
        if(!armOnly)
        {
            ros.RegisterPublisher<TwistStampedMsg>("/base/cmd_vel_stamped", queue_size:1, latch:false);
            ros.RegisterRosService<SetBoolRequest,SetBoolResponse>("/base/enable");
            ros.RegisterRosService<TriggerRequest,TriggerResponse>("/base/stop");
            ros.Subscribe<StringMsg>("/base/status", m => { baseStatus=m.data; baseAt=Time.realtimeSinceStartupAsDouble; });
        }
        ros.Subscribe<StringMsg>("/arm/lifecycle", ReceiveArm);
        var head=trackingSpace.GetComponentInChildren<Camera>();
        if(head)
        {
            var passthrough=head.GetComponent<ARCameraManager>();
            if(passthrough) passthrough.enabled=!showFallbackArm;
            head.backgroundColor=showFallbackArm ? new Color(.10f,.12f,.15f,1) : Color.clear;
        }
        foreach (var renderer in arm.GetComponentsInChildren<Renderer>(true)) renderer.enabled=showFallbackArm;
        if(showFallbackArm)
        {
            var fill=new GameObject("CAD fallback light").AddComponent<Light>();
            fill.transform.SetParent(transform,false);
            fill.transform.rotation=Quaternion.Euler(50,-30,0);
            fill.type=LightType.Directional;
            fill.intensity=1;
        }
    }
    void ReceiveArm(StringMsg msg)
    {
        try
        {
            var value=JsonUtility.FromJson<ArmStatus>(msg.data);
            if(value==null || value.schema_version!=1 || value.mode!=Mode || value.joint_names==null || value.joint_names.Length!=6)
            { feedbackIssue="Arm status schema, hardware mode, or joint count mismatch"; return; }
            double age=RosCoordinates.UtcNow-value.stamp_sec;
            if(!RobotConfiguration.Finite(age) || age < -.05 || age > .5)
            { feedbackIssue=$"Arm status clock age {age*1000:F0} ms; check Windows/Pi UTC"; return; }
            if(status!=null && value.controller_epoch==status.controller_epoch && value.stamp_sec<=status.stamp_sec) return;
            for(int i=0;i<6;i++) if(value.joint_names[i]!=arm.joints[i].rosName)
            { feedbackIssue="Arm joint name/order differs from CAD IK"; return; }
            if(armMode && status!=null && status.controller_epoch!=value.controller_epoch) StopMotion("Arm restarted; explicit recovery required");
            status=value; armAt=Time.realtimeSinceStartupAsDouble;
            configurationLoaded=false;
            if(value.minimum_rad==null || value.maximum_rad==null || value.velocity_rad_s==null || value.acceleration_rad_s2==null ||
                value.minimum_rad.Length!=6 || value.maximum_rad.Length!=6 || value.velocity_rad_s.Length!=6 || value.acceleration_rad_s2.Length!=6) return;
            config.minimumRad=value.minimum_rad;config.maximumRad=value.maximum_rad;
            config.maxVelocity=value.velocity_rad_s;config.maxAcceleration=value.acceleration_rad_s2;config.Validate();
            for(int i=0;i<6;i++)
            {
                arm.joints[i].minimumRad=(float)value.minimum_rad[i];arm.joints[i].maximumRad=(float)value.maximum_rad[i];
                arm.joints[i].maxVelocityRadS=(float)value.velocity_rad_s[i];arm.joints[i].maxAccelerationRadS2=(float)value.acceleration_rad_s2[i];
            }
            configurationLoaded=true;
            // Seed from authoritative commanded estimate only while the clutch is released.
            if(!armed && value.position_valid && value.commanded_valid &&
                config.ValidJoints(value.commanded) && arm.SetAngles(value.commanded))
                held=(double[])value.commanded.Clone();
            feedbackIssue="Waiting for fresh arm lifecycle status";
        }
        catch(Exception ex) { if(armMode) StopMotion("Invalid arm status: "+ex.Message); }
    }
    void Update()
    {
        if(!ros || !input || !arm) return;
        var frame=input.Read();
        bool baseReachable=!armOnly && Link && FreshBase;
        if(baseReachable && !baseWasReachable && !enabling && !armed)
            StopMotion("Confirming base stop before DRIVE enable");
        else if(!baseReachable && baseWasReachable)
            baseStopAcknowledged=false;
        baseWasReachable=baseReachable;
        if(armOnly && stopOnReconnect && Link && FreshArm)
            StopMotion("ROS-TCP recovered; confirming arm stop");
        bool tracked=frame.headTracked && frame.leftTracked && frame.rightTracked && focused && !paused;
        bool desktopBlocked=!explicitMock && input.DesktopInputActive;
        tracked &= !desktopBlocked;
        float rotationNorm=Quaternion.Dot(frame.rightPose.rotation,frame.rightPose.rotation);
        tracked &= (armMode || (RobotConfiguration.Finite(frame.moveStick.x) && RobotConfiguration.Finite(frame.moveStick.y) &&
            RobotConfiguration.Finite(frame.turnStick.x))) && RobotConfiguration.Finite(frame.gripper) && frame.gripper>=0 && frame.gripper<=1 &&
            rotationNorm>.5f && rotationNorm<1.5f &&
            RobotConfiguration.Finite(frame.rightPose.position.x) && RobotConfiguration.Finite(frame.rightPose.position.y) && RobotConfiguration.Finite(frame.rightPose.position.z) &&
            RobotConfiguration.Finite(frame.rightPose.rotation.x) && RobotConfiguration.Finite(frame.rightPose.rotation.y) &&
            RobotConfiguration.Finite(frame.rightPose.rotation.z) && RobotConfiguration.Finite(frame.rightPose.rotation.w);
        if(enabling && Time.realtimeSinceStartupAsDouble>enableDeadline) StopMotion("Enable service timed out");
        if(armed && !armMode && Time.realtimeSinceStartupAsDouble>enabledStatusDeadline && baseStatus!="base "+Mode+" enabled")
            StopMotion(baseStatus + "; release grips and press X again");
        if(stopsPending>0 && stopDeadline>0 && Time.realtimeSinceStartupAsDouble>stopDeadline)
        {
            stopDeadline=0;
            notice="Stop acknowledgement timed out. Press B to retry or reconnect.";
            Debug.LogWarning("[TwinSight] "+notice);
        }
        if(armed && !armMode && !DriveArmSafe) StopMotion("Arm operation active; DRIVE inhibited");
        if(!tracked && LifecycleMoving && stopsPending==0 && stopDeadline==0)
            StopMotion("Tracking lost during arm lifecycle motion");
        string blocked=armMode?ArmBlockReason():!Link?"ROS-TCP disconnected":!FreshBase?"Base status stale":null;
        string trackingBlock=desktopBlocked?"Real hardware requires tracked Quest input":!focused?"Application lost focus":paused?"Application paused":!frame.headTracked?"Headset tracking unavailable":
            !frame.leftTracked?"Left controller tracking unavailable":!frame.rightTracked?"Right controller tracking unavailable":
            !tracked?"Invalid controller input":null;
        blocked=trackingBlock??blocked;
        if((armed || enabling) && blocked!=null) StopMotion(blocked);
        if(armed && armMode && Time.realtimeSinceStartupAsDouble>enabledStatusDeadline && !ArmAuthorityActive)
            StopMotion("Arm did not confirm TELEOPERATION after enable; lifecycle is "+status.state);
        if(frame.stop || frame.switchView) StopMotion("Software stop; holding arm. Release grips and press X to resume");
        if(frame.switchMode && !armOnly)
        {
            StopMotion("Mode changed; release grips and press X");
            if(!armMode && !ReadyArm) notice="ARM blocked: needs READY, saved calibration and physical geometry confirmation";
            else armMode=!armMode;
        }
        if(!frame.armClutch && !frame.baseClutch) needRelease=false;
        if(frame.enable && !armed && !enabling && !frame.stop && !frame.switchView)
        {
            if(blocked!=null) notice=blocked;
            else if(frame.armClutch || frame.baseClutch) notice="Release both grips before pressing X";
            else if(stopsPending>0 || (!armOnly && !baseStopAcknowledged))
            {
                if(stopsPending==0 || stopDeadline==0)
                    StopMotion("Confirming robot stop; press X again after acknowledgement");
            }
            else if(armMode && status.state!="READY")
                StopMotion("Arm is already in TELEOPERATION; stopping before a new enable");
            else if(!armMode && !DriveArmSafe) notice="DRIVE blocked while arm operation is active";
            else if(armMode && !arm.SetAngles(status.commanded)) notice="IK rejected the commanded joint pose";
            else
            {
                if(armMode)
                {
                    held=(double[])status.commanded.Clone();
                    workspaceOrigin=new Pose(arm.toolTip.position,arm.toolTip.rotation);
                    armEnableStamp=status.stamp_sec;
                }
                enabling=true; enableDeadline=Time.realtimeSinceStartupAsDouble+3; int generation=++requestGeneration;
                string service=armMode?"/arm/enable":"/base/enable";
                ros.SendServiceMessage<SetBoolResponse>(service,new SetBoolRequest(true),r=>{
                    if(generation!=requestGeneration)
                    {
                        if(r.success && !armed && !enabling)
                        {
                            if(service=="/arm/enable") stopOnReconnect=true;
                            StopMotion("Late enable reply; confirming stop again");
                        }
                        return;
                    }
                    enabling=false;armed=r.success;needRelease=true;notice=r.message;enabledStatusDeadline=Time.realtimeSinceStartupAsDouble+.4;
                    loggedDriveCommand=loggedDriveMotion=false;
                    Debug.Log($"[TwinSight] {service}: success={r.success}, {r.message}");
                });
            }
        }
        bool heldGrip=armed && !needRelease && (armMode?ArmAuthorityActive && frame.armClutch:frame.baseClutch);
        if(armMode && heldGrip && !clutch)
        {
            arm.SetAngles(held);arm.ResetMotion();
            handOrigin=LocalPose(frame.rightPose);toolOrigin=new Pose(arm.toolTip.position,arm.toolTip.rotation);
            desired=toolOrigin;rollOrigin=arm.joints[4].angleRad;clutch=true;
            gripTriggerOrigin=frame.gripper;
            gripperTarget=arm.joints[5].angleRad;
            gripperInputMoved=false;
        }
        else if(!heldGrip && clutch)
        {
            clutch=false;
            if(ReadyArm && arm.SetAngles(status.commanded)) held=(double[])status.commanded.Clone();
            arm.ResetMotion();
        }
        else if(armMode && heldGrip)
        {
            Pose hand=LocalPose(frame.rightPose);
            Vector3 point=toolOrigin.position+trackingSpace.TransformDirection(hand.position-handOrigin.position)*handScale;
            Quaternion local=hand.rotation*Quaternion.Inverse(handOrigin.rotation);
            Quaternion rotation=trackingSpace.rotation*local*Quaternion.Inverse(trackingSpace.rotation)*toolOrigin.rotation;
            float dt=Mathf.Clamp(Time.unscaledDeltaTime,.001f,.05f);
            // One conservative envelope per enable, so repeated gripping cannot extend it.
            point=workspaceOrigin.position+Vector3.ClampMagnitude(point-workspaceOrigin.position,.04f);
            rotation=Quaternion.RotateTowards(workspaceOrigin.rotation,rotation,20);
            desired.position=Vector3.MoveTowards(desired.position,point,.04f*dt);
            desired.rotation=Quaternion.RotateTowards(desired.rotation,rotation,25*dt);
            Vector3 axis=arm.joints[4].pivot.TransformDirection(arm.joints[4].axis).normalized;
            Vector3 from=Vector3.ProjectOnPlane(toolOrigin.rotation*Vector3.up,axis);
            Vector3 to=Vector3.ProjectOnPlane(desired.rotation*Vector3.up,axis);
            float twist=from.sqrMagnitude>.000001f&&to.sqrMagnitude>.000001f?Vector3.SignedAngle(from,to,axis)*Mathf.Deg2Rad:0;
            float roll=Mathf.Clamp(rollOrigin+twist,arm.joints[4].minimumRad,arm.joints[4].maximumRad);
            gripperInputMoved|=Mathf.Abs(frame.gripper-gripTriggerOrigin)>.03f;
            if(gripperInputMoved)
            {
                float target=Mathf.Lerp(arm.joints[5].minimumRad,arm.joints[5].maximumRad,frame.gripper);
                gripperTarget=Mathf.MoveTowards(gripperTarget,target,Mathf.Min(.15f,arm.joints[5].maxVelocityRadS)*dt);
            }
            if(arm.SolvePose(desired.position,desired.rotation,true,dt,gripperTarget,roll))
            {
                held=arm.Angles();
                // IK transforms use floats. Keep round-off at the endpoints inside
                // the controller's exact double precision calibration bounds.
                if(config.ValidJoints(held))
                    for(int i=0;i<held.Length;i++)
                        held[i]=Math.Max(config.minimumRad[i],Math.Min(config.maximumRad[i],held[i]));
                else StopMotion("IK result exceeded calibrated joint limits");
            }
            notice=arm.LastStatus;
        }
        double now=Time.realtimeSinceStartupAsDouble;
        if(now>=nextSend && Link)
        {
            nextSend=now-nextSend>=.05 ? now+.05 : nextSend+.05;
            if(tracked)ros.Publish("/arm/heartbeat",new StringMsg(RosCoordinates.UtcNow.ToString("R",CultureInfo.InvariantCulture)));
            if(armed && tracked && (armMode?ArmAuthorityActive:FreshBase))
            {
                var command=new RobotCommand {utcStamp=RosCoordinates.UtcNow,joints=held};
                if(armMode && ReadyArm)
                {
                    // Holding targets refresh the arm watchdog; no wheel targets in ARM.
                    command.baseVelocity=Vector3.zero;
                    ros.Publish("/arm/joint_commands",RosCommandMessages.Joints(config,command));
                    publishedInWindow++;
                }
                else if(!armMode && !armOnly)
                {
                    var message=RosCommandMessages.Base(config,command);
                    // ROS velocities are float64. Scale stick input in double precision
                    // so full stick exactly matches the Pi's 0.3 / 0.2 limits.
                    if(heldGrip)
                    {
                        message.twist.linear.x=frame.moveStick.y*.3;
                        message.twist.linear.y=-frame.moveStick.x*.2;
                        message.twist.angular.z=-frame.turnStick.x;
                    }
                    bool moving=message.twist.linear.x!=0 || message.twist.linear.y!=0 || message.twist.angular.z!=0;
                    if(!loggedDriveCommand || (moving && !loggedDriveMotion))
                    {
                        Debug.Log($"[TwinSight] /base/cmd_vel_stamped stamp={command.utcStamp:F9} " +
                            $"vx={message.twist.linear.x:R} vy={message.twist.linear.y:R} wz={message.twist.angular.z:R}");
                        loggedDriveCommand=true;
                        loggedDriveMotion|=moving;
                    }
                    ros.Publish("/base/cmd_vel_stamped",message);
                }
            }
        }
        if(now-rateWindow>=1)
        {
            measuredRate=publishedInWindow/(now-rateWindow);
            publishedInWindow=0;
            rateWindow=now;
        }
        if(hud) hud.text="TwinSight | "+Mode.ToUpperInvariant()+" HARDWARE\nROS-TCP: "+(Link?"Connected":"Disconnected")+
            "\nHead: "+input.HeadTrackingStatus+" | Controllers L: "+TrackingLabel(frame.leftTracked)+" R: "+TrackingLabel(frame.rightTracked)+
            "\nMODE: "+(armMode?"ARM":"DRIVE")+" | "+(armed && (!armMode || ArmAuthorityActive)?"ACTIVE":enabling || armed?"Awaiting arm authority":"DISABLED")+
            "\nARM: "+(FreshArm?status.state:"status unavailable")+" | Calibration: "+(FreshArm?(status.calibration_ready?"VALID":"UNVERIFIED"):"unknown")+
            "\nGeometry: "+(physicalGeometryConfirmed?"confirmed":"unconfirmed")+" | Arm TX: "+measuredRate.ToString("F0")+" / 20 Hz"+
            "\nX: Enable | B or Y: Stop"+(armOnly?"":" | A: Mode")+"\n"+
            (armMode?"Right grip: deadman / relative hand motion\nRight trigger: gripper | release grip: hold":"Left grip: deadman | Left stick: move / strafe\nRight stick: rotate")+
            "\n"+(blocked??notice);
    }
    bool ArmAuthorityActive => ReadyArm && status.state=="TELEOPERATION" && status.motion_enabled && status.stamp_sec>armEnableStamp;
    static string TrackingLabel(bool tracked) => tracked?"OK":"LOST";
    Pose LocalPose(Pose world) => new Pose(trackingSpace.InverseTransformPoint(world.position),Quaternion.Inverse(trackingSpace.rotation)*world.rotation);
    public void StopMotion(string reason)
    {
        bool armCommandPossible=(armMode && (armed || enabling)) || stopOnReconnect;
        requestGeneration++; armed=enabling=clutch=false;needRelease=true;notice=reason;
        stopsPending=0;
        baseStopAcknowledged=false;
        stopDeadline=0;
        if(!Link || (armOnly && !FreshArm))
        {
            stopOnReconnect=armCommandPossible;
            Debug.LogWarning("[TwinSight] "+reason);
            return;
        }
        stopOnReconnect=false;
        Debug.Log("[TwinSight] "+reason);
        stopDeadline=Time.realtimeSinceStartupAsDouble+3;
        int generation=requestGeneration;
        if(!armOnly)
        {
            stopsPending++;
            ros.SendServiceMessage<TriggerResponse>("/base/stop",new TriggerRequest(),r=>{
                if(generation!=requestGeneration) return;
                baseStopAcknowledged=r.success;
                AcknowledgeStop(generation,"/base/stop",r.success,r.message);
            });
        }
        if(FreshArm && status.state=="TELEOPERATION")
        {
            stopsPending++;
            ros.SendServiceMessage<SetBoolResponse>("/arm/enable",new SetBoolRequest(false),r=>AcknowledgeStop(generation,"/arm/enable",r.success,r.message));
        }
        else if(LifecycleMoving || (armCommandPossible && FreshArm && status.state=="READY"))
        {
            stopsPending++;
            ros.SendServiceMessage<TriggerResponse>("/arm/stop",new TriggerRequest(),r=>AcknowledgeStop(generation,"/arm/stop",r.success,r.message));
        }
    }
    void AcknowledgeStop(int generation,string service,bool success,string message)
    {
        if(generation!=requestGeneration) return;
        if(success)
        {
            stopsPending--;
            if(stopsPending==0)
            {
                stopDeadline=0;
                notice+=" | Stop acknowledged";
            }
            Debug.Log($"[TwinSight] {service} acknowledged: {message}");
        }
        else
        {
            notice=$"{service} rejected stop: {message}. Press B to retry.";
            Debug.LogWarning("[TwinSight] "+notice);
        }
    }
    void OnApplicationFocus(bool value) {focused=value;if(!value)StopMotion("Application focus lost");}
    void OnApplicationPause(bool value) {paused=value;if(value)StopMotion("Application paused");}
    void OnDisable() {StopMotion("Teleoperation closed");}
}
