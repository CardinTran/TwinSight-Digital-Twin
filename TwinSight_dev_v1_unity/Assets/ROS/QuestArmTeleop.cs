using System;
using UnityEngine;
using TwinSight.Teleoperation;

// Session coordinator; input, kinematics and transport remain independently testable.
public class QuestArmTeleop : MonoBehaviour
{
    public enum ArmOutput { OfflineSimulation, RosMock, RealArm }
    public ArmOutput output = ArmOutput.OfflineSimulation;
    public OfflineRobotTransport offlineTransport;
    public RosRobotTransport rosTransport;
    [Tooltip("Requires measured servo mapping, joint limits, mount and base directions.")]
    public bool geometryAndCalibrationConfirmed;
    public ArmPreviewIK arm, reportedArm;
    public Transform twin, rightController, trackingSpace;
    public TeleopInputSource inputSource;
    [Header("Provisional development limits")]
    [Range(.05f, 2)] public float handMotionScale = .5f;
    public float positionSmoothingSeconds = .12f, orientationSmoothingSeconds = .16f;
    public float maximumTargetSpeed = .15f, maximumTargetAngularSpeed = 45;
    public bool constrainToolDirection = true;
    public Vector3 maximumBaseVelocity = new Vector3(.3f, .2f, 1);
    public Vector3 maximumBaseAcceleration = new Vector3(.5f, .5f, 1);
    [Tooltip("Verify signs with wheels lifted before hardware use. Defaults follow ROS FLU.")]
    public bool invertBaseForward, invertBaseLateral, invertBaseYaw;
    public float commandRateHz = 20;
    public MotionSession Session { get; private set; } = new MotionSession();
    public RobotTransport Transport { get; private set; }
    public RobotFeedback Feedback => Transport ? Transport.Feedback : null;
    public string HeadTrackingStatus => paused ? "App paused" : !focused ? "Game view unfocused" :
        inputSource is QuestControllerInput quest ? quest.HeadTrackingStatus : "Pose source untracked";
    public LifecycleSnapshot Lifecycle => Transport ? Transport.Lifecycle : LifecycleSnapshot.Unsupported();
    public string LifecycleRequestStatus { get; private set; } = "Confirm supported PARK before initialization";
    public TeleopInputFrame LastInput { get; private set; }
    public string Status => Session.Reason + " | " + (Feedback == null ? "No feedback" : Feedback.source + " / " + Feedback.status);
    public RobotConfiguration Configuration { get; private set; }
    public bool TargetAccepted { get; private set; }
    public string TargetStatus { get; private set; } = "Target held";
    ArmOutput activeOutput;
    bool initialized, focused = true, paused, clutch, requireGripRelease = true, viewToggle;
    Pose handOrigin, targetOrigin, desiredTarget;
    Vector3 baseOrigin;
    Quaternion baseOriginRotation;
    double nextPublish, currentTime;
    long sequence;
    long inputStep, lastStopStep = -1;
    double[] lastIssuedJoints;
    float rollOrigin;
    void Start() { InitializeRuntime(); }

    public void InitializeRuntime()
    {
        if (initialized) return;
        if (!arm || !reportedArm || !twin || !trackingSpace || !inputSource)
            throw new InvalidOperationException("Arm workspace references incomplete. Run workspace setup.");
        Configuration = new RobotConfiguration {
            names = Array.ConvertAll(arm.joints, j => j.rosName),
            minimumRad = Array.ConvertAll(arm.joints, j => (double)j.minimumRad),
            maximumRad = Array.ConvertAll(arm.joints, j => (double)j.maximumRad),
            maxVelocity = Array.ConvertAll(arm.joints, j => (double)j.maxVelocityRadS),
            maxAcceleration = Array.ConvertAll(arm.joints, j => (double)j.maxAccelerationRadS2),
            maximumBaseVelocity = maximumBaseVelocity, maximumBaseAcceleration = maximumBaseAcceleration
        };
        Configuration.Validate();
        baseOrigin = twin.position; baseOriginRotation = twin.rotation;
        initialized = true; SelectTransport(); RecenterTarget();
    }
    void SelectTransport()
    {
        if (Transport) Transport.Shutdown();
        Session.Stop("Output changed - enable required"); Session.AcknowledgeStop();
        if (output == ArmOutput.OfflineSimulation)
        {
            if (!offlineTransport) offlineTransport = gameObject.AddComponent<OfflineRobotTransport>();
            Transport = offlineTransport;
        }
        else
        {
            if (!rosTransport) rosTransport = gameObject.AddComponent<RosRobotTransport>();
            rosTransport.expectMockArm = output == ArmOutput.RosMock;
            rosTransport.hardwareConfigurationConfirmed = geometryAndCalibrationConfirmed;
            Transport = rosTransport;
        }
        activeOutput = output; Transport.Initialize(Configuration);
        if (Transport is OfflineRobotTransport local && local.Backend != null)
            local.Backend.CollisionValidator = arm.IsConfigurationCollisionFree;
        clutch = false; requireGripRelease = true; nextPublish = 0;
        var feed = GetComponent<WorkspaceCameraFeed>();
        if (feed) feed.SetSource(output == ArmOutput.OfflineSimulation);
    }
    void Update()
    {
        if (initialized) StepInput(inputSource.Read(), Time.realtimeSinceStartupAsDouble, Mathf.Min(Time.unscaledDeltaTime, .05f));
    }
    // Deterministic replay entry point used by scene checks.
    public void StepInput(TeleopInputFrame frame, double now, float dt)
    {
        if (!initialized) InitializeRuntime();
        inputStep++;
        if (!ValidFrame(frame, now, dt)) { Session.Stop("Invalid input or motion settings", true); FlushStop(); return; }
        if (output == ArmOutput.RealArm && inputSource is QuestControllerInput desktop && desktop.DesktopInputActive)
        { Session.Stop("Desktop test input cannot drive real hardware"); FlushStop(); return; }
        if (output != activeOutput) SelectTransport();
        currentTime = now;
        frame.headTracked &= focused && !paused; LastInput = frame;
        Transport.Tick(now, dt); ApplyReportedPose();
        if ((!frame.headTracked || !frame.rightTracked) &&
            (Lifecycle.state == "HOMING" || Lifecycle.state == "PARKING"))
        { Session.Stop("Tracking lost during lifecycle motion"); FlushStop(); }
        bool tracked = Session.Mode == ControlMode.Arm ? frame.rightTracked : frame.leftTracked && frame.rightTracked;
        Session.Observe(now, Feedback, frame.headTracked, tracked);
        if (frame.stop) { OperatorStop(); return; }
        if (frame.switchMode) { ToggleControlMode(); return; }
        if (frame.switchView) viewToggle = true;
        if (frame.recenter) { RecenterTarget(); return; }
        if (Session.StopRequired) FlushStop();
        if (frame.enable && !frame.armClutch && !frame.baseClutch) RequestEnable();
        if (!frame.armClutch && !frame.baseClutch) requireGripRelease = false;
        bool held = Session.CanCommand && Session.Mode == ControlMode.Arm && frame.armClutch && frame.rightTracked && !requireGripRelease;
        if (held && !clutch)
        {
            arm.ResetMotion(); handOrigin = TrackingPose(frame.rightPose);
            targetOrigin = new Pose(arm.toolTip.position, arm.toolTip.rotation);
            rollOrigin = arm.joints[4].angleRad;
            desiredTarget = targetOrigin; clutch = true;
        }
        if (clutch && !held)
        {
            clutch = false; arm.ResetMotion();
            arm.target.SetPositionAndRotation(arm.toolTip.position, arm.toolTip.rotation);
            TargetStatus = "Clutch released - holding last commanded target";
        }
        TargetAccepted = false;
        if (held)
        {
            Pose hand = TrackingPose(frame.rightPose);
            Vector3 delta = trackingSpace.TransformDirection(hand.position - handOrigin.position) * handMotionScale;
            Quaternion localDelta = hand.rotation * Quaternion.Inverse(handOrigin.rotation);
            Quaternion worldDelta = trackingSpace.rotation * localDelta * Quaternion.Inverse(trackingSpace.rotation);
            Pose raw = new Pose(targetOrigin.position + delta, worldDelta * targetOrigin.rotation);
            float pb = 1 - Mathf.Exp(-dt / Mathf.Max(.001f, positionSmoothingSeconds));
            float rb = 1 - Mathf.Exp(-dt / Mathf.Max(.001f, orientationSmoothingSeconds));
            desiredTarget.position = Vector3.MoveTowards(desiredTarget.position, Vector3.Lerp(desiredTarget.position, raw.position, pb), maximumTargetSpeed * dt);
            desiredTarget.rotation = Quaternion.RotateTowards(desiredTarget.rotation, Quaternion.Slerp(desiredTarget.rotation, raw.rotation, rb), maximumTargetAngularSpeed * dt);
            arm.target.SetPositionAndRotation(desiredTarget.position, desiredTarget.rotation);
            Vector3 axis=arm.joints[4].pivot.TransformDirection(arm.joints[4].axis).normalized;
            Vector3 startUp=Vector3.ProjectOnPlane(targetOrigin.rotation*Vector3.up,axis);
            Vector3 requestedUp=Vector3.ProjectOnPlane(desiredTarget.rotation*Vector3.up,axis);
            float twist=startUp.sqrMagnitude>.000001f&&requestedUp.sqrMagnitude>.000001f?
                Vector3.SignedAngle(startUp,requestedUp,axis)*Mathf.Deg2Rad:0;
            float roll=Mathf.Clamp(rollOrigin+twist,arm.joints[4].minimumRad,arm.joints[4].maximumRad);
            float gripper=Mathf.Lerp(arm.joints[5].minimumRad,arm.joints[5].maximumRad,frame.gripper);
            TargetAccepted=arm.SolvePose(desiredTarget.position,desiredTarget.rotation,constrainToolDirection,dt,gripper,roll);
            TargetStatus=arm.LastStatus;
            var gravity = GetComponent<WorkspaceGravityWarnings>();
            if (TargetAccepted && gravity && !gravity.AcceptCandidate(arm.Angles()))
            {
                arm.SetAngles(lastIssuedJoints); arm.ResetMotion(); TargetAccepted=false;
                TargetStatus="Candidate exceeds an optional SIMULATION torque budget; last command held";
            }
        }
        if (!Session.CanCommand || now < nextPublish) return;
        nextPublish = now + 1 / Mathf.Clamp(commandRateHz, 5, 30);
        double[] joints = held && TargetAccepted ? arm.Angles() : (double[])lastIssuedJoints.Clone();
        Vector3 speed = Vector3.zero;
        if (Session.Mode == ControlMode.MobileBase && frame.baseClutch && !requireGripRelease)
            speed = new Vector3(frame.moveStick.y * maximumBaseVelocity.x * (invertBaseForward?-1:1),
                -frame.moveStick.x * maximumBaseVelocity.y * (invertBaseLateral?-1:1),
                -frame.turnStick.x * maximumBaseVelocity.z * (invertBaseYaw?-1:1));
        if (!Transport.SendCommand(new RobotCommand { sentAt = now, utcStamp = RosCoordinates.UtcNow, sequence = ++sequence, joints = joints, baseVelocity = speed }))
        {
            Session.Stop("Command rejected - enable required", true); FlushStop();
        }
        else lastIssuedJoints = (double[])joints.Clone();
    }
    Pose TrackingPose(Pose world) => new Pose(trackingSpace.InverseTransformPoint(world.position), Quaternion.Inverse(trackingSpace.rotation) * world.rotation);
    void ApplyReportedPose()
    {
        if (Feedback == null || !Feedback.connected || !Configuration.ValidJoints(Feedback.joints)) return;
        float baseNorm=Quaternion.Dot(Feedback.baseRotation,Feedback.baseRotation);
        if (!Finite(Feedback.basePosition) || !Finite(Feedback.baseVelocity) || !Finite(Feedback.baseRotation) ||
            !RobotConfiguration.Finite(baseNorm) || baseNorm < .5f || baseNorm > 1.5f)
        { Session.Stop("Invalid reported base pose", true); return; }
        reportedArm.SetAngles(Feedback.joints);
        twin.SetPositionAndRotation(baseOrigin + baseOriginRotation * Feedback.basePosition, baseOriginRotation * Feedback.baseRotation);
    }
    double[] ReportedAngles() => Feedback != null && Configuration.ValidJoints(Feedback.joints) ? (double[])Feedback.joints.Clone() : arm.Angles();
    void SeedFromReported()
    {
        if (Configuration != null) arm.SetAngles(ReportedAngles());
        lastIssuedJoints = arm.Angles();
        arm.ResetMotion();
        desiredTarget = new Pose(arm.toolTip.position, arm.toolTip.rotation);
        arm.target.SetPositionAndRotation(desiredTarget.position, desiredTarget.rotation);
    }
    public void RequestEnable()
    {
        if (!initialized) return;
        if (!Lifecycle.Can("enable")) { LifecycleRequestStatus = "Backend has not authorized teleoperation"; return; }
        if(lastStopStep==inputStep) return;
        if (output == ArmOutput.RealArm && !geometryAndCalibrationConfirmed)
        { Session.Stop("Real hardware blocked: physical configuration unverified"); FlushStop(); return; }
        if (LastInput.armClutch || LastInput.baseClutch) return;
        bool tracked = Session.Mode == ControlMode.Arm ? LastInput.rightTracked : LastInput.leftTracked && LastInput.rightTracked;
        double now = currentTime > 0 ? currentTime : Time.realtimeSinceStartupAsDouble;
        if (Session.TryEnable(now, Feedback, LastInput.headTracked, tracked))
        {
            SeedFromReported(); requireGripRelease = true; Transport.RequestEnable(true);
        }
    }
    public void OperatorStop() { Session.Stop("Operator stop - enable required"); FlushStop(); }
    // Stop the local input session before asking the backend to start a long operation.
    // Never flush a stale local stop after accepting home/park: that would cancel it.
    public bool RequestLifecycle(string action, bool confirmed = false)
    {
        if (!initialized || !Lifecycle.Can(action)) { LifecycleRequestStatus = "Request unavailable in " + Lifecycle.state; return false; }
        if (action == "enable") { RequestEnable(); return Session.CanCommand || Session.State == MotionState.AwaitingEnable; }
        Session.Stop("Lifecycle request: " + action); Session.AcknowledgeStop();
        clutch = false; requireGripRelease = true;
        bool accepted = Transport.RequestLifecycle(action, confirmed);
        LifecycleRequestStatus = action + (accepted ? ": request accepted; backend status is authoritative" : ": request rejected");
        return accepted;
    }
    void FlushStop()
    {
        Transport?.Stop(Session.Reason); Session.AcknowledgeStop();
        lastStopStep=inputStep;
        clutch = false; requireGripRelease = true;
        if (arm && initialized) SeedFromReported();
    }
    public void ToggleControlMode()
    {
        Session.SetMode(Session.Mode == ControlMode.Arm ? ControlMode.MobileBase : ControlMode.Arm); FlushStop();
    }
    public void RecenterTarget()
    {
        if (!arm || !arm.toolTip) return;
        if (Session.CanCommand || Session.State == MotionState.AwaitingEnable)
        { Session.Stop("Recenter requested - enable again"); FlushStop(); }
        clutch = false; requireGripRelease = true; SeedFromReported();
    }
    bool ValidFrame(TeleopInputFrame f, double now, float dt)
    {
        if (!RobotConfiguration.Finite(now) || !RobotConfiguration.Finite(dt) || dt <= 0 || dt > .25f ||
            !RobotConfiguration.Finite(f.gripper) || f.gripper < 0 || f.gripper > 1 ||
            !RobotConfiguration.Finite(f.moveStick.x) || !RobotConfiguration.Finite(f.moveStick.y) ||
            !RobotConfiguration.Finite(f.turnStick.x) || !RobotConfiguration.Finite(f.turnStick.y) ||
            f.moveStick.sqrMagnitude > 2.01f || f.turnStick.sqrMagnitude > 2.01f) return false;
        float norm=Quaternion.Dot(f.rightPose.rotation,f.rightPose.rotation);
        if (f.rightTracked && (!Finite(f.rightPose.position) || !RobotConfiguration.Finite(f.rightPose.position.sqrMagnitude) ||
            !Finite(f.rightPose.rotation) || !RobotConfiguration.Finite(norm) || norm < .5f || norm > 1.5f)) return false;
        foreach (float value in new[] {handMotionScale, positionSmoothingSeconds, orientationSmoothingSeconds,
            maximumTargetSpeed, maximumTargetAngularSpeed, commandRateHz})
            if (!RobotConfiguration.Finite(value) || value <= 0) return false;
        return true;
    }
    static bool Finite(Vector3 p) => RobotConfiguration.Finite(p.x) && RobotConfiguration.Finite(p.y) && RobotConfiguration.Finite(p.z);
    static bool Finite(Quaternion q) => RobotConfiguration.Finite(q.x) && RobotConfiguration.Finite(q.y) && RobotConfiguration.Finite(q.z) && RobotConfiguration.Finite(q.w);
    public bool ConsumeViewToggle() { bool result = viewToggle; viewToggle = false; return result; }
    public void SelectOutput(ArmOutput desired)
    {
        if (desired==ArmOutput.RealArm && !geometryAndCalibrationConfirmed)
        {Session.Stop("Hardware route locked: commissioning required");FlushStop();return;}
        OperatorStop(); output=desired;
        if(initialized) SelectTransport();
    }
    void OnApplicationFocus(bool value)
    {
        focused = value;
        if (!value && initialized) { Session.Stop("Application focus lost - enable required"); FlushStop(); }
    }
    void OnApplicationPause(bool value)
    {
        paused=value;
        if(value && initialized) {Session.Stop("Application paused - enable required");FlushStop();}
    }
    void OnDisable()
    {
        if (initialized) { Session.Stop("Workspace disabled - enable required"); FlushStop(); }
    }
    void OnDestroy() { Transport?.Shutdown(); }
}
