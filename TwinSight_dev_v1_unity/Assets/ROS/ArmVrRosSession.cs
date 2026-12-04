using RosMessageTypes.Std;
using TwinSight.Teleoperation;
using System;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;

// The VR input surface uses the same status, lifecycle, grants and ROS connection as desktop.
public sealed partial class ArmIntegrationDesktop
{
    public bool vrInterface;
    string vrRequiredMode;
    double[] vrSeed, vrLatest;
    double vrLatestAt, vrBeginAt, vrWindowAt, vrHoldUntil;
    double gripperTarget, gripperAt, nextGripperSend;
    bool gripperInputActive, gripperWasSent;
    long vrExpected, vrGripCounter, vrHolding;
    string vrWindow;
    public long VrTargetsSent { get; private set; }
    public double VrGripRoundTripMs { get; private set; }
    bool driveEnableQueued, driveHoldQueued, allHoldQueued;
    long subsystemSequence;
    double subsystemDeadline, driveAt;
    float[] driveTarget;

    [Serializable] public class ArmVrSubsystemStatus
    {
        public string mode, drive_owner, chassis_state, wheel_output;
        public bool drive_available, hold_confirmed, drive_confirmed, drive_pose_ready;
        public float chassis_distance_m;
        public float max_forward_m_s;
        public float[] wheel_duty_pct;
        public int wheel_test_motor;
        public float[] chassis_velocity;
    }

    bool ModeMatches => !vrInterface || (vrRequiredMode != null && status?.mode == vrRequiredMode);
    public bool VrConnectionRequested => connection && connection.HasConnectionThread;
    public bool VrOnline => Fresh && status.pwm.vr_stream_supported && status.pwm.subsystems != null;
    public bool VrEnabled => VrOnline && Owned;
    public bool VrArmMoving => VrEnabled && status.commanded_valid &&
        Valid(status.pwm.accepted_us) && !SamePulses(status.pwm.commanded_us, status.pwm.accepted_us);
    public bool VrReturning => Returning || ReturnPending;
    public bool VrWaiting => Waiting || initializing || driveEnableQueued || driveHoldQueued || allHoldQueued ||
        (subsystemSequence != 0 && Fresh && status.pwm.vr_sequence < subsystemSequence && Now < subsystemDeadline);
    public ArmVrSubsystemStatus VrSubsystems => VrOnline ? status.pwm.subsystems : null;
    public bool VrDriving => VrSubsystems?.mode == "DRIVE_ONLY" && VrSubsystems.drive_owner == session;
    public bool VrHoldConfirmed => VrSubsystems?.mode == "ALL_HOLD" && VrSubsystems.hold_confirmed && !VrWaiting;
    public bool VrActivationPending => initializing || enableRequested && !VrEnabled;
    public bool VrGripAcknowledged => VrEnabled && vrExpected != 0 && status.pwm.vr_clutch == vrExpected;
    public bool VrGripPending => VrEnabled && vrExpected != 0 && !VrGripAcknowledged && Now - vrBeginAt < .42;
    public string VrGripReason => !VrOnline ? VrNotice : !VrEnabled ? "Enable Arm first." :
        VrReturning || TaughtBusy ? "Pose playback is active." : VrCommanded == null ? "Commanded PWM is unavailable." :
        !StreamPermit ? "Waiting for a fresh stream permit." : status.pwm.result;
    bool StreamPermit => !string.IsNullOrEmpty(vrWindow) && Now-vrWindowAt < .16;
    public ArmStatus VrStatus => StatusReceiving ? status : null;
    public double[] VrCommanded => VrOnline && seededFeedback ? status.pwm.commanded_us : null;
    public string VrNotice => StatusReceiving && !ModeMatches ? $"Selected {vrRequiredMode}, controller is {status.mode}." :
        Fresh && !VrOnline ? "Deploy the subsystem-capable arm controller." : notice;
    public string VrControllerResult => VrOnline ? status.pwm.result : null;

    public void VrConnect(string mode)
    {
        if (!vrInterface || VrConnectionRequested || (mode != "mock" && mode != "real")) return;
        vrRequiredMode = mode;
        Connect();
    }

    public void VrDisconnect()
    {
        if (!vrInterface || VrEnabled || VrDriving || VrWaiting) return;
        connection.Disconnect();
        ResetLocal("Disconnected; robot watchdog holds PWM.");
        statusTiming.Invalidate();
        session = null;
        status = null;
        statusWasFresh = false;
        vrRequiredMode = null;
    }

    public void VrEnable(bool cradleConfirmed)
    {
        if (!VrHoldConfirmed || VrEnabled || !status.calibration_ready ||
            (status.state != "READY" && status.state != "UNKNOWN" && status.state != "PARKED" && status.state != "POWER_OFF"))
            return;
        if (status.state == "READY" ? VrCommanded == null || !status.outputs_enabled || !status.outputs_known :
            status.mode == "real" && !cradleConfirmed) return;
        confirmed = cradleConfirmed;
        Enable();
    }

    public void VrDisable() { if (vrInterface && (enableRequested || initializing || VrEnabled)) StopMotion(initializing); }
    public void VrStop() { if (vrInterface && (enableRequested || initializing || VrEnabled)) StopMotion(true); }

    public void VrEnableDrive()
    {
        if (VrHoldConfirmed && VrSubsystems.drive_available && VrSubsystems.drive_confirmed && VrSubsystems.drive_pose_ready)
        {
            confirmed = true; // The wheel-on action confirms the arm is physically stowed.
            driveEnableQueued = true;
        }
    }

    public void VrAllHold()
    {
        if (!vrInterface) return;
        driveEnableQueued = false;
        driveHoldQueued = false;
        driveTarget = null;
        ClearTaughtQueue();
        EndVrGrip();
        enableRequested = enableSent = initializing = false;
        target = pendingTarget = null;
        confirmed = false;
        pendingUntil = 0;
        returnQueued = returnConfirmed = false;
        returnSequence = 0;
        if (VrOnline)
        {
            allHoldQueued = true;
            if (HasGrant) SendVrSubsystem();
        }
    }

    public void SetVrDrive(Vector3 velocity)
    {
        if (!VrDriving || VrWaiting) return;
        driveTarget = new[] { velocity.x, velocity.y, velocity.z };
        driveAt = Now;
    }

    public void VrReleaseDriveGrip()
    {
        driveTarget = null;
        if (VrDriving && !allHoldQueued) driveHoldQueued = true;
    }

    bool SendVrSubsystem()
    {
        if (allHoldQueued || driveEnableQueued || driveHoldQueued)
        {
            if (Send(allHoldQueued ? "all_hold" : driveHoldQueued ? "drive_hold" : "drive_enable"))
            {
                subsystemSequence = sequence;
                subsystemDeadline = Now + .75;
                allHoldQueued = driveEnableQueued = driveHoldQueued = false;
            }
            return true;
        }
        if (VrDriving)
        {
            if (driveTarget != null && Now-driveAt < .12 && Send("drive_target")) driveTarget = null;
            return true;
        }
        return false;
    }

    public void VrResetFault()
    {
        if (!VrOnline || Waiting || status.state != "FAULT" ||
            !string.IsNullOrEmpty(status.fault_reset_block) || !status.Can("reset_fault")) return;
        int ticket = ++generation;
        pendingUntil = Now + 3;
        connection.SendServiceMessage<TriggerResponse>("/arm/reset_fault", new TriggerRequest(),
            response => Complete(ticket, response.success, response.message));
    }

    public void VrReturn(bool clearance)
    {
        if (!VrEnabled || VrWaiting || VrReturning || vrExpected != 0 || Now < vrHoldUntil ||
            !string.IsNullOrEmpty(status.pwm.cradle_return_block) || (status.mode == "real" && !clearance)) return;
        returnConfirmed = clearance;
        returnQueued = true;
    }

    public bool BeginVrGrip(double[] seed)
    {
        if (!VrEnabled || VrWaiting || VrReturning || TaughtBusy || vrExpected != 0 || !Valid(seed))
            return false;
        vrSeed = (double[])seed.Clone();
        vrBeginAt = Now;
        VrGripRoundTripMs = 0;
        vrExpected = ++vrGripCounter;
        vrHolding = 0;
        vrHoldUntil = 0;
        vrLatest = new double[6]; // First sample captures on the Pi without moving.
        vrLatestAt = Now;
        return true;
    }

    public void SetVrTarget(double[] pulses)
    {
        if (!VrEnabled || vrExpected == 0 || !Valid(pulses)) return;
        vrLatest = new double[6];
        for (int i = 0; i < vrLatest.Length; i++) vrLatest[i] = pulses[i] - vrSeed[i];
        vrLatestAt = Now;
    }

    public void SetVrGripper(bool active, double pulse)
    {
        gripperInputActive = active;
        gripperTarget = pulse;
        gripperAt = Now;
    }

    public void EndVrGrip()
    {
        if (VrEnabled && vrExpected != 0)
        {
            vrHolding = vrExpected;
            vrHoldUntil = Now + .12;
            if (StreamPermit) SendStream("vr_stream_hold", vrHolding, null);
        }
        vrExpected = 0;
        vrSeed = vrLatest = null;
    }

    bool SendVrInput()
    {
        if (Now < vrHoldUntil)
        {
            if (StreamPermit && Now >= nextHoldSend)
            {
                SendStream("vr_stream_hold", vrHolding, null);
                nextHoldSend = Now + .04;
            }
            return true;
        }
        if (vrExpected != 0)
        {
            if (StreamPermit && vrLatest != null && Now-vrLatestAt <= .08)
            {
                SendStream("vr_stream", vrExpected, vrLatest);
                vrLatest = null;
                VrTargetsSent++;
            }
            return true;
        }
        if (StreamPermit && (gripperInputActive || gripperWasSent) && Now >= nextGripperSend)
        {
            SendStream("vr_gripper", 0, null);
            nextGripperSend = Now + 1.0 / 30;
            return true;
        }
        return false;
    }

    double nextHoldSend;
    void ObserveGripFeedback()
    {
        if (VrGripRoundTripMs == 0 && VrGripAcknowledged)
            VrGripRoundTripMs = (Now - vrBeginAt)*1000;
    }
    void SendStream(string action, long grip, double[] delta)
    {
        if (!VrEnabled || !StreamPermit) return;
        bool active = gripperInputActive && Now - gripperAt <= .08;
        var packet = new PwmPacket { action = action, epoch = status.controller_epoch, session = session,
            authorization = vrWindow, sequence = ++sequence, clutch = grip, pulse_us = delta,
            gripper_active = active, gripper_us = active ? gripperTarget : 0 };
        if (action != "vr_stream_hold") gripperWasSent = active;
        connection.Publish("/arm/pwm_commands", new StringMsg(JsonUtility.ToJson(packet)));
    }

    void ResetVrInput()
    {
        vrSeed = vrLatest = null;
        vrExpected = vrHolding = 0;
        vrWindow = null;
        vrHoldUntil = nextHoldSend = 0;
        gripperInputActive = gripperWasSent = false;
        nextGripperSend = 0;
        driveEnableQueued = driveHoldQueued = allHoldQueued = false;
        driveTarget = null;
        subsystemSequence = 0;
    }
}
