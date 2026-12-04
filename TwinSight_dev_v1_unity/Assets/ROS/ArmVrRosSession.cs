using RosMessageTypes.Std;
using TwinSight.Teleoperation;
using System;
using UnityEngine;

// The VR input surface uses the same status, lifecycle, grants and ROS connection as desktop.
public sealed partial class ArmIntegrationDesktop
{
    public bool vrInterface;
    string vrRequiredMode;
    double[] vrSeed, vrLatest;
    double vrLatestAt, vrBeginAt;
    bool vrHoldPending;
    long vrExpected;
    bool driveEnableQueued, allHoldQueued;
    long subsystemSequence;
    double subsystemDeadline, driveAt;
    float[] driveTarget;

    [Serializable] public class ArmVrSubsystemStatus
    {
        public string mode, drive_owner, chassis_state;
        public bool drive_available, hold_confirmed, drive_confirmed;
        public float[] chassis_velocity;
    }

    bool ModeMatches => !vrInterface || (vrRequiredMode != null && status?.mode == vrRequiredMode);
    public bool VrConnectionRequested => connection && connection.HasConnectionThread;
    public bool VrOnline => Fresh && status.pwm.vr_supported && status.pwm.subsystems != null;
    public bool VrEnabled => VrOnline && Owned;
    public bool VrReturning => Returning || ReturnPending;
    public bool VrWaiting => Waiting || initializing || driveEnableQueued || allHoldQueued ||
        (subsystemSequence != 0 && Fresh && status.pwm.vr_sequence < subsystemSequence && Now < subsystemDeadline);
    public ArmVrSubsystemStatus VrSubsystems => VrOnline ? status.pwm.subsystems : null;
    public bool VrDriving => VrSubsystems?.mode == "DRIVE_ONLY" && VrSubsystems.drive_owner == session;
    public bool VrHoldConfirmed => VrSubsystems?.mode == "ALL_HOLD" && VrSubsystems.hold_confirmed && !VrWaiting;
    public bool VrActivationPending => initializing || enableRequested && !VrEnabled;
    public bool VrGripAcknowledged => VrEnabled && vrExpected != 0 && status.pwm.vr_clutch == vrExpected;
    public bool VrGripPending => vrSeed != null || (vrExpected != 0 && Now - vrBeginAt < .35 &&
        (!Fresh || status.pwm.vr_sequence < vrExpected));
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

    public void VrEnableDrive(bool supported)
    {
        if (VrHoldConfirmed && VrSubsystems.drive_available && VrSubsystems.drive_confirmed &&
            (status.mode == "mock" || supported))
        {
            confirmed = supported;
            driveEnableQueued = true;
        }
    }

    public void VrAllHold()
    {
        if (!vrInterface) return;
        driveEnableQueued = false;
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
        if (!VrDriving || allHoldQueued) return;
        driveTarget = new[] { velocity.x, velocity.y, velocity.z };
        driveAt = Now;
    }

    bool SendVrSubsystem()
    {
        if (allHoldQueued || driveEnableQueued)
        {
            if (Send(allHoldQueued ? "all_hold" : "drive_enable"))
            {
                subsystemSequence = sequence;
                subsystemDeadline = Now + .75;
                allHoldQueued = driveEnableQueued = false;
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
        if (!VrOnline || Waiting || status.state != "FAULT" || status.outputs_enabled || !status.Can("reset_fault")) return;
        int ticket = ++generation;
        pendingUntil = Now + 3;
        connection.SendServiceMessage<TriggerResponse>("/arm/reset_fault", new TriggerRequest(),
            response => Complete(ticket, response.success, response.message));
    }

    public void VrReturn(bool clearance)
    {
        if (!VrEnabled || VrWaiting || VrReturning || vrExpected != 0 || vrHoldPending || vrSeed != null ||
            !string.IsNullOrEmpty(status.pwm.cradle_return_block) || (status.mode == "real" && !clearance)) return;
        returnConfirmed = clearance;
        returnQueued = true;
    }

    public bool BeginVrGrip(double[] seed)
    {
        if (!VrEnabled || VrWaiting || VrReturning || vrHoldPending || vrExpected != 0 || !SamePulses(seed, VrCommanded) || !Valid(seed))
            return false;
        vrSeed = (double[])seed.Clone();
        vrBeginAt = Now;
        return true;
    }

    public void SetVrTarget(double[] pulses)
    {
        if (!VrGripAcknowledged || !Valid(pulses)) return;
        vrLatest = pulses;
        vrLatestAt = Now;
    }

    public void EndVrGrip()
    {
        vrHoldPending |= VrEnabled && (vrExpected != 0 || vrSeed != null);
        vrExpected = 0;
        vrSeed = vrLatest = null;
    }

    bool SendVrInput()
    {
        if (vrHoldPending)
        {
            if (Send("vr_hold")) vrHoldPending = false;
            return true;
        }
        if (vrSeed != null)
        {
            if (Now - vrBeginAt <= .15 && Send("vr_begin", vrSeed)) vrExpected = sequence;
            vrSeed = null;
            return true;
        }
        if (VrGripAcknowledged && vrLatest != null && Now - vrLatestAt <= .10)
        {
            if (Send("vr_target", vrLatest)) vrLatest = null;
            return true;
        }
        return false;
    }

    void ResetVrInput()
    {
        vrSeed = vrLatest = null;
        vrExpected = 0;
        vrHoldPending = false;
        driveEnableQueued = allHoldQueued = false;
        driveTarget = null;
        subsystemSequence = 0;
    }
}
