using System;
using TwinSight.Teleoperation;
using UnityEngine;
using UnityEngine.InputSystem;
using UnityEngine.UI;

[DefaultExecutionOrder(-30)]
public sealed class ArmVrTeleoperation : MonoBehaviour
{
    public enum Mode { Unselected, Local, Mock, Real }
    public enum Action { Local, Mock, Real, Connect, Disconnect, Enable, Disable, Stop, Cradle, Reset, Confirm,
        ChassisEnable, NextPose, PlayPose }

    public QuestControllerInput input;
    public Camera headset;
    public ArmIntegrationDesktop ros;
    public ArmTwinPulseView twin;
    public Text hud;
    public Button[] buttons;
    public LineRenderer pointer;
    public Transform tcpMarker;
    public ArmVrJointSettings settings = new ArmVrJointSettings();
    public double[] virtualMinimum = { 900, 950, 1250, 1250, 900, 1000 };
    public double[] virtualMaximum = { 2100, 1750, 2050, 2050, 2100, 1600 };

    readonly ArmVrJointMapping mapping = new ArmVrJointMapping();
    readonly ArmVrSubsystemModes localModes = new ArmVrSubsystemModes();
    readonly double[] target = new double[6];
    ArmVrSimulation simulation;
    ArmForwardKinematics fk;
    Mode selected;
    bool gripReady, triggerPressed, approved, focused = true, paused, tracked, rawGrip, previousReturning;
    bool chassisTracked, driveGripReady, driveGripWasHeld;
    double nextTarget, nextDrive;
    int poseIndex;
    string SelectedPose => ArmIntegrationDesktop.PoseNames[poseIndex];
    string notice = "Select LOCAL, MOCK or REAL.";
    bool Local => selected == Mode.Local;
    bool Network => selected == Mode.Mock || selected == Mode.Real;
    bool Enabled => Local ? simulation.Enabled : Network && ros.VrEnabled;
    bool Returning => Local ? simulation.Returning : Network && ros.VrReturning;
    bool Driving => Local ? localModes.Mode == VrSubsystemMode.DRIVE_ONLY : Network && ros.VrDriving;
    bool HoldConfirmed => Local ? localModes.Mode == VrSubsystemMode.ALL_HOLD : Network && ros.VrHoldConfirmed;
    bool ChassisAvailable => Local || Network && ros.VrSubsystems?.drive_available == true;
    double[] Commanded => Local ? simulation.Commanded : Network ? ros.VrCommanded : null;

    void Start()
    {
        input.requireLiveArmPose = true;
        // Extend serialized panels from the earlier arm-only scene.
        int existingButtons = buttons.Length;
        Array.Resize(ref buttons, Enum.GetValues(typeof(Action)).Length);
        for (int i = existingButtons; i < buttons.Length; i++)
        {
            var confirmButton = buttons[(int)Action.Confirm];
            var button = Instantiate(confirmButton, confirmButton.transform.parent);
            var rect = (RectTransform)button.transform;
            rect.anchoredPosition = new Vector2((i % 3 - 1) * 240, -116 - i/3 * 64);
            button.name = i == (int)Action.ChassisEnable ? "Drive Mode" :
                i == (int)Action.NextPose ? "Next saved pose" : "Play selected pose";
            button.GetComponentInChildren<Text>().text = button.name;
            buttons[i] = button;
        }
        buttons[(int)Action.Disable].GetComponentInChildren<Text>().text = "All Hold";
        buttons[(int)Action.ChassisEnable].GetComponentInChildren<Text>().text = "Drive Mode";
        try { simulation = new ArmVrSimulation(virtualMinimum, virtualMaximum); }
        catch (ArgumentException ex) { hud.text = ex.Message; return; }
        ArmForwardKinematics.TryExtract(twin, out fk, out _);
    }

    void Update()
    {
        if (simulation == null) return;
        var frame = input.Read();
        tracked = focused && !paused && frame.headTracked && frame.rightTracked && frame.armInputsValid &&
            ArmVrJointMapping.ValidPose(frame.rightPose) && ArmVrJointMapping.ValidTrigger(frame.gripper);
        rawGrip = frame.armClutch;
        chassisTracked = focused && !paused && frame.headTracked && frame.leftTracked && frame.chassisInputsValid &&
            Finite(frame.moveStick.x) && Finite(frame.moveStick.y);
        if (frame.switchView && (Enabled || Returning || Network && ros.VrActivationPending)) Operate(Action.Stop);
        if (Driving)
            DriveChassis(frame);
        else
            driveGripReady = driveGripWasHeld = false;
        if ((!tracked && (Enabled || Network && ros.VrActivationPending)) ||
            (Network && Enabled && Commanded == null))
        {
            DisableMotion();
            notice = "Input or commanded feedback lost. Enable again after recovery.";
        }
        if (frame.switchMode)
        {
            ReleaseGrip();
            notice = "Reference cleared. Release and squeeze grip to recapture.";
        }
        else if (!rawGrip || !tracked || !Enabled || Returning || Network && ros.TaughtBusy)
        {
            if (mapping.Captured) ReleaseGrip();
            if (!rawGrip && tracked && Enabled && !Returning) gripReady = true;
        }
        else
            Drive(frame);

        if (Local)
        {
            simulation.Tick(Time.unscaledDeltaTime);
            twin.Show(simulation.Commanded);
            if (!simulation.Enabled && localModes.Mode == VrSubsystemMode.ARM_ONLY) localModes.Hold();
        }
        if (previousReturning && !Returning)
        {
            ReleaseGrip();
            if ((Local && simulation.CradleReached) || ros.VrStatus?.pwm?.cradle_return_state == "reached")
                notice = "Cradle setpoint reached. Enable before the next move.";
        }
        previousReturning = Returning;
        UpdatePointer(frame);
        RefreshPanel(frame);
    }

    void Drive(TeleopInputFrame frame)
    {
        if (!mapping.Captured)
        {
            if (!gripReady) return;
            gripReady = false;
            var forward = Vector3.ProjectOnPlane(headset.transform.forward, Vector3.up);
            var seed = Commanded;
            if (forward.sqrMagnitude < .04f ||
                !mapping.Capture(frame.rightPose, Quaternion.LookRotation(forward), frame.gripper, seed) ||
                (Network && !ros.BeginVrGrip(seed)))
            {
                ReleaseGrip();
                notice = "Look forward and wait for a valid held pose before regripping.";
                return;
            }
            nextTarget = 0;
            notice = "Relative reference captured.";
        }
        if (Network && !ros.VrGripPending && !ros.VrGripAcknowledged)
        {
            ReleaseGrip();
            notice = "Grip not acknowledged. Release and regrip.";
            return;
        }
        var pwm = ros.VrStatus?.pwm;
        if (!mapping.Sample(frame.rightPose, frame.gripper, settings,
            Local ? virtualMinimum : pwm.minimum_us, Local ? virtualMaximum : pwm.maximum_us,
            Time.unscaledDeltaTime, target))
        {
            DisableMotion();
            notice = "Tracking jump or invalid input. Motion held; enable again.";
            return;
        }
        double now = Time.realtimeSinceStartupAsDouble;
        if (now < nextTarget) return;
        nextTarget = now + 1.0 / Mathf.Clamp(settings.updatesPerSecond, 10, 20);
        if (Local) simulation.SetTarget(target);
        else if (ros.VrGripAcknowledged) ros.SetVrTarget((double[])target.Clone());
    }

    void ReleaseGrip()
    {
        if (Local && !simulation.Returning) simulation.Hold();
        if (Network) ros.EndVrGrip();
        mapping.Release();
        gripReady = false;
    }

    void DisableMotion()
    {
        ReleaseGrip();
        if (Local)
        {
            simulation.Disable();
            localModes.Hold();
        }
        if (Network) ros.VrAllHold();
        approved = false;
    }

    static bool Finite(float value) => !float.IsNaN(value) && !float.IsInfinity(value);

    void DriveChassis(TeleopInputFrame frame)
    {
        if (!chassisTracked || frame.enable || (driveGripWasHeld && !frame.baseClutch))
        {
            DisableMotion();
            notice = "Chassis hold requested. Enable explicitly before driving again.";
            return;
        }
        if (!frame.baseClutch) driveGripReady = true;
        driveGripWasHeld = driveGripReady && frame.baseClutch;
        Vector3 velocity = driveGripWasHeld ? new Vector3(frame.moveStick.y * .07f, 0, 0) : Vector3.zero;
        if (Local) localModes.TrackDrive(velocity, Time.unscaledDeltaTime);
        else if (Time.realtimeSinceStartupAsDouble >= nextDrive)
        {
            nextDrive = Time.realtimeSinceStartupAsDouble + .05;
            ros.SetVrDrive(velocity);
        }
    }

    bool Available(Action action)
    {
        var arm = ros.VrStatus;
        switch (action)
        {
            case Action.Local:
            case Action.Mock:
            case Action.Real: return !Enabled && !Driving && !Returning && !ros.VrConnectionRequested && !ros.VrWaiting;
            case Action.Connect: return Network && !ros.VrConnectionRequested;
            case Action.Disconnect: return Network && ros.VrConnectionRequested && !Enabled && !Driving && !ros.VrWaiting;
            case Action.Enable: return tracked && !rawGrip && (Driving || !Enabled && !Returning && HoldConfirmed &&
                (Local || (Network && ros.VrOnline && !ros.VrWaiting && arm.calibration_ready &&
                 (arm.state == "READY" ? Commanded != null && arm.outputs_enabled && arm.outputs_known :
                  (arm.state == "UNKNOWN" || arm.state == "PARKED" || arm.state == "POWER_OFF") &&
                  (selected == Mode.Mock || approved)))));
            case Action.Disable:
            case Action.Stop: return Enabled || Driving || Returning || (Network && ros.VrWaiting);
            case Action.ChassisEnable: return !rawGrip && !Returning && chassisTracked && !Driving &&
                ChassisAvailable && (Enabled || HoldConfirmed && (selected != Mode.Real || approved && ros.VrSubsystems.drive_confirmed));
            case Action.Cradle: return Enabled && tracked && !rawGrip && !Returning && !mapping.Captured &&
                (Local || (!ros.TaughtBusy && string.IsNullOrEmpty(arm?.pwm?.cradle_return_block) &&
                    (selected == Mode.Mock || approved)));
            case Action.Reset: return Network && ros.VrOnline && !ros.VrWaiting &&
                arm.state == "FAULT" && !arm.outputs_enabled && arm.Can("reset_fault");
            case Action.Confirm: return selected == Mode.Real && ros.VrOnline && !rawGrip && !Returning && !Driving;
            case Action.NextPose: return Network && ros.VrOnline && !rawGrip && !ros.TaughtBusy;
            case Action.PlayPose: return Network && tracked && !rawGrip && ros.VrPoseAvailable(SelectedPose) &&
                (selected == Mode.Mock || approved);
            default: return false;
        }
    }

    public void Operate(Action action)
    {
        if (simulation == null || !Available(action)) return;
        switch (action)
        {
            case Action.Local:
            case Action.Mock:
            case Action.Real:
                DisableMotion();
                selected = action == Action.Local ? Mode.Local : action == Action.Mock ? Mode.Mock : Mode.Real;
                notice = "Mode selected.";
                break;
            case Action.Connect: ros.VrConnect(selected == Mode.Real ? "real" : "mock"); break;
            case Action.Disconnect: ros.VrDisconnect(); approved = false; break;
            case Action.Enable:
                if (Driving)
                {
                    DisableMotion();
                    notice = "Wait for ALL_HOLD, then press Enable Arm again.";
                    break;
                }
                if (Local)
                {
                    if (localModes.Enable(VrSubsystemMode.ARM_ONLY, !simulation.Enabled, true)) simulation.Enable();
                }
                else ros.VrEnable(approved);
                approved = false;
                notice = "Enable requested. Squeeze the right grip after ready.";
                break;
            case Action.Disable: DisableMotion(); notice = "Disable requested; arm holds PWM."; break;
            case Action.Stop:
                if (Driving) { DisableMotion(); notice = "Chassis hold requested."; break; }
                ReleaseGrip();
                if (Local) DisableMotion(); else ros.VrStop();
                approved = false;
                notice = "Stop & Hold requested.";
                break;
            case Action.Cradle:
                if (Local) simulation.Return(); else ros.VrReturn(approved);
                approved = false;
                break;
            case Action.Reset: ros.VrResetFault(); approved = false; break;
            case Action.Confirm: approved = !approved; break;
            case Action.ChassisEnable:
                if (Enabled)
                {
                    DisableMotion();
                    notice = "Wait for ALL_HOLD, then press Enable Chassis again.";
                    break;
                }
                driveGripReady = driveGripWasHeld = false;
                nextDrive = 0;
                if (Local) localModes.Enable(VrSubsystemMode.DRIVE_ONLY, !simulation.Enabled, true);
                else ros.VrEnableDrive(approved);
                approved = false;
                notice = "Left grip and stick forward/backward; X stops.";
                break;
            case Action.NextPose:
                approved = false;
                poseIndex = (poseIndex + 1) % ArmIntegrationDesktop.PoseNames.Length;
                break;
            case Action.PlayPose:
                ros.VrPlayPose(SelectedPose, approved);
                approved = false;
                break;
        }
    }

    void UpdatePointer(TeleopInputFrame frame)
    {
        bool down = tracked && frame.gripper > (triggerPressed ? .45f : .65f);
        bool click = down && !triggerPressed;
        triggerPressed = down;
        pointer.enabled = false;
        if (rawGrip) return;
        if (tracked)
        {
            var ray = new Ray(frame.rightPose.position, frame.rightPose.rotation * Vector3.forward);
            if (PointAtPanel(ray, click, out var hit))
            {
                pointer.SetPosition(0, ray.origin);
                pointer.SetPosition(1, hit);
                pointer.enabled = true;
            }
        }
        var mouse = Mouse.current;
        if (focused && mouse != null && mouse.leftButton.wasPressedThisFrame)
            PointAtPanel(headset.ScreenPointToRay(mouse.position.ReadValue()), true, out _);
    }

    bool PointAtPanel(Ray ray, bool click, out Vector3 hit)
    {
        var panel = (RectTransform)hud.transform.parent;
        hit = default;
        if (!new Plane(panel.forward, panel.position).Raycast(ray, out float distance) || distance > 3) return false;
        hit = ray.GetPoint(distance);
        Vector3 local = panel.InverseTransformPoint(hit);
        if (!panel.rect.Contains(new Vector2(local.x, local.y))) return false;
        if (click)
            for (int i = 0; i < buttons.Length; i++)
            {
                var bounds = (RectTransform)buttons[i].transform;
                var point = bounds.InverseTransformPoint(hit);
                if (!bounds.rect.Contains(new Vector2(point.x, point.y))) continue;
                Operate((Action)i);
                break;
            }
        return true;
    }

    void RefreshPanel(TeleopInputFrame frame)
    {
        var arm = Network ? ros.VrStatus : null;
        var pulses = Commanded;
        Vector3 tcp = default;
        bool known = fk != null && fk.TryEvaluatePwm(pulses, out tcp);
        tcpMarker.gameObject.SetActive(known);
        if (known) tcpMarker.position = twin.RobotBase.TransformPoint(ArmForwardKinematics.ToUnityLocal(tcp));
        string mode = Local ? "LOCAL SIMULATION" : selected == Mode.Mock ? "MOCK" : selected == Mode.Real ? "REAL" : "SELECT MODE";
        string connection = Local ? "off (local)" : ros.VrOnline ? "connected" : "disconnected / waiting";
        string state = arm?.state == "FAULT" ? "FAULT" : Returning ? "Returning" : Enabled ? "Enabled" : "Disabled";
        string grip = mapping.Captured && (Local || ros.VrGripAcknowledged) ? "Active" : rawGrip ? "Inhibited" : "Released";
        string subsystem = Local ? localModes.Mode.ToString() : ros.VrSubsystems?.mode ?? "ALL_HOLD (awaiting status)";
        string drive = Driving ? "Left grip + stick · X stops" : Network && ros.VrSubsystems?.hold_confirmed == false &&
            subsystem == "ALL_HOLD" ? "Waiting for zero wheels" : ChassisAvailable ? "Chassis held" : "Chassis inhibited";
        string coordinates = known ? $"Est. TCP mm  X {tcp.x*1000:F1}  Y {tcp.y*1000:F1}  Z {tcp.z*1000:F1}" : "Est. TCP: unknown";
        string values = pulses == null ? "Commanded PWM unavailable" :
            $"µs  CH0 {pulses[0]:F0}   CH1 {pulses[1]:F0}   CH2 {pulses[2]:F0}\n" +
            $"      CH3 {pulses[3]:F0}   CH4 {pulses[4]:F0}   CH5 {pulses[5]:F0}";
        string detail = arm?.state == "FAULT" ? arm.fault_reason :
            Network && ros.VrOnline && !arm.calibration_ready ? "Physical commissioning required." :
            Network && (!ros.VrOnline || ros.VrWaiting) ? ros.VrNotice : notice;
        string result = Network ? ros.VrControllerResult : null;
        hud.text = $"TwinSight VR · {mode}\n{subsystem} · {drive}\nDirect Joint Teleoperation\nROS: {connection}  |  Arm: {state}\n" +
            $"Head / Right / Left: {(frame.headTracked ? "OK" : "Lost")} / {(tracked ? "OK" : "Lost")} / " +
            $"{(frame.leftTracked ? "OK" : "Lost")}  |  Grip: {grip}\n{coordinates}\n{values}\n" +
            "Right: side/up/depth → base/shoulder/elbow\nPitch/roll → wrist · trigger → gripper\n" +
            "Grip: move · A: recenter · B: Stop & Hold\n" +
            (Network && !string.IsNullOrEmpty(ros.TaughtSummary) ? ros.TaughtSummary + "\n" : "") + detail +
            (!string.IsNullOrEmpty(result) ? "\n" + result : "");
        for (int i = 0; i < buttons.Length; i++) buttons[i].interactable = Available((Action)i);
        buttons[(int)Action.Confirm].GetComponentInChildren<Text>().text = approved ? "Confirmed ✓" :
            Enabled ? "Confirm path clear" : "Confirm supported cradle";
        buttons[(int)Action.PlayPose].GetComponentInChildren<Text>().text = "Play " + SelectedPose;
    }

    void OnApplicationFocus(bool value) { focused = value; if (!value && simulation != null) DisableMotion(); }
    void OnApplicationPause(bool value) { paused = value; if (value && simulation != null) DisableMotion(); }
    void OnDisable() { if (simulation != null) DisableMotion(); }
}
