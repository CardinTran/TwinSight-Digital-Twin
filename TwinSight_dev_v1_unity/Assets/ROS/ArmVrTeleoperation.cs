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
        ChassisEnable, NextPose, PlayPose, Cartesian, Sensitivity, Details, SimProfile }

    public QuestControllerInput input;
    public Camera headset;
    public ArmIntegrationDesktop ros;
    public ArmTwinPulseView twin;
    public Text hud;
    public Button[] buttons;
    public LineRenderer pointer;
    public Transform tcpMarker;
    public ArmVrJointSettings settings = new ArmVrJointSettings();
    public double[] virtualMinimum = { 900, 950, 1250, 1250, 900, 1500 };
    public double[] virtualMaximum = { 3000, 2500, 3000, 3000, 3000, 2500 };
    public double virtualGripperCradle = 2500;
    public double virtualRollVelocity = 100, virtualRollAcceleration = 200;

    readonly ArmVrJointMapping mapping = new ArmVrJointMapping();
    readonly ArmVrGripper gripper = new ArmVrGripper();
    bool gripperPickedUp;
    readonly ArmVrSubsystemModes localModes = new ArmVrSubsystemModes();
    readonly double[] target = new double[6];
    readonly double[][] localPoses = new double[ArmIntegrationDesktop.PoseNames.Length][];
    ArmVrSimulation simulation;
    ArmForwardKinematics fk;
    ArmVrDifferentialIk differential;
    Vector3 cartesianHand, cartesianTcp;
    Quaternion cartesianFrame;
    bool cartesianMode, diagnostics;
    Action? pendingMode;
    double pendingModeUntil, meterAt;
    long meterSent, meterAccepted;
    string rateText = "";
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
    bool PoseBusy => Local ? simulation.Playing : Network && ros.TaughtBusy;
    bool Driving => Local ? localModes.Mode == VrSubsystemMode.DRIVE_ONLY : Network && ros.VrDriving;
    bool HoldConfirmed => Local ? localModes.Mode == VrSubsystemMode.ALL_HOLD : Network && ros.VrHoldConfirmed;
    bool ChassisAvailable => Local || Network && ros.VrSubsystems?.drive_available == true;
    bool CartesianAvailable => (Local || selected == Mode.Mock) && differential != null;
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
                i == (int)Action.NextPose ? "Next saved pose" : i == (int)Action.PlayPose ? "Play selected pose" :
                ((Action)i).ToString();
            button.GetComponentInChildren<Text>().text = button.name;
            buttons[i] = button;
        }
        buttons[(int)Action.Disable].GetComponentInChildren<Text>().text = "All Hold";
        buttons[(int)Action.ChassisEnable].GetComponentInChildren<Text>().text = "Drive Mode";
        var panel = (RectTransform)hud.transform.parent;
        panel.sizeDelta = new Vector2(panel.sizeDelta.x, 950);
        try { simulation = new ArmVrSimulation(virtualMinimum, virtualMaximum, virtualGripperCradle,
            virtualRollVelocity, virtualRollAcceleration); }
        catch (ArgumentException ex) { hud.text = ex.Message; return; }
        ArmForwardKinematics.TryExtract(twin, out fk, out _);
        if (fk != null) differential = new ArmVrDifferentialIk(fk);
    }

    void Update()
    {
        if (simulation == null) return;
        var frame = input.Read();
        tracked = focused && !paused && frame.headTracked && frame.rightTracked && frame.armInputsValid &&
            ArmVrJointMapping.ValidPose(frame.rightPose) && ArmVrJointMapping.ValidTrigger(frame.gripper);
        rawGrip = frame.analogGripValid
            ? ArmVrJointMapping.Grip(rawGrip, frame.armGripValue, settings.gripOn, settings.gripOff)
            : frame.armClutch;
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
        AdvanceModeSwitch();
        if (frame.switchMode)
        {
            ReleaseGrip();
            if (rawGrip && tracked && Enabled && !Returning && !PoseBusy)
            {
                gripReady = true;
                Drive(frame);
            }
            notice = "Reference recentered; hold here to keep the arm still.";
        }
        else if (!rawGrip || !tracked || !Enabled || Returning || PoseBusy)
        {
            if (mapping.Captured) ReleaseGrip();
            if (!rawGrip && tracked && Enabled && !Returning && !PoseBusy) gripReady = true;
        }
        else
            Drive(frame);

        UpdateGripper(frame);
        if (Local)
        {
            simulation.Tick(Time.unscaledDeltaTime);
            twin.Show(simulation.Commanded, virtualMinimum[5], virtualGripperCradle);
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
            if (forward.sqrMagnitude < .04f) forward = Vector3.ProjectOnPlane(twin.transform.forward, Vector3.up);
            if (forward.sqrMagnitude < .04f) forward = Vector3.forward;
            var seed = Commanded;
            if (!mapping.Capture(frame.rightPose, Quaternion.LookRotation(forward), frame.gripper, seed) ||
                (Network && !ros.BeginVrGrip(seed)))
            {
                ReleaseGrip();
                notice = Network ? ros.VrGripReason : "No valid local grip reference.";
                return;
            }
            if (cartesianMode)
            {
                if (!CartesianAvailable || !fk.TryEvaluatePwm(seed, out cartesianTcp))
                {
                    ReleaseGrip();
                    notice = "Cartesian reference unavailable for this mode.";
                    return;
                }
                cartesianHand = frame.rightPose.position;
                cartesianFrame = Quaternion.Inverse(twin.RobotBase.rotation);
            }
            nextTarget = 0;
            notice = "Relative reference captured.";
        }
        if (Network && !ros.VrGripPending && !ros.VrGripAcknowledged)
        {
            ReleaseGrip();
            notice = ros.VrGripReason + " Release and squeeze to retry.";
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
        var period = 1.0 / Mathf.Clamp(settings.updatesPerSecond, 10, 40);
        nextTarget = nextTarget == 0 || now-nextTarget >= period ? now + period : nextTarget + period;
        if (cartesianMode)
        {
            var displacement = ArmForwardKinematics.ToBaseMetres(cartesianFrame * (frame.rightPose.position - cartesianHand));
            if (!CartesianAvailable || !differential.Solve(cartesianTcp + displacement * settings.cartesianScale,
                Commanded, Local ? virtualMinimum : pwm.minimum_us, Local ? virtualMaximum : pwm.maximum_us, target))
            {
                ReleaseGrip();
                notice = "Cartesian solution unavailable; prior PWM held.";
                return;
            }
        }
        if (Local) simulation.SetTarget(target, spatialOnly: true);
        else ros.SetVrTarget(target);
    }

    void UpdateGripper(TeleopInputFrame frame)
    {
        var commanded = Commanded;
        var references = ros.VrStatus?.pwm?.reference_us;
        double open = Local ? virtualGripperCradle : references?.Length == 6 ? references[5] : 1500;
        bool overPanel = tracked && !rawGrip &&
            PointAtPanel(new Ray(frame.rightPose.position, frame.rightPose.rotation * Vector3.forward), false, out _);
        double pulse = 0;
        if (!Enabled || !tracked || Returning || PoseBusy || pendingMode.HasValue || overPanel || commanded == null)
        {
            gripper.Reset();
            gripperPickedUp = false;
        }
        else
            gripperPickedUp = gripper.Sample(frame.gripper, commanded[5], 1500, open, out pulse);
        if (Local) simulation.SetGripper(gripperPickedUp, pulse);
        if (Network) ros.SetVrGripper(gripperPickedUp, pulse);
    }

    void ReleaseGrip()
    {
        if (Local && !simulation.Returning && !simulation.Playing) simulation.HoldSpatial();
        if (Network) ros.EndVrGrip();
        mapping.Release();
        gripReady = false;
    }

    void DisableMotion()
    {
        ReleaseGrip();
        gripper.Reset();
        if (Local)
        {
            simulation.Disable();
            localModes.Hold();
        }
        if (Network) ros.VrAllHold();
        pendingMode = null;
        approved = false;
    }

    void RequestModeAfterHold(Action requested)
    {
        bool confirmation = approved;
        DisableMotion();
        approved = confirmation;
        pendingMode = requested;
        pendingModeUntil = Time.realtimeSinceStartupAsDouble + 4;
        notice = "Waiting for the previous subsystem to report hold.";
    }

    void AdvanceModeSwitch()
    {
        if (!pendingMode.HasValue) return;
        if (!focused || paused || Network && (!ros.VrOnline || ros.VrStatus?.state == "FAULT"))
        {
            pendingMode = null;
            approved = false;
            notice = "Mode change cancelled by connection loss or fault.";
            return;
        }
        if (Time.realtimeSinceStartupAsDouble >= pendingModeUntil)
        {
            pendingMode = null;
            approved = false;
            notice = "Mode change cancelled. Verify hold, tracking and cradle support, then select the mode.";
            return;
        }
        if (!HoldConfirmed) return;
        var requested = pendingMode.Value;
        if (!Available(requested))
        {
            notice = requested == Action.Enable ? "Holding. Verify tracking and confirm supported cradle if needed." :
                "Holding. Confirm cradle support and check wheel feedback.";
            return;
        }
        pendingMode = null;
        Operate(requested);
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
            case Action.Stop: return pendingMode.HasValue || Enabled || Driving || Returning || (Network && ros.VrWaiting);
            case Action.ChassisEnable: return !rawGrip && !Returning && chassisTracked && !Driving &&
                ChassisAvailable && (Enabled || HoldConfirmed && (selected != Mode.Real || approved && ros.VrSubsystems.drive_confirmed));
            case Action.Cradle: return Enabled && tracked && !rawGrip && !Returning && !PoseBusy && !mapping.Captured &&
                (Local || (!ros.TaughtBusy && string.IsNullOrEmpty(arm?.pwm?.cradle_return_block) &&
                    (selected == Mode.Mock || approved)));
            case Action.Reset: return Network && ros.VrOnline && !ros.VrWaiting &&
                arm.state == "FAULT" && string.IsNullOrEmpty(arm.fault_reset_block) && arm.Can("reset_fault");
            case Action.Confirm: return !rawGrip && !Returning && !Driving && (Local ? Enabled && !simulation.Moving && !PoseBusy :
                selected == Mode.Real && ros.VrOnline);
            case Action.NextPose: return (Local || Network && ros.VrOnline) && !rawGrip && !PoseBusy;
            case Action.PlayPose: return tracked && !rawGrip && !PoseBusy && (Local ?
                Enabled && !simulation.Moving && localPoses[poseIndex] != null :
                Network && ros.VrPoseAvailable(SelectedPose) && (selected == Mode.Mock || approved));
            case Action.Cartesian: return CartesianAvailable && !rawGrip && !mapping.Captured && !Returning &&
                !Driving && !PoseBusy;
            case Action.Sensitivity: return !rawGrip && !Returning && !Driving;
            case Action.Details: return !rawGrip;
            case Action.SimProfile: return Local && !Enabled && !Driving;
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
                cartesianMode = false; // Explicit environment selection starts in the demonstrated direct mode.
                notice = "Mode selected.";
                break;
            case Action.Connect: ros.VrConnect(selected == Mode.Real ? "real" : "mock"); break;
            case Action.Disconnect: ros.VrDisconnect(); approved = false; break;
            case Action.Enable:
                if (Driving)
                {
                    RequestModeAfterHold(Action.Enable);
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
                pendingMode = null;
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
            case Action.Confirm:
                if (Local)
                {
                    localPoses[poseIndex] = (double[])simulation.Commanded.Clone();
                    notice = "Saved virtual " + SelectedPose + " for this Play session.";
                }
                else approved = !approved;
                break;
            case Action.ChassisEnable:
                if (Enabled)
                {
                    RequestModeAfterHold(Action.ChassisEnable);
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
                if (Local) simulation.Play(localPoses[poseIndex]);
                else ros.VrPlayPose(SelectedPose, approved);
                approved = false;
                break;
            case Action.Cartesian:
                ReleaseGrip();
                cartesianMode = !cartesianMode;
                notice = cartesianMode ? "Cartesian selected. Regrip to capture the TCP reference." : "Direct Joint selected.";
                break;
            case Action.Sensitivity:
                settings.sensitivity = settings.sensitivity < .8f ? 1 : settings.sensitivity < 1.2f ? 1.35f : .65f;
                break;
            case Action.Details: diagnostics = !diagnostics; break;
            case Action.SimProfile: simulation.CycleProfile(); break;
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
        bool moving = Local ? simulation.Moving : ros.VrArmMoving;
        string state = arm?.state == "FAULT" ? "FAULT" : Returning ? "Returning" :
            Enabled ? moving ? "Moving" : "Arm Ready · Holding" : "Disabled";
        string grip = mapping.Captured && (Local || ros.VrGripAcknowledged) ? "Active" :
            rawGrip && mapping.Captured ? "Detected · starting" : rawGrip ? "Detected · blocked" : "Released";
        string subsystem = Local ? localModes.Mode.ToString() : ros.VrSubsystems?.mode ?? "ALL_HOLD (awaiting status)";
        string drive = Driving ? "Left grip + stick · X stops" : Network && ros.VrSubsystems?.hold_confirmed == false &&
            subsystem == "ALL_HOLD" ? "Waiting for zero wheels" : ChassisAvailable ? "Chassis held" : "Chassis inhibited";
        string coordinates = known ? $"Est. TCP mm  X {tcp.x*1000:F1}  Y {tcp.y*1000:F1}  Z {tcp.z*1000:F1}" : "Est. TCP: unknown";
        string values = pulses == null ? "Commanded PWM unavailable" :
            $"µs  CH0 {pulses[0]:F0}   CH1 {pulses[1]:F0}   CH2 {pulses[2]:F0}\n" +
            $"      CH3 {pulses[3]:F0}   CH4 {pulses[4]:F0}   CH5 {pulses[5]:F0}";
        string detail = arm?.state == "FAULT" ? $"{arm.fault_code}: {arm.fault_reason}\n{arm.fault_reset_block}" :
            Network && ros.VrOnline && !arm.calibration_ready ? "Physical commissioning required." :
            Network && (!ros.VrOnline || ros.VrWaiting) ? ros.VrNotice : notice;
        string result = Network ? ros.VrControllerResult : null;
        if (arm?.state != "FAULT")
        {
            if (tracked && rawGrip && !Enabled) detail = Network ? ros.VrGripReason : "Enable Arm first.";
            if (mapping.Captured && mapping.LimitChannel >= 0) detail = $"Joint limit reached · CH{mapping.LimitChannel}.";
            if (!tracked) detail = !frame.headTracked ? "Head tracking lost." : !frame.rightTracked ? "Right controller tracking lost." :
                !frame.armInputsValid ? "Waiting for valid grip, trigger and controller pose." : "Motion inhibited: view inactive or pose invalid.";
            if (cartesianMode && mapping.Captured && differential.WorkspaceLimited) detail = "Workspace limit · following reachable motion.";
        }
        else if (ros.VrWaiting || ros.VrNotice.StartsWith("Controller rejected.", StringComparison.Ordinal))
            detail += "\n" + ros.VrNotice;
        var control = cartesianMode ? "Cartesian XYZ · simulation" : "Direct Joint Teleoperation";
        UpdateRates();
        hud.text = $"TwinSight VR · {mode}\n{subsystem} · {drive}\n{control}\nROS: {connection}  |  Arm: {state}\n" +
            $"Head / Right / Left: {(frame.headTracked ? "OK" : "Lost")} / {(tracked ? "OK" : "Lost")} / " +
            $"{(frame.leftTracked ? "OK" : "Lost")}  |  Grip: {grip}\n{coordinates}\n" +
            "Grip: move · A: recenter · B: Stop & Hold\n" +
            (Enabled ? (gripperPickedUp ? "Trigger: gripper active\n" :
                Local || arm?.pwm?.reference_us?.Length == 6 && arm.pwm.reference_us[5] > 1500
                    ? "Trigger: point away from panel and match current jaw position\n" :
                      "Trigger: verify CH5 open endpoint in desktop calibration\n") : "") +
            (Network && !string.IsNullOrEmpty(ros.TaughtSummary) ? ros.TaughtSummary + "\n" : "") + detail +
            (diagnostics ? $"\n{values}\n{rateText}\nProfile: {(Local ? simulation.Profile : arm?.pwm?.vr_profile)}" +
                (Network && ros.VrGripRoundTripMs > 0 ? $"\nGrip feedback: {ros.VrGripRoundTripMs:F0} ms round trip" : "") +
                (cartesianMode && mapping.Captured ? $"\nTarget residual: {differential.ResidualMetres*1000:F0} mm" : "") +
                (!string.IsNullOrEmpty(result) ? "\n" + result : "") : "");
        for (int i = 0; i < buttons.Length; i++) buttons[i].interactable = Available((Action)i);
        buttons[(int)Action.Confirm].GetComponentInChildren<Text>().text = Local ? "Teach virtual pose" : approved ? "Confirmed ✓" :
            Enabled ? "Confirm path clear" : "Confirm supported cradle";
        buttons[(int)Action.PlayPose].GetComponentInChildren<Text>().text = "Play " + SelectedPose;
        buttons[(int)Action.Cartesian].GetComponentInChildren<Text>().text =
            CartesianAvailable ? cartesianMode ? "Use Direct Joint" : "Use Cartesian" : "Cartesian (sim only)";
        buttons[(int)Action.Sensitivity].GetComponentInChildren<Text>().text = $"Sensitivity {settings.sensitivity:F2}×";
        buttons[(int)Action.Details].GetComponentInChildren<Text>().text = diagnostics ? "Hide details" : "Diagnostics";
        buttons[(int)Action.SimProfile].GetComponentInChildren<Text>().text = Local ? simulation.Profile : "Pi rate profile";
        buttons[(int)Action.Enable].GetComponentInChildren<Text>().text = Driving ? "Arm Mode" : "Enable Arm";
    }

    void UpdateRates()
    {
        if (!Network) return;
        double now = Time.realtimeSinceStartupAsDouble;
        double window = now-meterAt;
        if (window < 1) return;
        long sent = ros.VrTargetsSent, accepted = ros.VrStatus?.pwm?.vr_samples ?? 0;
        rateText = $"Targets: {(sent-meterSent)/window:F0} sent/s, {Math.Max(0, accepted-meterAccepted)/window:F0} accepted/s" +
            $" · rejected {ros.VrStatus?.pwm?.vr_rejected ?? 0}";
        meterAt = now;
        meterSent = sent;
        meterAccepted = accepted;
    }

    void OnApplicationFocus(bool value) { focused = value; if (!value && simulation != null) DisableMotion(); }
    void OnApplicationPause(bool value) { paused = value; if (value && simulation != null) DisableMotion(); }
    void OnDisable() { if (simulation != null) DisableMotion(); }
}
