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
    public Transform chassisDeck;
    public ArmVrJointSettings settings = new ArmVrJointSettings();
    public double[] virtualMinimum = { 1000, 1000, 1500, 1500, 1000, ArmTwinPulseView.DefaultGripperOpenUs };
    public double[] virtualMaximum = { 3000, 2500, 3000, 3000, 3000, ArmTwinPulseView.DefaultGripperClosedUs };
    public double virtualGripperCradle = ArmTwinPulseView.DefaultGripperOpenUs;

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
    Transform chassisRoot;
    Vector3 chassisOrigin, chassisForward;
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
    bool DrivePoseReady => Local || Network && ros.VrSubsystems?.drive_pose_ready == true;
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
        // Keep the three primary motor controls next to each other.
        SwapButtonPositions(Action.Disable, Action.ChassisEnable);
        buttons[(int)Action.Disable].GetComponentInChildren<Text>().text = "All Hold";
        buttons[(int)Action.Stop].GetComponentInChildren<Text>().text = "Stop All";
        var panel = (RectTransform)hud.transform.parent;
        panel.sizeDelta = new Vector2(panel.sizeDelta.x, 950);
        try { simulation = new ArmVrSimulation(virtualMinimum, virtualMaximum, virtualGripperCradle); }
        catch (ArgumentException ex) { hud.text = ex.Message; return; }
        ArmForwardKinematics.TryExtract(twin, out fk, out _);
        if (fk != null) differential = new ArmVrDifferentialIk(fk);
        if (chassisDeck)
        {
            chassisRoot = new GameObject("TurboPi command-estimated twin").transform;
            chassisOrigin = chassisRoot.position = chassisDeck.position;
            chassisForward = Vector3.ProjectOnPlane(twin.RobotBase.forward, Vector3.up).normalized;
            chassisDeck.SetParent(chassisRoot, true);
            twin.transform.SetParent(chassisRoot, true);
        }
    }

    void SwapButtonPositions(Action first, Action second)
    {
        var a = (RectTransform)buttons[(int)first].transform;
        var b = (RectTransform)buttons[(int)second].transform;
        (a.anchoredPosition, b.anchoredPosition) = (b.anchoredPosition, a.anchoredPosition);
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
        if (frame.switchView) Operate(Action.Stop);
        if (Driving && !pendingMode.HasValue)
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
            twin.Show(simulation.Commanded, virtualGripperCradle, virtualMaximum[5]);
            if (!simulation.Enabled && localModes.Mode == VrSubsystemMode.ARM_ONLY) localModes.Hold();
        }
        if (previousReturning && !Returning)
        {
            ReleaseGrip();
            if ((Local && simulation.CradleReached) || ros.VrStatus?.pwm?.cradle_return_state == "reached")
                notice = "Cradle setpoint reached. Release and regrip to move.";
        }
        previousReturning = Returning;
        if (chassisRoot && (Local || ros.VrSubsystems != null))
        {
            float distance = Local ? localModes.ChassisDistance : ros.VrSubsystems.chassis_distance_m;
            if (Finite(distance)) chassisRoot.position = chassisOrigin + chassisForward * distance;
        }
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
            Time.unscaledDeltaTime, target, !Local && pwm.wrist_roll_configured ? pwm.wrist_roll_gain_us_degree : (float?)null))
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
        var state = ros.VrStatus?.pwm;
        double open = Local ? virtualGripperCradle : state?.gripper_open_us ?? 0;
        double closed = Local ? virtualMaximum[5] : state?.gripper_closed_us ?? 0;
        bool overPanel = tracked && !rawGrip &&
            PointAtPanel(new Ray(frame.rightPose.position, frame.rightPose.rotation * Vector3.forward), false, out _);
        double pulse = 0;
        if (!Enabled || !tracked || Returning || PoseBusy || pendingMode.HasValue || overPanel || commanded == null)
        {
            gripper.Reset();
            gripperPickedUp = false;
        }
        else
            gripperPickedUp = gripper.Sample(frame.gripper, commanded[5], closed, open, out pulse);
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
        DisableMotion();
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
        pendingMode = null;
        if (!Available(requested))
        {
            pendingMode = requested;
            notice = requested == Action.Enable ? "Holding. Waiting for arm readiness and tracking." :
                "Holding. Waiting for wheel acknowledgement and a stowed arm.";
            return;
        }
        Operate(requested);
    }

    static bool Finite(float value) => !float.IsNaN(value) && !float.IsInfinity(value);

    void DriveChassis(TeleopInputFrame frame)
    {
        if (!chassisTracked || frame.enable)
        {
            DisableMotion();
            notice = "Wheel Motors OFF. Enable explicitly before driving again.";
            return;
        }
        if (driveGripWasHeld && !frame.baseClutch)
        {
            driveGripReady = driveGripWasHeld = false;
            if (Local) localModes.ReleaseDriveGrip();
            else ros.VrReleaseDriveGrip();
            return;
        }
        if (!Local && ros.VrWaiting) return;
        if (!frame.baseClutch && (Local || ros.VrSubsystems.drive_confirmed)) driveGripReady = true;
        driveGripWasHeld = driveGripReady && frame.baseClutch;
        float limit = Local ? .05f : ros.VrSubsystems.max_forward_m_s;
        Vector3 velocity = driveGripWasHeld ? new Vector3(Mathf.Clamp(frame.moveStick.y, -1, 1) * limit, 0, 0) : Vector3.zero;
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
            case Action.Enable: return Enabled || tracked && !rawGrip && !pendingMode.HasValue &&
                (Driving || !Returning && HoldConfirmed &&
                (Local || (Network && ros.VrOnline && !ros.VrWaiting && arm.calibration_ready &&
                 (arm.state == "READY" ? Commanded != null && arm.outputs_enabled && arm.outputs_known :
                  arm.state == "UNKNOWN" || arm.state == "PARKED" || arm.state == "POWER_OFF"))));
            case Action.Disable:
                return pendingMode.HasValue || Enabled || Driving || Returning || (Network && ros.VrWaiting);
            case Action.Stop: return Local || ros.VrOnline || pendingMode.HasValue;
            case Action.ChassisEnable: return Driving || !rawGrip && !Returning && !pendingMode.HasValue &&
                chassisTracked && ChassisAvailable && DrivePoseReady &&
                (Enabled || HoldConfirmed && (Local || ros.VrSubsystems.drive_confirmed));
            case Action.Cradle: return Enabled && tracked && !rawGrip && !Returning && !PoseBusy && !mapping.Captured &&
                (Local || (!ros.TaughtBusy && string.IsNullOrEmpty(arm?.pwm?.cradle_return_block) &&
                    (selected == Mode.Mock || approved)));
            case Action.Reset: return Network && ros.VrOnline && !ros.VrWaiting &&
                arm.state == "FAULT" && string.IsNullOrEmpty(arm.fault_reset_block) && arm.Can("reset_fault");
            case Action.Confirm: return !rawGrip && !Returning && !Driving && (Local ? Enabled && !simulation.Moving && !PoseBusy :
                selected == Mode.Real && Enabled && ros.VrOnline);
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
                if (Enabled)
                {
                    DisableMotion();
                    notice = "Arm Motors OFF · holding the last PWM.";
                    break;
                }
                if (Driving)
                {
                    RequestModeAfterHold(Action.Enable);
                    break;
                }
                if (Local)
                {
                    if (localModes.Enable(VrSubsystemMode.ARM_ONLY, !simulation.Enabled, true)) simulation.Enable();
                }
                else ros.VrEnable(true); // Arm-on is the support confirmation when initialization is required.
                approved = false;
                notice = "Enable requested. Squeeze the right grip after ready.";
                break;
            case Action.Disable: DisableMotion(); notice = "Disable requested; arm holds PWM."; break;
            case Action.Stop: DisableMotion(); notice = "Stop All requested."; break;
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
                if (Driving)
                {
                    DisableMotion();
                    notice = "Wheel Motors OFF requested.";
                    break;
                }
                if (Enabled)
                {
                    RequestModeAfterHold(Action.ChassisEnable);
                    break;
                }
                driveGripReady = driveGripWasHeld = false;
                nextDrive = 0;
                if (Local) localModes.Enable(VrSubsystemMode.DRIVE_ONLY, !simulation.Enabled, true);
                else ros.VrEnableDrive();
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
        string subsystem = Local ? localModes.Mode.ToString() : ros.VrSubsystems?.mode ?? "Mode unknown";
        var wheelStatus = ros.VrSubsystems;
        string drive = Local ? (localModes.ChassisVelocity.x == 0 ? "Simulated command zero" : "Simulated command nonzero") :
            wheelStatus?.wheel_output ?? "Wheel feedback unavailable";
        string wheelGuard = wheelStatus?.chassis_state ?? (Driving ? "Grip + stick · X stops" : "");
        var duties = wheelStatus?.wheel_duty_pct;
        if (duties?.Length == 4)
            wheelGuard += $"\nDuty %  M1 {duties[0]:F1}  M2 {duties[1]:F1}  M3 {duties[2]:F1}  M4 {duties[3]:F1}" +
                (wheelStatus.wheel_test_motor > 0 ? $"  ·  TEST M{wheelStatus.wheel_test_motor}" : "");
        float distance = Local ? localModes.ChassisDistance : wheelStatus?.chassis_distance_m ?? 0;
        string baseInfo = Local || wheelStatus != null ? $"Base travel (command estimate): {distance:F2} m" : "Base travel unavailable";
        string coordinates = known ? $"Est. TCP mm  X {tcp.x*1000:F1}  Y {tcp.y*1000:F1}  Z {tcp.z*1000:F1}" : "Est. TCP: unknown";
        string values = pulses == null ? "Commanded PWM unavailable" :
            $"µs  CH0 {pulses[0]:F0}   CH1 {pulses[1]:F0}   CH2 {pulses[2]:F0}\n" +
            $"      CH3 {pulses[3]:F0}   CH4 {pulses[4]:F0}   CH5 {pulses[5]:F0}";
        string detail = arm?.state == "FAULT" ? $"{arm.fault_code}: {arm.fault_reason}\n{arm.fault_reset_block}" :
            Network && ros.VrOnline && !arm.calibration_ready ? "Physical commissioning required." :
            Network && (!ros.VrOnline || ros.VrWaiting) ? ros.VrNotice : notice;
        if (notice == "Stop All requested." && HoldConfirmed && arm?.state != "FAULT")
            detail = "All Hold confirmed.";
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
        if (Network && arm != null && arm.state != "FAULT")
        {
            if (selected == Mode.Real && ChassisAvailable && !DrivePoseReady)
                detail += "\nStow and support the arm at cradle before Wheel Motors ON.";
            else if (selected == Mode.Real && !Enabled && !pendingMode.HasValue && arm.state != "READY")
                detail += "\nSupport the arm at cradle before enabling either motor group.";
            if (pendingMode.HasValue)
                detail = notice;
        }
        var control = cartesianMode ? "Cartesian XYZ · simulation" : "Direct Joint Teleoperation";
        UpdateRates();
        hud.text = $"TwinSight VR · {mode}\n{subsystem} · {drive}\n{wheelGuard}\n{baseInfo}\n{control}\nROS: {connection}  |  Arm: {state}\n" +
            $"Head / Right / Left: {(frame.headTracked ? "OK" : "Lost")} / {(tracked ? "OK" : "Lost")} / " +
            $"{(frame.leftTracked ? "OK" : "Lost")}  |  Grip: {grip}\n{coordinates}\n" +
            "Grip: move · A: recenter · B: Stop & Hold\n" +
            (Enabled ? (gripperPickedUp ? "Trigger: gripper active\n" :
                Local || arm?.pwm?.gripper_open_us > 0 && arm.pwm.gripper_open_us != arm.pwm.gripper_closed_us
                    ? "Trigger: point away from panel and move the trigger to take control\n" :
                      "Trigger: no calibrated CH5 range reported\n") : "") +
            (Network && !string.IsNullOrEmpty(ros.TaughtSummary) ? ros.TaughtSummary + "\n" : "") + detail +
            (diagnostics ? $"\n{values}\n{rateText}\nProfile: {(Local ? simulation.Profile : arm?.pwm?.vr_profile)}" +
                (Network && ros.VrGripRoundTripMs > 0 ? $"\nGrip feedback: {ros.VrGripRoundTripMs:F0} ms round trip" : "") +
                (cartesianMode && mapping.Captured ? $"\nTarget residual: {differential.ResidualMetres*1000:F0} mm" : "") +
                (!string.IsNullOrEmpty(result) ? "\n" + result : "") : "");
        for (int i = 0; i < buttons.Length; i++) buttons[i].interactable = Available((Action)i);
        buttons[(int)Action.Confirm].GetComponentInChildren<Text>().text = Local ? "Teach virtual pose" :
            approved ? "Confirmed ✓" : "Confirm path clear";
        buttons[(int)Action.PlayPose].GetComponentInChildren<Text>().text = "Play " + SelectedPose;
        buttons[(int)Action.Cartesian].GetComponentInChildren<Text>().text =
            CartesianAvailable ? cartesianMode ? "Use Direct Joint" : "Use Cartesian" : "Cartesian (sim only)";
        buttons[(int)Action.Sensitivity].GetComponentInChildren<Text>().text = $"Sensitivity {settings.sensitivity:F2}×";
        buttons[(int)Action.Details].GetComponentInChildren<Text>().text = diagnostics ? "Hide details" : "Diagnostics";
        buttons[(int)Action.SimProfile].GetComponentInChildren<Text>().text = Local ? simulation.Profile : "Pi rate profile";
        buttons[(int)Action.Enable].GetComponentInChildren<Text>().text = Enabled ? "Arm Motors OFF" : "Arm Motors ON";
        buttons[(int)Action.ChassisEnable].GetComponentInChildren<Text>().text = Driving ? "Wheel Motors OFF" : "Wheel Motors ON";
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
