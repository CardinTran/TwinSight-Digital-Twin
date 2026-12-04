using System;
using System.Globalization;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Std;
using TwinSight.Teleoperation;

public sealed partial class ArmIntegrationDesktop : MonoBehaviour
{
    [Serializable] public class PwmStatus
    {
        public string owner, result, config_path, pca_status, connection_session;
        public int protocol_version;
        public double[] minimum_us, maximum_us, reference_us, accepted_us, commanded_us, estimated_us;
        public bool cradle_return_supported;
        public long cradle_return_sequence;
        public string cradle_return_state, cradle_return_block;
        public int cradle_return_step, cradle_return_steps;
        public float cradle_return_progress;
        public bool vr_supported;
        public long vr_clutch, vr_sequence;
        public bool vr_stream_supported;
        public long vr_samples, vr_rejected;
        public string vr_profile;
        public double gripper_open_us, gripper_closed_us;
        public bool wrist_roll_configured;
        public float wrist_roll_gain_us_degree;
        public ArmVrSubsystemStatus subsystems;
        public TaughtPoseStatus taught_poses;
        public CartesianStatus cartesian;
        public JointCalibrationStatus joint_calibration;
    }
    [Serializable] public class JointCalibrationStatus
    {
        public int channel;
        public int[] available;
        public int[] ignored, imported;
        public bool support_required, settled;
        public double[] electrical_minimum_us, electrical_maximum_us;
        public bool minimum_captured, maximum_captured;
        public double minimum_us, maximum_us;
    }
    [Serializable] public class ArmStatus : LifecycleSnapshot
    {
        public string controller_epoch;
        public bool calibration_ready;
        public long status_sequence;
        public PwmStatus pwm;
    }
    [Serializable] class PwmPacket
    {
        public int version = 2;
        public string action, epoch, session, authorization;
        public long sequence;
        public bool supported;
        public bool return_confirmed;
        public double[] pulse_us;
        public double[] seed_us;
        public float[] target_m;
        public string geometry, preview_token;
        public bool clearance;
        public string owner_kind;
        public long clutch;
        public float[] chassis_velocity;
        public string pose_name;
        public string stream_window;
        public int channel, step;
        public bool gripper_active;
        public double gripper_us;
    }

    public ROSConnection connection;
    public ArmTwinPulseView twin;
    public string robotIp = "192.168.149.1";
    public int tcpPort = 10000;

    static readonly string[] Labels = { "Base", "Shoulder", "Elbow", "Wrist pitch", "Wrist roll", "Gripper" };
    readonly double[] staged = new double[6];
    double[] target;
    ArmStatus status;
    readonly DesktopArmStatusTiming statusTiming = new DesktopArmStatusTiming();
    double pendingUntil, lifecycleUntil, nextHello, grantReceived;
    PwmPacket grant;
    long sequence;
    double[] pendingTarget;
    bool returnQueued, returnConfirmed;
    long returnSequence, completedReturnSequence;
    double returnReplyDeadline;
    bool linkObserved, statusWasFresh;
    string session, port, notice = "Connect to inspect controller status.";
    bool confirmed, initializing, enableRequested, enableSent, hasPoseFeedback, seededFeedback;
    int generation;
    Vector2 scroll;
    ArmForwardKinematics forwardKinematics;
    Vector3 tcpBaseMetres;
    bool tcpKnown;
    int calibrationChannel = -1, calibrationStep;
    string calibrationAction;
    bool calibrationClearance, showCalibration;
    bool Calibrating => Fresh && status.pwm?.joint_calibration != null && status.pwm.joint_calibration.channel >= 0;

    double Now => Time.realtimeSinceStartupAsDouble;
    bool Link => connection.HasConnectionThread && !connection.HasConnectionError;
    bool StatusReceiving => statusTiming.Fresh(Link, Now);
    bool Fresh => StatusReceiving && ModeMatches && session != null && status?.pwm?.protocol_version == 2 && status.pwm.connection_session == session;
    bool HasGrant => Fresh && grant != null && Now - grantReceived < .15;
    bool Owned => Fresh && status.motion_enabled && enableRequested && status.pwm?.owner == session;
    bool Waiting => pendingUntil > 0;
    bool Returning => Fresh && status.pwm?.cradle_return_state == "returning";
    bool ReturnPending => returnQueued || returnSequence != 0;

    void Start()
    {
        port = tcpPort.ToString(CultureInfo.InvariantCulture);
        connection.Subscribe<StringMsg>("/arm/lifecycle", ReceiveStatus);
        connection.RegisterPublisher<StringMsg>("/arm/pwm_commands", queue_size: 1, latch: false);
        connection.Subscribe<StringMsg>("/arm/desktop_authorization", ReceiveGrant);
        connection.RegisterRosService<SetBoolRequest, SetBoolResponse>("/arm/enable");
        connection.RegisterRosService<TriggerRequest, TriggerResponse>("/arm/stop");
        connection.RegisterRosService<TriggerRequest, TriggerResponse>("/arm/reset_fault");
    }

    void ReceiveStatus(StringMsg message)
    {
        try
        {
            var value = JsonUtility.FromJson<ArmStatus>(message.data);
            if (value == null || value.schema_version != 1 || (value.mode != "real" && value.mode != "mock") ||
                string.IsNullOrEmpty(value.state) || (value.pwm?.protocol_version == 2 && value.status_sequence <= 0)) return;
            string previousEpoch = statusTiming.Epoch;
            if (!statusTiming.Accept(value.controller_epoch, value.status_sequence, value.stamp_sec, Now)) return;
            if (previousEpoch != value.controller_epoch)
            {
                if (previousEpoch != null)
                    RotateSession("Controller restarted. Explicit enable is required.");
            }
            bool wasCalibrating = Calibrating;
            status = value;
            SyncCommandedPose(Fresh);
            if (wasCalibrating && !Calibrating && Owned && seededFeedback)
            {
                target = (double[])value.pwm.commanded_us.Clone();
                Array.Copy(target, staged, staged.Length);
                calibrationClearance = false;
            }
            if (vrInterface) ObserveGripFeedback();
            SyncTaughtPose();
            UpdateCartesianFeedback();
            if (target == null && Owned && seededFeedback)
            {
                target = (double[])value.pwm.commanded_us.Clone();
                Array.Copy(target, staged, 6);
                pendingUntil = 0;
                notice = "Desktop session enabled. Edit requested pulses, then Apply.";
            }
            if (pendingTarget != null && SamePulses(pendingTarget, value.pwm?.accepted_us))
            {
                target = pendingTarget;
                pendingTarget = null;
                notice = "Target accepted.";
            }
            if (Fresh && returnSequence != 0 && value.pwm?.cradle_return_sequence == returnSequence)
            {
                returnSequence = 0;
                notice = value.pwm.cradle_return_state == "rejected" ? value.pwm.result : "Return accepted.";
            }
            if (Owned && seededFeedback && value.pwm.cradle_return_state == "reached" &&
                value.pwm.cradle_return_sequence > completedReturnSequence)
            {
                completedReturnSequence = value.pwm.cradle_return_sequence;
                target = (double[])value.pwm.commanded_us.Clone();
                Array.Copy(target, staged, staged.Length);
            }
            if (target != null && !Owned) ResetLocal("Desktop session ended. Inspect lifecycle and fault.");
            if (initializing && (value.state == "INITIALIZING" || value.state == "PREFLIGHT_CHECK" ||
                value.state == "SERVO_ENABLING" || value.state == "HOMING")) pendingUntil = 0;
            if (value.state == "FAULT" && (initializing || enableRequested))
                ResetLocal("Arm fault: " + value.fault_reason);
        }
        catch (ArgumentException ex) { notice = "Malformed arm status: " + ex.Message; }
    }

    void SyncCommandedPose(bool currentSession)
    {
        var pulses = status?.pwm?.commanded_us;
        if (!currentSession || !status.commanded_valid || !Valid(pulses, commanded: true))
        {
            seededFeedback = false;
            tcpKnown = false;
            return;
        }
        if (!seededFeedback) Array.Copy(pulses, staged, staged.Length);
        seededFeedback = true;
        twin.Show(pulses, GripperOpenReference, GripperClosedReference);
        hasPoseFeedback = true;
        if (forwardKinematics == null)
            ArmForwardKinematics.TryExtract(twin, out forwardKinematics, out _);
        tcpKnown = forwardKinematics != null && forwardKinematics.TryEvaluatePwm(pulses, out tcpBaseMetres);
    }

    void ReceiveGrant(StringMsg message)
    {
        if (!Fresh) return;
        try
        {
            var value = JsonUtility.FromJson<PwmPacket>(message.data);
            if (value != null && value.version == 2 && value.epoch == status.controller_epoch &&
                value.session == session && !string.IsNullOrEmpty(value.authorization))
            {
                grant = value;
                grantReceived = Now;
                if (!string.IsNullOrEmpty(value.stream_window))
                {
                    vrWindow = value.stream_window;
                    vrWindowAt = Now;
                }
            }
        }
        catch (ArgumentException) { }
    }

    void Update()
    {
        bool link = Link;
        if ((linkObserved && !link) || (statusWasFresh && !Fresh))
        {
            RotateSession("Connection or arm status lost. Robot watchdog holds prior PWM.");
            statusTiming.Invalidate();
        }
        linkObserved = link;
        statusWasFresh = Fresh;
        if (StatusReceiving && ModeMatches && !Fresh && session != null && status.pwm?.protocol_version == 2 && Now >= nextHello)
        {
            nextHello = Now + .4;
            var hello = new PwmPacket { action = "connect", epoch = status.controller_epoch, session = session };
            connection.Publish("/arm/pwm_commands", new StringMsg(JsonUtility.ToJson(hello)));
        }
        if (Waiting && Now >= pendingUntil)
            ResetLocal("No acknowledgement. Inspect the controller response and try again.");
        if (initializing && Now >= lifecycleUntil)
            StopMotion(true);
        if (returnSequence != 0 && Now >= returnReplyDeadline)
        {
            returnSequence = 0;
            notice = "No return acknowledgement. Check controller feedback before retrying.";
        }
        if (cartesianReply != 0 && Now >= cartesianReplyDeadline)
            InvalidateCartesian("No Cartesian acknowledgement. Check controller status and preview again.");
        if (vrInterface && Owned && SendVrInput()) return;
        if (!HasGrant) return;
        if (vrInterface && SendVrSubsystem()) return;
        if (enableRequested && !enableSent && status.state == "READY")
        {
            initializing = false;
            enableSent = Send("enable");
            pendingUntil = Now + 2;
        }
        else if (initializing && status.state != "UNKNOWN" && status.state != "PARKED" && status.state != "POWER_OFF")
            Send("heartbeat");
        else if (Owned && target != null)
        {
            if (calibrationAction != null)
            {
                Send(calibrationAction);
                calibrationAction = null;
                return;
            }
            if (Calibrating)
            {
                Send("heartbeat");
                return;
            }
            if (SendTaughtPose()) return;
            if (SendQueuedCartesian()) return;
            if (returnQueued)
            {
                returnQueued = false;
                var pwm = status.pwm;
                if (pwm.cradle_return_supported && string.IsNullOrEmpty(pwm.cradle_return_block) &&
                    Valid(pwm.reference_us) && Send("return_cradle"))
                {
                    Array.Copy(pwm.reference_us, staged, staged.Length);
                    returnSequence = sequence;
                    returnReplyDeadline = Now + 1.0;
                    notice = "Waiting for cradle return acknowledgement.";
                }
                else
                    notice = pwm.cradle_return_block ?? "Cradle return is unavailable.";
                returnConfirmed = false;
                return;
            }
            if (pendingTarget != null && !Valid(pendingTarget))
            {
                pendingTarget = null;
                notice = "Staged values no longer fit the permitted ranges.";
            }
            Send(pendingTarget == null ? "heartbeat" : "target", pendingTarget);
        }
    }

    bool HasLimits => status?.pwm?.minimum_us?.Length == 6 && status.pwm.maximum_us?.Length == 6;
    double Minimum(int i) => HasLimits ? status.pwm.minimum_us[i] : ArmTwinPulseView.MinimumPreviewPulse(i);
    double Maximum(int i) => HasLimits ? status.pwm.maximum_us[i] : ArmTwinPulseView.MaximumPreviewPulse(i);
    double GripperOpenReference => status?.pwm?.gripper_open_us > 0 ? status.pwm.gripper_open_us : Minimum(5);
    double GripperClosedReference => status?.pwm?.gripper_closed_us > 0 ? status.pwm.gripper_closed_us :
        ArmTwinPulseView.DefaultGripperClosedUs;

    bool Valid(double[] values, bool commanded = false)
    {
        if (!HasLimits || values == null || values.Length != 6) return false;
        for (int i = 0; i < 6; i++)
        {
            var calibration = status.pwm.joint_calibration;
            bool trial = commanded && Calibrating && i == calibration.channel;
            double min = trial ? calibration.electrical_minimum_us[i] : Minimum(i);
            double max = trial ? calibration.electrical_maximum_us[i] : Maximum(i);
            if (!RobotConfiguration.Finite(values[i]) || values[i] < min || values[i] > max) return false;
        }
        return true;
    }

    bool Send(string action, double[] pulses = null, ArmCartesianTarget draft = null, string previewToken = null)
    {
        if (!HasGrant) return false;
        var packet = grant;
        grant = null;
        packet.action = action;
        packet.sequence = ++sequence;
        packet.supported = confirmed || status.mode == "mock";
        packet.return_confirmed = action == "return_cradle" && returnConfirmed;
        packet.pulse_us = pulses;
        if (draft != null)
        {
            Vector3 goal = draft.TargetMetres;
            packet.target_m = new[] { goal.x, goal.y, goal.z };
            packet.seed_us = draft.Seed;
            packet.geometry = forwardKinematics.GeometryJson;
        }
        packet.preview_token = previewToken;
        packet.clearance = cartesianClearance;
        if (action.StartsWith("cal_", StringComparison.Ordinal))
        {
            packet.channel = Calibrating ? status.pwm.joint_calibration.channel : calibrationChannel;
            packet.step = calibrationStep;
            packet.clearance = calibrationClearance;
        }
        if (action == "teach_pose" || action == "play_pose")
        {
            packet.pose_name = queuedPoseName;
            packet.clearance = taughtClearance;
        }
        if (vrInterface)
        {
            packet.owner_kind = "vr";
            packet.clutch = vrExpected;
            if (action == "drive_target") packet.chassis_velocity = driveTarget;
        }
        connection.Publish("/arm/pwm_commands", new StringMsg(JsonUtility.ToJson(packet)));
        return true;
    }

    void Enable()
    {
        if (!HasGrant) return;
        enableRequested = true;
        if (status.state != "READY")
        {
            initializing = Send("activate");
            lifecycleUntil = Now + 45;
            pendingUntil = Now + 3;
            notice = "Waiting for supported cradle activation.";
        }
        else
        {
            enableSent = Send("enable");
            pendingUntil = Now + 2;
            notice = "Waiting for desktop enable.";
        }
    }

    void RotateSession(string reason)
    {
        ResetLocal(reason);
        session = Guid.NewGuid().ToString("N");
        sequence = 0;
        cartesianCompleted = 0;
        nextHello = 0;
    }

    static bool SamePulses(double[] a, double[] b)
    {
        if (a == null || b == null || a.Length != b.Length) return false;
        for (int i = 0; i < a.Length; i++)
            if (a[i] != b[i]) return false;
        return true;
    }

    void Complete(int ticket, bool success, string message)
    {
        if (ticket != generation) return;
        pendingUntil = 0;
        notice = (success ? "Controller acknowledged. " : "Controller rejected. ") + message;
    }

    void ResetLocal(string reason)
    {
        generation++;
        grant = null;
        target = pendingTarget = null;
        ResetVrInput();
        ClearTaughtQueue();
        completedPoseSequence = 0;
        returnQueued = returnConfirmed = false;
        InvalidateCartesian();
        returnSequence = completedReturnSequence = 0;
        initializing = enableRequested = enableSent = false;
        pendingUntil = 0;
        confirmed = false;
        calibrationAction = null;
        calibrationClearance = false;
        seededFeedback = false;
        tcpKnown = false;
        notice = reason;
    }

    void StopMotion(bool urgent)
    {
        bool mayBeMoving = enableRequested || initializing || (Fresh && status.motion_enabled);
        ResetLocal("Stopped sending motion commands.");
        if (!Link || (!mayBeMoving && !urgent)) return;
        int ticket = generation;
        pendingUntil = Now + 3;
        if (urgent)
            connection.SendServiceMessage<TriggerResponse>("/arm/stop", new TriggerRequest(),
                response => Complete(ticket, response.success, response.message));
        else
            connection.SendServiceMessage<SetBoolResponse>("/arm/enable", new SetBoolRequest(false),
                response => Complete(ticket, response.success, response.message));
    }

    void OnApplicationFocus(bool focused)
    {
        if (!focused && connection && (enableRequested || initializing)) StopMotion(!vrInterface || initializing);
    }

    void OnDisable()
    {
        InvalidateCartesian();
        if (ghost) Destroy(ghost.gameObject);
        if (ghostMaterial) Destroy(ghostMaterial);
        if (connection && (enableRequested || initializing)) StopMotion(!vrInterface || initializing);
    }

    void OnApplicationPause(bool paused)
    {
        if (paused && connection && (enableRequested || initializing)) StopMotion(!vrInterface || initializing);
    }

    void Connect()
    {
        if (string.IsNullOrWhiteSpace(robotIp) || !int.TryParse(port, out int parsed) || parsed < 1 || parsed > 65535)
        { notice = "Enter a host and a TCP port from 1 to 65535."; return; }
        RotateSession("Connecting. Waiting for arm status.");
        statusTiming.Reset();
        statusWasFresh = false;
        status = null;
        connection.Connect(robotIp.Trim(), parsed);
    }

    static string Pulse(double[] values, int i) => values?.Length == 6 ? values[i].ToString("F1") : "â€”";

    static readonly Color Panel = new Color(.075f, .10f, .14f);
    static readonly Color Row = new Color(.115f, .15f, .20f);
    static readonly Color TextColor = new Color(.94f, .96f, .99f);
    static readonly Color Muted = new Color(.68f, .75f, .83f);
    static readonly Color Accent = new Color(.30f, .83f, .78f);
    static readonly Color Warning = new Color(1f, .72f, .45f);
    GUIStyle titleStyle, textStyle, smallStyle, mutedStyle, warningStyle, thumbStyle;
    bool showFeedback;

    void PrepareStyles()
    {
        if (titleStyle != null) return;
        titleStyle = LabelStyle(23, TextColor, FontStyle.Bold);
        textStyle = LabelStyle(14, TextColor);
        smallStyle = LabelStyle(12, TextColor);
        mutedStyle = LabelStyle(12, Muted);
        warningStyle = LabelStyle(12, Warning);
        thumbStyle = new GUIStyle(GUI.skin.horizontalSliderThumb) { fixedWidth = 14, fixedHeight = 18 };
    }

    static GUIStyle LabelStyle(int size, Color color, FontStyle weight = FontStyle.Normal) =>
        new GUIStyle(GUI.skin.label) { fontSize = size, fontStyle = weight, wordWrap = true, normal = { textColor = color } };

    static void Fill(Rect rect, Color color)
    {
        var old = GUI.color;
        GUI.color = color;
        GUI.DrawTexture(rect, Texture2D.whiteTexture);
        GUI.color = old;
    }

    void OnGUI()
    {
        if (!connection || vrInterface) return;
        PrepareStyles();
        var oldMatrix = GUI.matrix;
        float scale = Mathf.Clamp(Mathf.Min(Screen.width / 1030f, Screen.height / 560f), .65f, 1.25f);
        GUI.matrix = Matrix4x4.Scale(new Vector3(scale, scale, 1));
        float viewWidth = Screen.width / scale;
        float viewHeight = Screen.height / scale;
        bool showTwin = viewWidth >= 720;
        float width = (showTwin ? viewWidth * .55f : viewWidth) - 16;
        var panel = new Rect(8, 8, width, viewHeight - 16);
        Fill(panel, Panel);
        GUILayout.BeginArea(new Rect(panel.x + 12, panel.y + 8, panel.width - 24, panel.height - 16));

        GUILayout.Label("Arm controls", titleStyle);
        DrawConnection();
        var pwm = Fresh ? status.pwm : null;
        if (Fresh && status.mode == "real" &&
            pwm?.pca_status?.StartsWith("PCA9685 communication unavailable", StringComparison.Ordinal) == true)
            GUILayout.Label(pwm.pca_status, warningStyle);
        DrawSetup(pwm);

        GUILayout.Space(4);
        GUILayout.BeginHorizontal();
        if (GUILayout.Button("PWM sliders")) showCartesian = false;
        if (GUILayout.Button("Cartesian control")) showCartesian = true;
        if (!showCartesian) showFeedback = GUILayout.Toggle(showFeedback, "Show feedback", GUILayout.Width(112));
        GUILayout.EndHorizontal();
        if (!showCartesian)
            GUILayout.Label(Owned ? "Stage a change, then select Apply pulses." : "Enable the arm to stage and apply PWM values.", mutedStyle);

        scroll = GUILayout.BeginScrollView(scroll, GUIStyle.none, GUI.skin.verticalScrollbar);
        if (showCartesian && !Calibrating) DrawCartesian();
        else
        {
            for (int i = 0; i < Labels.Length; i++) DrawServo(i, pwm, panel.width >= 455);
            if (!Calibrating) DrawTeachPoses(pwm);
        }
        GUILayout.EndScrollView();

        DrawActions(pwm);
        if (!vrInterface) DrawJointCalibration(pwm);
        GUILayout.EndArea();

        if (showTwin)
        {
            float x = viewWidth * .55f + 16;
            GUI.Label(new Rect(x, 12, viewWidth - x - 12, 24), "Estimated pose Â· no measured joint feedback", textStyle);
            string viewState = Fresh && seededFeedback ? "Based on controller-commanded PWM" :
                Fresh ? "Position unknown · visualization is a reference only" :
                hasPoseFeedback ? "Last reported pose · no fresh feedback" : "Waiting for controller pose";
            GUI.Label(new Rect(x, 36, viewWidth - x - 12, 28), viewState, mutedStyle);
            DrawBaseAndTcp(new Rect(x, 74, viewWidth - x - 8, viewHeight - 82), scale);
        }
        GUI.matrix = oldMatrix;
    }

    void DrawBaseAndTcp(Rect region, float scale)
    {
        var camera = Camera.main;
        if (!camera || !twin.RobotBase) return;
        var robotBase = twin.RobotBase;
        Vector3 origin = robotBase.position;
        GUI.BeginGroup(region);
        DrawBaseAxis(camera, region, scale, origin, robotBase.TransformPoint(Vector3.forward * .09f), "X", new Color(1f, .4f, .35f));
        DrawBaseAxis(camera, region, scale, origin, robotBase.TransformPoint(Vector3.left * .09f), "Y", new Color(.4f, 1f, .45f));
        DrawBaseAxis(camera, region, scale, origin, robotBase.TransformPoint(Vector3.up * .09f), "Z", new Color(.35f, .7f, 1f));
        if (Fresh && tcpKnown && Project(camera, region, scale,
                robotBase.TransformPoint(ArmForwardKinematics.ToUnityLocal(tcpBaseMetres)), out var marker))
        {
            Fill(new Rect(marker.x - 5, marker.y - 5, 10, 10), Panel);
            Fill(new Rect(marker.x - 3, marker.y - 3, 6, 6), Accent);
            GUI.Label(new Rect(marker.x + 7, marker.y - 10, 40, 20), "TCP", smallStyle);
        }
        DrawCartesianMarkers(camera, region, scale, robotBase);
        GUI.EndGroup();
    }

    void DrawBaseAxis(Camera camera, Rect region, float scale, Vector3 start, Vector3 end, string label, Color color,
        bool arrow = false)
    {
        if (!Project(camera, region, scale, start, out var a) || !Project(camera, region, scale, end, out var b)) return;
        var delta = b - a;
        var matrix = GUI.matrix;
        GUIUtility.RotateAroundPivot(Mathf.Atan2(delta.y, delta.x) * Mathf.Rad2Deg, a);
        Fill(new Rect(a.x, a.y - 1, delta.magnitude, 2), color);
        if (arrow && delta.sqrMagnitude > 9)
        {
            var tip = new Vector2(a.x + delta.magnitude, a.y);
            var shaftMatrix = GUI.matrix;
            GUIUtility.RotateAroundPivot(30, tip);
            Fill(new Rect(tip.x - 8, tip.y - 1, 8, 2), color);
            GUI.matrix = shaftMatrix;
            GUIUtility.RotateAroundPivot(-30, tip);
            Fill(new Rect(tip.x - 8, tip.y - 1, 8, 2), color);
        }
        GUI.matrix = matrix;
        GUI.Label(new Rect(b.x + 3, b.y - 10, arrow ? 45 : 18, 20), label, smallStyle);
    }

    static bool Project(Camera camera, Rect region, float scale, Vector3 world, out Vector2 point)
    {
        var pixel = camera.WorldToScreenPoint(world);
        point = new Vector2(pixel.x / scale - region.x, (Screen.height - pixel.y) / scale - region.y);
        return pixel.z > 0;
    }

    void DrawConnection()
    {
        GUILayout.BeginHorizontal();
        if (!connection.HasConnectionThread)
        {
            GUILayout.Label("Host", mutedStyle, GUILayout.Width(29));
            robotIp = GUILayout.TextField(robotIp, GUILayout.MinWidth(80));
            GUILayout.Label("Port", mutedStyle, GUILayout.Width(28));
            port = GUILayout.TextField(port ?? tcpPort.ToString(CultureInfo.InvariantCulture), GUILayout.Width(52));
            if (GUILayout.Button("Connect", GUILayout.Height(24))) Connect();
        }
        else
        {
            GUILayout.Label($"{connection.RosIPAddress}:{connection.RosPort}  Â·  {(Link ? "TCP connected" : "Connecting or link lost")}", smallStyle);
            if (GUILayout.Button("Disconnect", GUILayout.Width(90), GUILayout.Height(24)))
            {
                if (initializing) StopMotion(true);
                connection.Disconnect();
                ResetLocal("Disconnected. The controller holds through its watchdog.");
                statusTiming.Invalidate();
                session = null;
                statusWasFresh = false;
                status = null;
            }
        }
        GUILayout.EndHorizontal();
    }

    void DrawSetup(PwmStatus pwm)
    {
        if (!Fresh)
        {
            GUILayout.Label(Link ? "TCP connected · waiting for ROS arm session" : "TCP disconnected · arm offline", textStyle);
            if (StatusReceiving && status.pwm?.protocol_version != 2)
                GUILayout.Label("Deploy the matching desktop arm controller before enabling.", warningStyle);
            else if (StatusReceiving && !string.IsNullOrEmpty(status.pwm?.owner))
                GUILayout.Label("Another desktop session owns the arm. Stop that session first.", warningStyle);
            return;
        }

        string mode = status.mode == "mock" ? "MOCK" : "REAL";
        bool moving = Owned && pwm?.accepted_us?.Length == 6 && pwm.commanded_us?.Length == 6 &&
            !SamePulses(pwm.accepted_us, pwm.commanded_us);
        string state = Owned ? (moving ? "Arm enabled · moving estimate" : "Arm enabled · holding") :
            status.state == "READY" ? "Arm ready · holding" : status.state == "FAULT" ? "Fault" :
            initializing ? "Activating at supported cradle" : "Arm disabled";
        GUILayout.Label($"ROS online · {mode} · {state}", textStyle);
        var mm = tcpBaseMetres * 1000f;
        GUILayout.Label(tcpKnown ? $"Estimated TCP · X {mm.x:F1}   Y {mm.y:F1}   Z {mm.z:F1} mm" :
            seededFeedback ? "Estimated TCP unavailable · check CAD references" : "Estimated TCP unknown · waiting for valid commanded PWM", mutedStyle);

        if (status.state == "FAULT")
        {
            GUILayout.Label(status.fault_code + ": " + status.fault_reason, warningStyle);
            if (status.Can("reset_fault") && string.IsNullOrEmpty(status.fault_reset_block) && !Waiting)
            {
                if (GUILayout.Button("Reset fault", GUILayout.Height(26)))
                {
                    int ticket = ++generation;
                    pendingUntil = Now + 3;
                    connection.SendServiceMessage<TriggerResponse>("/arm/reset_fault", new TriggerRequest(),
                        response => Complete(ticket, response.success, response.message));
                }
            }
            if (!string.IsNullOrEmpty(status.fault_reset_block))
                GUILayout.Label(status.fault_reset_block, mutedStyle);
        }
        else if (!status.calibration_ready)
            GUILayout.Label("Physical verification required. Run desktop.sh commission on the Pi.", warningStyle);
        else if (initializing || Waiting)
            GUILayout.Label(initializing ? "Keep the cradle supported while the controller initializes." : notice, mutedStyle);
        else if (!Owned && (status.state == "UNKNOWN" || status.state == "POWER_OFF" ||
                            status.state == "PARKED" || status.state == "READY"))
        {
            bool ready = status.state == "READY";
            if (!ready && status.mode == "real")
                confirmed = GUILayout.Toggle(confirmed, "Arm is supported at the verified cradle and the cutoff is accessible.");
            GUI.enabled = HasGrant && (ready ? HasLimits && status.outputs_enabled && status.outputs_known &&
                status.commanded_valid && Valid(pwm.commanded_us, commanded: true) : confirmed || status.mode == "mock");
            if (GUILayout.Button("Enable arm", GUILayout.Height(26))) Enable();
            GUI.enabled = true;
        }
    }

    void DrawServo(int i, PwmStatus pwm, bool compact)
    {
        int baseHeight = compact ? 42 : 55;
        var row = GUILayoutUtility.GetRect(1, baseHeight + (showFeedback ? 21 : 0), GUILayout.ExpandWidth(true));
        Fill(row, Row);
        float min = (float)(pwm != null && HasLimits ? Minimum(i) : ArmTwinPulseView.MinimumPreviewPulse(i));
        float max = (float)(pwm != null && HasLimits ? Maximum(i) : ArmTwinPulseView.MaximumPreviewPulse(i));
        bool known = Fresh && seededFeedback;
        var value = known ? (float)staged[i] : min;
        GUI.Label(new Rect(row.x + 8, row.y + 1, 126, 19), $"CH{i}  {Labels[i]}", smallStyle);
        string number = known ? staged[i].ToString("F1") + " µs" : Fresh ? "Unknown" : "Waiting";
        if (known && i == 5 && !compact)
            number += $"  ·  {ArmTwinPulseView.OpeningForPulse(staged[i], GripperOpenReference, GripperClosedReference):P0} estimated open";
        var label = new Rect(row.x + 136, row.y + 1, compact ? 100 : row.width - 143, 19);
        GUI.Label(label, number, smallStyle);

        var slider = new Rect(row.x + 9, row.y + 21, row.width - 18, 17);
        var track = new Rect(slider.x, slider.y + 7, slider.width, 5);
        Fill(track, new Color(.25f, .32f, .40f));
        track.width *= Mathf.InverseLerp(min, max, value);
        Fill(track, Accent);
        // Editing only stages a local value. A connected session still needs Apply.
        if (known)
        {
            GUI.enabled = Owned && !Calibrating && !Returning && !ReturnPending && !CartesianBusy;
            float edited = GUI.HorizontalSlider(slider, value, min, max, GUIStyle.none, thumbStyle);
            if (edited != value) staged[i] = Math.Max(min, Math.Min(max, edited));
            GUI.enabled = true;
        }
        double reference = pwm?.reference_us?.Length == 6 ? pwm.reference_us[i] : ArmTwinPulseView.CradlePulseUs;
        GUI.Label(compact ? new Rect(row.x + 243, row.y + 1, row.width - 250, 19) :
            new Rect(row.x + 8, row.y + 38, row.width - 16, 17),
            $"{min:0.##}â€“{max:0.##} Âµs   Â·   Cradle {reference:0} Âµs", mutedStyle);

        if (showFeedback)
        {
            var estimate = pwm?.estimated_us;
            string angle = i < 5 && estimate?.Length == 6
                ? $" ({twin.rotaryJoints[i].RelativeDegrees(estimate[i]):+0.0;-0.0;0.0}Â° from cradle)" : "";
            GUI.Label(new Rect(row.x + 8, row.y + baseHeight, row.width - 16, 20),
                $"Accepted {Pulse(pwm?.accepted_us, i)} Â· Commanded {Pulse(pwm?.commanded_us, i)} Â· Estimated {Pulse(estimate, i)}{angle}", mutedStyle);
        }
        GUILayout.Space(3);
    }

    void DrawActions(PwmStatus pwm)
    {
        GUILayout.Space(4);
        bool stagedChanges = false;
        if (target != null)
            for (int i = 0; i < staged.Length; i++) stagedChanges |= staged[i] != target[i];
        GUILayout.BeginHorizontal();
        GUI.enabled = !showCartesian && Owned && !Calibrating && seededFeedback && !Returning && !ReturnPending &&
            !CartesianBusy && !TaughtBusy && stagedChanges && Valid(staged) && pendingTarget == null;
        var old = GUI.backgroundColor;
        GUI.backgroundColor = Accent;
        if (GUILayout.Button("Apply pulses", GUILayout.Height(28)))
        {
            InvalidateCartesian();
            pendingTarget = (double[])staged.Clone();
            notice = "Sending target. Waiting for controller acceptance.";
        }
        GUI.backgroundColor = old;
        GUI.enabled = !showCartesian && Fresh && !Returning && !ReturnPending && !CartesianBusy &&
            status.commanded_valid && Valid(pwm?.commanded_us);
        if (GUILayout.Button("Reset sliders", GUILayout.Height(28)))
            Array.Copy(pwm.commanded_us, staged, staged.Length);
        GUI.enabled = Owned;
        if (GUILayout.Button("Disable & hold", GUILayout.Height(28))) StopMotion(false);
        GUI.enabled = Fresh && pwm != null;
        GUI.backgroundColor = new Color(.91f, .49f, .48f);
        if (GUILayout.Button("Stop & hold", GUILayout.Height(28))) StopMotion(true);
        GUI.backgroundColor = old;
        GUI.enabled = true;
        GUILayout.EndHorizontal();
        DrawCradleReturn(pwm);
        string message = Owned && stagedChanges && !Returning && !ReturnPending ? "Unapplied changes" : notice;
        GUILayout.Label(message, mutedStyle);
        if (showFeedback && !string.IsNullOrEmpty(pwm?.result))
            GUILayout.Label("Controller: " + pwm.result, mutedStyle);
    }

    void DrawJointCalibration(PwmStatus pwm)
    {
        var trial = pwm?.joint_calibration;
        if (!Fresh || trial?.available == null || status.mode != "real") return;
        showCalibration = GUILayout.Toggle(showCalibration || Calibrating, "Individual joint calibration");
        if (!showCalibration) return;
        if (trial.imported?.Length > 0)
            GUILayout.Label("Using configured verified travel for CH " + string.Join(", ", trial.imported), mutedStyle);
        if (trial.ignored?.Length > 0)
            GUILayout.Label("Saved range review does not match the active electrical review for CH " +
                string.Join(", ", trial.ignored), warningStyle);
        if (trial.available.Length == 0)
        {
            GUILayout.Label("No trial channels. Check the deployed electrical review and commissioning with desktop.sh validate real.", mutedStyle);
            return;
        }
        bool controls = Owned && seededFeedback && !Waiting && !Returning && !ReturnPending &&
            !CartesianBusy && !TaughtBusy && pendingTarget == null && calibrationAction == null &&
            trial.settled;
        if (!Calibrating)
        {
            foreach (int channel in trial.available)
                if (GUILayout.Toggle(calibrationChannel == channel, $"CH{channel} {Labels[channel]}", GUI.skin.button))
                    calibrationChannel = channel;
        }
        else
            calibrationChannel = trial.channel;
        if (!Owned || !trial.settled)
            GUILayout.Label(Owned ? "Wait for the controller to settle the last command." :
                "Enable this desktop session before calibrating.", mutedStyle);
        if (calibrationChannel < 0 || Array.IndexOf(trial.available, calibrationChannel) < 0) return;
        int i = calibrationChannel;
        GUILayout.Label($"CH{i} {Labels[i]} · reviewed electrical range {trial.electrical_minimum_us[i]:0.#}–{trial.electrical_maximum_us[i]:0.#} µs");
        if (trial.support_required)
            calibrationClearance = GUILayout.Toggle(calibrationClearance, "Arm supported, joint path clear, cutoff accessible");
        bool wasEnabled = GUI.enabled;
        GUI.enabled = wasEnabled && controls && (!trial.support_required || calibrationClearance);
        if (!Calibrating)
        {
            if (GUILayout.Button("Start individual joint calibration")) calibrationAction = "cal_begin";
        }
        else
        {
            GUILayout.Label($"Commanded CH{i} · {Pulse(pwm.commanded_us, i)}", mutedStyle);
            GUILayout.BeginHorizontal();
            if (GUILayout.Button("−5 µs")) { calibrationStep = -1; calibrationAction = "cal_step"; }
            if (GUILayout.Button("+5 µs")) { calibrationStep = 1; calibrationAction = "cal_step"; }
            GUILayout.EndHorizontal();
            if (GUILayout.Button("Capture tested minimum")) calibrationAction = "cal_min";
            if (GUILayout.Button("Capture tested maximum")) calibrationAction = "cal_max";
            GUILayout.Label($"Captured endpoints · {(trial.minimum_captured ? trial.minimum_us.ToString("0.#") : "—")} / {(trial.maximum_captured ? trial.maximum_us.ToString("0.#") : "—")} µs");
            if (GUILayout.Button(i == 5 ? "Save tested open as cradle" : "Save tested limits"))
                calibrationAction = i == 5 ? "cal_save_open" : "cal_save";
            if (GUILayout.Button("Cancel inside previous limits")) calibrationAction = "cal_cancel";
        }
        GUI.enabled = wasEnabled;
        if (!string.IsNullOrEmpty(pwm.result)) GUILayout.Label(pwm.result, mutedStyle);
    }

    void DrawCradleReturn(PwmStatus pwm)
    {
        if (Returning)
        {
            GUILayout.Label($"Returning to Cradle · {pwm.cradle_return_progress:P0} · step {pwm.cradle_return_step} of {pwm.cradle_return_steps}", textStyle);
            return;
        }
        if (pwm?.cradle_return_state == "reached")
            GUILayout.Label("Cradle Target Reached · commanded pose, no measured feedback", textStyle);
        else if (pwm?.cradle_return_state == "interrupted")
            GUILayout.Label("Cradle return interrupted · arm stopped", warningStyle);

        bool available = Owned && pwm?.cradle_return_supported == true && !ReturnPending && !CartesianBusy &&
            pendingTarget == null && string.IsNullOrEmpty(pwm.cradle_return_block) && Valid(pwm.reference_us);
        if (available && status.mode == "real")
            returnConfirmed = GUILayout.Toggle(returnConfirmed, "I confirmed physical clearance along the entire return path.");
        else if (!ReturnPending)
            returnConfirmed = false;
        GUI.enabled = available && (status.mode == "mock" || returnConfirmed);
        if (GUILayout.Button("Return to Cradle", GUILayout.Height(26)))
        {
            InvalidateCartesian();
            returnQueued = true;
        }
        GUI.enabled = true;
        if (Owned && !ReturnPending && !string.IsNullOrEmpty(pwm?.cradle_return_block))
            GUILayout.Label(pwm.cradle_return_block, mutedStyle);
        else if (Owned && pwm?.cradle_return_supported != true)
            GUILayout.Label("Redeploy the arm controller to use Return to Cradle.", mutedStyle);
    }
}
