using System;
using System.Globalization;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Std;
using RosMessageTypes.BuiltinInterfaces;
using TwinSight.Teleoperation;

public sealed class ArmIntegrationDesktop : MonoBehaviour
{
    [Serializable] public class PwmStatus
    {
        public string owner, result;
        public double[] minimum_us, maximum_us, accepted_us, commanded_us, estimated_us;
    }
    [Serializable] public class ArmStatus : LifecycleSnapshot
    {
        public string controller_epoch;
        public bool calibration_ready;
        public PwmStatus pwm;
    }
    [Serializable] class PwmPacket
    {
        public string action, epoch, session;
        public int sec;
        public uint nanosec;
        public double[] pulse_us;
    }

    public ROSConnection connection;
    public ArmTwinPulseView twin;
    public string robotIp = "192.168.149.1";
    public int tcpPort = 10000;

    static readonly string[] Labels = { "Base", "Shoulder", "Elbow", "Wrist pitch", "Wrist roll", "Gripper" };
    static readonly double[] Low = { 1000, 1000, 1500, 1500, 1000, 1000 };
    static readonly double[] High = { 2000, 1500, 2000, 2000, 2000, 1500 };
    readonly double[] staged = { 1500, 1500, 1500, 1500, 1500, 1500 };
    double[] target;
    ArmStatus status;
    double receivedAt, pendingUntil, nextSend, lifecycleUntil;
    string session, port, notice = "Connect to inspect controller status.";
    bool confirmed, initializing, hasPoseFeedback;
    int generation;
    Vector2 scroll;

    double Now => Time.realtimeSinceStartupAsDouble;
    bool Link => connection.HasConnectionThread && !connection.HasConnectionError;
    bool Fresh => Link && status != null && Now - receivedAt < .6 &&
        RosCoordinates.UtcNow - status.stamp_sec >= -.05 && RosCoordinates.UtcNow - status.stamp_sec < .6;
    bool Owned => Fresh && status.motion_enabled && session != null && status.pwm?.owner == session;
    bool Waiting => pendingUntil > 0;

    void Start()
    {
        port = tcpPort.ToString(CultureInfo.InvariantCulture);
        connection.Subscribe<StringMsg>("/arm/lifecycle", ReceiveStatus);
        connection.RegisterPublisher<StringMsg>("/arm/pwm_commands", queue_size: 1, latch: false);
        connection.RegisterPublisher<StringMsg>("/arm/heartbeat", queue_size: 1, latch: false);
        connection.RegisterRosService<SetBoolRequest, SetBoolResponse>("/arm/confirm_parked");
        connection.RegisterRosService<TriggerRequest, TriggerResponse>("/arm/initialize");
        connection.RegisterRosService<SetBoolRequest, SetBoolResponse>("/arm/enable");
        connection.RegisterRosService<TriggerRequest, TriggerResponse>("/arm/stop");
    }

    void ReceiveStatus(StringMsg message)
    {
        try
        {
            var value = JsonUtility.FromJson<ArmStatus>(message.data);
            if (value == null || value.schema_version != 1 || string.IsNullOrEmpty(value.controller_epoch)) return;
            double age = RosCoordinates.UtcNow - value.stamp_sec;
            if (!RobotConfiguration.Finite(age) || age < -.05 || age >= .6)
            {
                notice = $"Arm status clock age {age * 1000:F0} ms. Synchronize Windows and Pi UTC.";
                return;
            }
            if (status != null && status.controller_epoch == value.controller_epoch && value.stamp_sec <= status.stamp_sec) return;
            if (status != null && status.controller_epoch != value.controller_epoch) ResetLocal("Controller restarted. Explicit enable is required.");
            status = value;
            receivedAt = Now;
            if (value.pwm != null && value.position_valid)
            {
                var pose = value.pwm.estimated_us?.Length == 6 ? value.pwm.estimated_us : value.pwm.commanded_us;
                if (pose?.Length == 6)
                {
                    twin.Show(pose);
                    hasPoseFeedback = true;
                }
            }
            if (session != null && target == null && Owned && Valid(value.pwm.commanded_us))
            {
                target = (double[])value.pwm.commanded_us.Clone();
                Array.Copy(target, staged, 6);
                pendingUntil = 0;
                notice = "Desktop session enabled. Edit requested pulses, then Apply.";
            }
            if (target != null && !Owned) ResetLocal("Desktop session ended. Inspect lifecycle and fault.");
            if (initializing && (value.state == "READY" || value.state == "FAULT")) initializing = false;
        }
        catch (ArgumentException ex) { notice = "Malformed arm status: " + ex.Message; }
    }

    void Update()
    {
        if ((session != null || initializing) && !Fresh)
        {
            ResetLocal("Connection or arm status lost. Robot watchdog holds prior PWM.");
            return;
        }
        if (Waiting && Now >= pendingUntil)
            ResetLocal("No acknowledgement. Check controller status and clocks.");
        if (initializing && Now >= lifecycleUntil)
            StopMotion(true);
        if (!Fresh || Now < nextSend) return;
        nextSend = Now - nextSend >= .05 ? Now + .05 : nextSend + .05;
        if (initializing)
            connection.Publish("/arm/heartbeat", new StringMsg(RosCoordinates.UtcNow.ToString("R", CultureInfo.InvariantCulture)));
        if (Owned && target != null)
        {
            if (Valid(target)) Send("target", target);
            else StopMotion(true);
        }
    }

    bool HasLimits => status?.pwm?.minimum_us?.Length == 6 && status.pwm.maximum_us?.Length == 6;
    double Minimum(int i) => HasLimits ? Math.Max(Low[i], status.pwm.minimum_us[i]) : Low[i];
    double Maximum(int i) => HasLimits ? Math.Min(High[i], status.pwm.maximum_us[i]) : High[i];

    bool Valid(double[] values)
    {
        if (!HasLimits || values == null || values.Length != 6) return false;
        for (int i = 0; i < 6; i++)
            if (!RobotConfiguration.Finite(values[i]) || values[i] < Minimum(i) || values[i] > Maximum(i)) return false;
        return true;
    }

    void Send(string action, double[] pulses = null)
    {
        var stamp = new TimeMsg();
        RosCommandMessages.Stamp(stamp, RosCoordinates.UtcNow);
        var packet = new PwmPacket { action = action, epoch = status.controller_epoch, session = session,
            sec = (int)stamp.sec, nanosec = stamp.nanosec, pulse_us = pulses };
        connection.Publish("/arm/pwm_commands", new StringMsg(JsonUtility.ToJson(packet)));
    }

    void Enable()
    {
        session = Guid.NewGuid().ToString("N");
        target = null;
        pendingUntil = Now + 1;
        notice = "Waiting for controller to assign desktop ownership.";
        Send("enable");
    }

    void ConfirmPark()
    {
        int ticket = ++generation;
        pendingUntil = Now + 3;
        connection.SendServiceMessage<SetBoolResponse>("/arm/confirm_parked", new SetBoolRequest(true),
            response => Complete(ticket, response.success, response.message));
    }

    void Initialize()
    {
        int ticket = ++generation;
        initializing = true;
        lifecycleUntil = Now + 45;
        pendingUntil = Now + 3;
        connection.SendServiceMessage<TriggerResponse>("/arm/initialize", new TriggerRequest(), response =>
        {
            if (ticket != generation) return;
            if (!response.success) initializing = false;
            Complete(ticket, response.success, response.message);
        });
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
        session = null;
        target = null;
        initializing = false;
        pendingUntil = 0;
        confirmed = false;
        notice = reason;
    }

    void StopMotion(bool urgent)
    {
        bool mayBeMoving = session != null || initializing || (Fresh && status.motion_enabled);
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
        if (!focused && connection && (session != null || initializing)) StopMotion(true);
    }

    void OnDisable()
    {
        if (connection && (session != null || initializing)) StopMotion(true);
    }

    void OnApplicationPause(bool paused)
    {
        if (paused && connection && (session != null || initializing)) StopMotion(true);
    }

    void Connect()
    {
        if (string.IsNullOrWhiteSpace(robotIp) || !int.TryParse(port, out int parsed) || parsed < 1 || parsed > 65535)
        { notice = "Enter a host and a TCP port from 1 to 65535."; return; }
        ResetLocal("Connecting. Waiting for arm status.");
        status = null;
        connection.Connect(robotIp.Trim(), parsed);
    }

    static string Pulse(double[] values, int i) => values?.Length == 6 ? values[i].ToString("F1") : "—";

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
        if (!connection) return;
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
        DrawSetup(pwm);

        GUILayout.Space(4);
        GUILayout.BeginHorizontal();
        GUILayout.Label("Servo pulse controls  ·  µs", textStyle);
        showFeedback = GUILayout.Toggle(showFeedback, "Show feedback", GUILayout.Width(112));
        GUILayout.EndHorizontal();
        GUILayout.Label(Owned ? "Stage a change, then select Apply pulses." :
            "Preview only. The sliders send no commands until enabled and applied.", mutedStyle);

        scroll = GUILayout.BeginScrollView(scroll, GUIStyle.none, GUI.skin.verticalScrollbar);
        for (int i = 0; i < Labels.Length; i++) DrawServo(i, pwm);
        GUILayout.EndScrollView();

        DrawActions(pwm);
        GUILayout.EndArea();

        if (showTwin)
        {
            float x = viewWidth * .55f + 16;
            GUI.Label(new Rect(x, 12, viewWidth - x - 12, 24), "Estimated arm", textStyle);
            string viewState = pwm?.estimated_us?.Length == 6 || pwm?.commanded_us?.Length == 6
                ? "Based on controller feedback"
                : hasPoseFeedback ? "Last reported pose · no fresh feedback" : "CAD reference pose";
            GUI.Label(new Rect(x, 36, viewWidth - x - 12, 28), viewState, mutedStyle);
        }
        GUI.matrix = oldMatrix;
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
            GUILayout.Label($"{connection.RosIPAddress}:{connection.RosPort}  ·  {(Link ? "TCP connected" : "Connecting or link lost")}", smallStyle);
            if (GUILayout.Button("Disconnect", GUILayout.Width(90), GUILayout.Height(24)))
            {
                if (session != null || initializing) StopMotion(true);
                connection.Disconnect();
                ResetLocal("Disconnected. The controller holds through its watchdog.");
                status = null;
            }
        }
        GUILayout.EndHorizontal();
    }

    void DrawSetup(PwmStatus pwm)
    {
        string mode = Fresh ? (status.mode == "mock" ? "Mock hardware" : status.mode == "real" ? "Physical hardware" : status.mode) : "Arm offline";
        string state = Fresh ? status.state : "No fresh status";
        GUILayout.Label($"{mode}  ·  {state}", textStyle);

        if (!Fresh)
            GUILayout.Label(Link ? "Waiting for arm status from ROS." : "Enter the ROS endpoint above to connect.", mutedStyle);
        else if (!string.IsNullOrEmpty(status.fault_reason))
            GUILayout.Label(status.fault_reason, warningStyle);
        else if (pwm == null)
            GUILayout.Label("Restart the arm controller with desktop_pwm:=true to enable this panel.", warningStyle);
        else if (!status.calibration_ready)
            GUILayout.Label("Physical commissioning is required before activation.", warningStyle);
        else if (!string.IsNullOrEmpty(pwm.owner) && pwm.owner != session)
            GUILayout.Label("Another desktop session controls the arm.", warningStyle);
        else if (Waiting || initializing)
            GUILayout.Label(initializing ? "Initializing. Wait for the arm to reach HOME." : notice, mutedStyle);
        else if (status.state == "UNKNOWN" || status.state == "POWER_OFF" || status.state == "PARKED")
        {
            if (status.mode == "mock")
                GUILayout.Label("Mock startup uses a simulated PARK pose.", mutedStyle);
            else
                confirmed = GUILayout.Toggle(confirmed, "Arm is supported at PARK and the path to HOME is clear.");
            GUI.enabled = confirmed || status.mode == "mock";
            if (status.state == "PARKED")
            {
                if (GUILayout.Button("Initialize arm", GUILayout.Height(26))) Initialize();
            }
            else if (GUILayout.Button("Confirm supported PARK", GUILayout.Height(26))) ConfirmPark();
            GUI.enabled = true;
        }
        else if (status.state == "READY")
        {
            GUI.enabled = HasLimits && status.outputs_enabled && status.outputs_known &&
                status.commanded_valid && Valid(pwm.commanded_us);
            if (GUILayout.Button("Enable desktop control", GUILayout.Height(26))) Enable();
            GUI.enabled = true;
        }
    }

    void DrawServo(int i, PwmStatus pwm)
    {
        var row = GUILayoutUtility.GetRect(1, showFeedback ? 61 : 43, GUILayout.ExpandWidth(true));
        Fill(row, Row);
        float min = (float)(pwm != null && HasLimits ? Minimum(i) : Low[i]);
        float max = (float)(pwm != null && HasLimits ? Maximum(i) : High[i]);
        var value = (float)staged[i];
        GUI.Label(new Rect(row.x + 8, row.y + 1, 115, 19), Labels[i], smallStyle);
        string number = staged[i].ToString("F1") + " µs";
        if (i == 5) number += $"  ·  {ArmTwinPulseView.OpeningForPulse(staged[i]):P0} open";
        var label = new Rect(row.x + 121, row.y + 1, row.width - 128, 19);
        GUI.Label(label, number, smallStyle);

        var slider = new Rect(row.x + 9, row.y + 21, row.width - 18, 17);
        var track = new Rect(slider.x, slider.y + 7, slider.width, 5);
        Fill(track, new Color(.25f, .32f, .40f));
        track.width *= Mathf.InverseLerp(min, max, value);
        Fill(track, Accent);
        // Editing only stages a local value. A connected session still needs Apply.
        float edited = GUI.HorizontalSlider(slider, value, min, max, GUIStyle.none, thumbStyle);
        if (edited != value) staged[i] = Math.Max(min, Math.Min(max, edited));

        if (showFeedback)
            GUI.Label(new Rect(row.x + 8, row.y + 42, row.width - 16, 19),
                $"Accepted {Pulse(pwm?.accepted_us, i)}   ·   Commanded {Pulse(pwm?.commanded_us, i)}   ·   Estimated {Pulse(pwm?.estimated_us, i)}", mutedStyle);
        GUILayout.Space(3);
    }

    void DrawActions(PwmStatus pwm)
    {
        GUILayout.Space(4);
        bool stagedChanges = false;
        if (target != null)
            for (int i = 0; i < staged.Length; i++) stagedChanges |= staged[i] != target[i];
        GUILayout.BeginHorizontal();
        GUI.enabled = Owned && stagedChanges && Valid(staged);
        var old = GUI.backgroundColor;
        GUI.backgroundColor = Accent;
        if (GUILayout.Button("Apply pulses", GUILayout.Height(28)))
        {
            target = (double[])staged.Clone();
            notice = "Target sent. Use Show feedback to check controller values.";
        }
        GUI.backgroundColor = old;
        GUI.enabled = Owned;
        if (GUILayout.Button("Disable & hold", GUILayout.Height(28))) StopMotion(false);
        GUI.enabled = Fresh && pwm != null;
        GUI.backgroundColor = new Color(.91f, .49f, .48f);
        if (GUILayout.Button("Stop & hold", GUILayout.Height(28))) StopMotion(true);
        GUI.backgroundColor = old;
        GUI.enabled = true;
        GUILayout.EndHorizontal();
        string message = Owned && stagedChanges ? "Unapplied changes" : notice;
        GUILayout.Label(message, mutedStyle);
        if (showFeedback && !string.IsNullOrEmpty(pwm?.result))
            GUILayout.Label("Controller: " + pwm.result, mutedStyle);
    }
}
