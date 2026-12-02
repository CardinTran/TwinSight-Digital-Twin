using System;
using System.Text;
using UnityEngine;
using UnityEngine.Events;
using UnityEngine.EventSystems;
using UnityEngine.UI;
using UnityEngine.XR.Interaction.Toolkit.UI;
using TwinSight.Teleoperation;

public class TeleopWorkspaceView : MonoBehaviour
{
    public enum ViewMode { TwinWithMiniCamera, CameraFocused }
    public ViewMode viewMode;
    public Transform head;
    public Canvas videoCanvas;
    public RectTransform videoImage;
    public Transform twin;
    public QuestArmTeleop controls;
    public Text statusText;
    public Text cameraPlaceholder;
    public WorkspaceCameraFeed cameraFeed;
    public Text cameraStatusText;
    public Text jointStatusText;
    public Text sourceText;
    public float panelDistance = 1.4f;
    Renderer[] twinRenderers = Array.Empty<Renderer>();
    Renderer[] reportedRenderers = Array.Empty<Renderer>();
    ViewMode previousView;
    bool layoutApplied;
    readonly StringBuilder builder = new StringBuilder(1024);

    void Start() { Configure(); CacheRenderers(); }

    // Called both by scene construction and at runtime; it reuses its own named controls.
    public void Configure()
    {
        if (!videoCanvas || !videoImage || !controls) return;
        videoCanvas.renderMode = RenderMode.WorldSpace;
        videoCanvas.worldCamera = head ? head.GetComponent<Camera>() : Camera.main;
        videoCanvas.GetComponent<RectTransform>().sizeDelta = new Vector2(1100, 1800);
        SetUiLayer(videoCanvas.transform);
        var background = videoCanvas.transform.Find("Operator panel background");
        if (!background) background = new GameObject("Operator panel background", typeof(RectTransform), typeof(CanvasRenderer), typeof(Image)).transform;
        background.SetParent(videoCanvas.transform, false);
        background.SetAsFirstSibling(); background.gameObject.layer = 5;
        var backgroundRect = background.GetComponent<RectTransform>();
        backgroundRect.sizeDelta = new Vector2(1100, 1710);
        backgroundRect.anchoredPosition = new Vector2(0, -40);
        background.GetComponent<Image>().color = new Color(0.025f, 0.04f, 0.055f, 0.96f);
        background.GetComponent<Image>().raycastTarget = false;
        if (!videoCanvas.GetComponent<TrackedDeviceGraphicRaycaster>()) videoCanvas.gameObject.AddComponent<TrackedDeviceGraphicRaycaster>();
        var events = UnityEngine.Object.FindAnyObjectByType<EventSystem>();
        if (events)
        {
            foreach (var module in events.GetComponents<BaseInputModule>()) module.enabled = module is XRUIInputModule;
            if (!events.GetComponent<XRUIInputModule>()) events.gameObject.AddComponent<XRUIInputModule>();
        }
        statusText = FindOrCreateText(statusText, "Workspace status", 30, TextAnchor.UpperLeft);
        cameraPlaceholder = FindOrCreateText(cameraPlaceholder, "Camera connection placeholder", 30, TextAnchor.MiddleCenter);
        cameraStatusText = FindOrCreateText(cameraStatusText, "Camera freshness", 23, TextAnchor.MiddleLeft);
        jointStatusText = FindOrCreateText(jointStatusText, "Joint state comparison", 23, TextAnchor.UpperLeft);
        sourceText = FindOrCreateText(sourceText, "Workspace source", 25, TextAnchor.MiddleLeft);
        cameraPlaceholder.text = "CAMERA\nWaiting for a frame";
        cameraStatusText.text = "No video frame received";
        statusText.text = "TWIN SIGHT / TELEOPERATION\nMotion disabled - enable deliberately";
        jointStatusText.text = "Commanded / reported joint angles will appear here";
        sourceText.text = "OFFLINE SIMULATION / no physical hardware";
        CreateButtons();
        var lifecyclePanel = GetComponent<ArmLifecyclePanel>();
        if (!lifecyclePanel) lifecyclePanel = gameObject.AddComponent<ArmLifecyclePanel>();
        lifecyclePanel.Configure(this);
        ApplyLayout();
    }

    public void CreateButtons()
    {
        if (!videoCanvas || !controls) return;
        MakeButton("Enable motion", -400, controls.RequestEnable, new Color(0.1f, 0.32f, 0.24f));
        MakeButton("STOP", -200, controls.OperatorStop, new Color(0.55f, 0.12f, 0.12f));
        MakeButton("Base / arm", 0, controls.ToggleControlMode, new Color(0.16f, 0.22f, 0.29f));
        MakeButton("Recenter", 200, controls.RecenterTarget, new Color(0.16f, 0.22f, 0.29f));
        MakeButton("Camera / twin", 400, ToggleView, new Color(0.16f, 0.22f, 0.29f));
        MakeButton("Offline", -330, () => controls.SelectOutput(QuestArmTeleop.ArmOutput.OfflineSimulation), new Color(.12f,.22f,.28f), "Source ", -790, 300);
        MakeButton("ROS mock", 0, () => controls.SelectOutput(QuestArmTeleop.ArmOutput.RosMock), new Color(.12f,.22f,.28f), "Source ", -790, 300);
        MakeButton("Hardware (gated)", 330, () => controls.SelectOutput(QuestArmTeleop.ArmOutput.RealArm), new Color(.22f,.18f,.14f), "Source ", -790, 300);
    }

    public void ToggleView() { viewMode = viewMode == ViewMode.CameraFocused ? ViewMode.TwinWithMiniCamera : ViewMode.CameraFocused; }

    void LateUpdate()
    {
        if (!controls || !head || !videoCanvas || !videoImage) return;
        if (controls.ConsumeViewToggle()) ToggleView();
        if (!layoutApplied || previousView != viewMode) ApplyLayout();
        bool focused = viewMode == ViewMode.CameraFocused;
        videoCanvas.transform.SetPositionAndRotation(head.TransformPoint(focused ? new Vector3(0, 0, panelDistance) :
            new Vector3(0.46f, -0.08f, panelDistance)), head.rotation);
        videoCanvas.transform.localScale = Vector3.one * (focused ? 0.00095f : 0.00062f);
        SetRenderers(twinRenderers, !focused);
        SetRenderers(reportedRenderers, !focused);
        if (controls.arm && controls.arm.target)
        {
            var targetRenderer = controls.arm.target.GetComponent<Renderer>();
            if (targetRenderer) targetRenderer.enabled = !focused;
        }
        UpdateStatus(); UpdateCameraStatus(); UpdateJointStatus();
        var enableButton = FindDirectButton("Action Enable motion");
        if (enableButton) enableButton.interactable = controls.Lifecycle.Can("enable");
    }

    Button FindDirectButton(string name)
    {
        foreach (Transform child in videoCanvas.transform) if (child.name == name) return child.GetComponent<Button>();
        return null;
    }

    void UpdateStatus()
    {
        var session = controls.Session;
        var feedback = controls.Feedback;
        var input = controls.LastInput;
        builder.Clear();
        builder.Append("TWIN SIGHT / TELEOPERATION\n");
        builder.Append(session == null ? "STARTING" : session.Mode + " / " + session.State).Append('\n');
        builder.Append(controls.Status).Append('\n');
        builder.Append("Tracking  head ").Append(input.headTracked ? "OK" : "LOST").Append(" / left ")
            .Append(input.leftTracked ? "OK" : "LOST").Append(" / right ").Append(input.rightTracked ? "OK" : "LOST").Append('\n');
        if (!input.headTracked) builder.Append("Head: ").Append(controls.HeadTrackingStatus).Append('\n');
        builder.Append("Feedback  ");
        if (feedback == null || !feedback.connected) builder.Append("DISCONNECTED");
        else
        {
            double age = Math.Max(0, Time.realtimeSinceStartupAsDouble - feedback.receivedAt);
            builder.Append(age.ToString("0.00")).Append(" s old");
            if (feedback.faulted) builder.Append(" / FAULT: ").Append(feedback.status);
            else builder.Append(" / ").Append(feedback.status);
        }
        builder.Append('\n').Append("Target: ").Append(controls.TargetStatus);
        if (feedback != null)
            builder.Append("\nBase FLU  forward ").Append(feedback.baseVelocity.x.ToString("0.00"))
                .Append(" / lateral ").Append(feedback.baseVelocity.y.ToString("0.00")).Append(" m/s / yaw ")
                .Append(feedback.baseVelocity.z.ToString("0.00")).Append(" rad/s");
        statusText.text = builder.ToString();
        statusText.color = feedback != null && feedback.faulted ? new Color(1, 0.5f, 0.4f) : Color.white;
        sourceText.text = controls.output == QuestArmTeleop.ArmOutput.OfflineSimulation ? "OFFLINE SIMULATION / reported pose is simulated" :
            controls.output == QuestArmTeleop.ArmOutput.RosMock ? "ROS MOCK / reported pose is simulated" :
            "REAL ROBOT / estimated servo pose, no encoder feedback";
        sourceText.text += "\nCAD/servo/mount unverified | rings: outer bound | dots: sampled poses";
    }

    void UpdateCameraStatus()
    {
        var image = videoImage.GetComponent<RawImage>();
        bool absent = !cameraFeed || double.IsPositiveInfinity(cameraFeed.AgeSeconds);
        image.color = absent ? new Color(0.025f, 0.035f, 0.045f) : Color.white;
        if (!absent && image.texture && image.texture.width > 2 && image.texture.height > 2)
        {
            float width = viewMode == ViewMode.CameraFocused ? 1000 : 800;
            float height = viewMode == ViewMode.CameraFocused ? 560 : 450;
            float aspect = (float)image.texture.width / image.texture.height;
            if (width / height > aspect) width = height * aspect; else height = width / aspect;
            videoImage.sizeDelta = new Vector2(width, height);
        }
        cameraPlaceholder.enabled = absent;
        if (absent) cameraPlaceholder.text = cameraFeed ? cameraFeed.SourceLabel + "\n" + cameraFeed.LastError : "No camera source assigned";
        cameraStatusText.text = cameraFeed ? cameraFeed.SourceLabel + "\n" + cameraFeed.TimingLabel +
            (string.IsNullOrEmpty(cameraFeed.LastError) || absent ? "" : " / " + cameraFeed.LastError) : "Camera unavailable";
        cameraStatusText.color = cameraFeed && cameraFeed.IsFresh ? new Color(0.72f, 0.9f, 0.82f) : new Color(1, 0.67f, 0.3f);
    }

    void UpdateJointStatus()
    {
        if (!controls.arm || controls.arm.joints == null) return;
        builder.Clear(); builder.Append("JOINTS  commanded / reported (degrees)\n");
        var feedback = controls.Feedback;
        var reported = feedback == null ? null : feedback.joints;
        for (int i = 0; i < controls.arm.joints.Length; i++)
        {
            var joint = controls.arm.joints[i];
            float width = joint.maximumRad - joint.minimumRad;
            float fraction = width > 0 ? Mathf.Clamp01((joint.angleRad - joint.minimumRad) / width) : 0;
            int filled = Mathf.RoundToInt(fraction * 10);
            builder.Append(joint.rosName.Replace("_joint", "").Replace('_', ' ')).Append("  [")
                .Append(new string('|', filled)).Append(new string('.', 10 - filled)).Append("]  ")
                .Append((joint.angleRad * Mathf.Rad2Deg).ToString("+0.0;-0.0;0.0")).Append(" / ");
            if (reported != null && i < reported.Length && RobotConfiguration.Finite(reported[i]))
                builder.Append((reported[i] * Mathf.Rad2Deg).ToString("+0.0;-0.0;0.0"));
            else builder.Append("--");
            if (fraction < 0.05f || fraction > 0.95f) builder.Append("  LIMIT");
            builder.Append('\n');
        }
        jointStatusText.text = builder.ToString();
    }

    void CacheRenderers()
    {
        twinRenderers = twin ? twin.GetComponentsInChildren<Renderer>(true) : Array.Empty<Renderer>();
        reportedRenderers = controls && controls.reportedArm ? controls.reportedArm.GetComponentsInChildren<Renderer>(true) : Array.Empty<Renderer>();
    }

    static void SetRenderers(Renderer[] values, bool visible) { foreach (var item in values) if (item) item.enabled = visible; }

    void ApplyLayout()
    {
        bool focused = viewMode == ViewMode.CameraFocused;
        videoImage.sizeDelta = focused ? new Vector2(1000, 560) : new Vector2(800, 450);
        videoImage.anchorMin = videoImage.anchorMax = new Vector2(0.5f, 0.5f); videoImage.anchoredPosition = Vector2.zero;
        Place(statusText, new Vector2(0, focused ? 535 : 480), new Vector2(1000, 320));
        Place(sourceText, new Vector2(0, focused ? 335 : 285), new Vector2(1000, 70));
        Place(cameraStatusText, new Vector2(0, focused ? -335 : -285), new Vector2(1000, 75));
        Place(jointStatusText, new Vector2(0, focused ? -515 : -465), new Vector2(1000, 245));
        Place(cameraPlaceholder, Vector2.zero, new Vector2(760, 150));
        previousView = viewMode; layoutApplied = true;
    }

    static void Place(Text text, Vector2 position, Vector2 size)
    {
        if (!text) return;
        text.rectTransform.anchorMin = text.rectTransform.anchorMax = new Vector2(0.5f, 0.5f);
        text.rectTransform.anchoredPosition = position; text.rectTransform.sizeDelta = size;
    }

    Text FindOrCreateText(Text existing, string name, int size, TextAnchor alignment)
    {
        if (!existing)
        {
            var child = videoCanvas.transform.Find(name);
            if (!child) child = new GameObject(name, typeof(RectTransform), typeof(CanvasRenderer), typeof(Text)).transform;
            child.SetParent(videoCanvas.transform, false); existing = child.GetComponent<Text>();
        }
        existing.font = Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");
        existing.fontSize = size; existing.alignment = alignment; existing.color = Color.white;
        existing.raycastTarget = false; existing.gameObject.layer = 5;
        return existing;
    }

    void MakeButton(string name, float x, UnityAction action, Color color, string prefix="Action ", float y=-680, float width=190)
    {
        Transform child = null;
        for (int i=0;i<videoCanvas.transform.childCount;i++)
            if (videoCanvas.transform.GetChild(i).name == prefix + name) { child=videoCanvas.transform.GetChild(i); break; }
        if (!child) child = new GameObject(prefix + name, typeof(RectTransform), typeof(CanvasRenderer), typeof(Image), typeof(Button)).transform;
        child.SetParent(videoCanvas.transform, false); child.gameObject.layer = 5;
        var rect = child.GetComponent<RectTransform>();
        rect.anchorMin = rect.anchorMax = new Vector2(0.5f, 0.5f); rect.anchoredPosition = new Vector2(x, y); rect.sizeDelta = new Vector2(width, 68);
        child.GetComponent<Image>().color = color;
        var button = child.GetComponent<Button>(); button.targetGraphic = child.GetComponent<Image>();
        if (Application.isPlaying) { button.onClick.RemoveAllListeners(); button.onClick.AddListener(action); }
        var label = child.Find("Label");
        if (!label) label = new GameObject("Label", typeof(RectTransform), typeof(CanvasRenderer), typeof(Text)).transform;
        label.SetParent(child, false); label.gameObject.layer = 5;
        var text = label.GetComponent<Text>(); text.font = Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf"); text.fontSize = 23;
        text.alignment = TextAnchor.MiddleCenter; text.color = Color.white; text.text = name; text.raycastTarget = false;
        text.rectTransform.sizeDelta = rect.sizeDelta;
    }

    static void SetUiLayer(Transform root) { foreach (var child in root.GetComponentsInChildren<Transform>(true)) child.gameObject.layer = 5; }
    void OnDisable() { SetRenderers(twinRenderers, true); SetRenderers(reportedRenderers, true); }
}
