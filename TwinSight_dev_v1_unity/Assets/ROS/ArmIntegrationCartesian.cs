using System;
using System.Globalization;
using UnityEngine;
using UnityEngine.Rendering;
using TwinSight.Teleoperation;

public sealed partial class ArmIntegrationDesktop
{
    [Serializable] public class CartesianStatus
    {
        public bool supported, ready, execution_allowed;
        public long sequence;
        public float progress, residual_m, max_displacement_m;
        public string state, token, reason, config_error, geometry_sha256;
        public double[] seed_us, pulse_us, effective_us;
        public float[] predicted_m;
    }

    // Direction order matches the panel and uses the robot's forward-left-up frame.
    public static Vector3 JogDirection(int index)
    {
        Vector3 axis = index < 2 ? Vector3.right : index < 4 ? Vector3.up : Vector3.forward;
        return index % 2 == 0 ? axis : -axis;
    }

    static readonly string[] JogLabels = { "Forward", "Backward", "Left", "Right", "Raise", "Lower" };
    static readonly int[] JogSteps = { 1, 5, 10 };
    readonly string[] absoluteFields = { "", "", "" };
    bool showCartesian, absoluteMode, cartesianClearance;
    int jogStep = 1;
    ArmCartesianTarget cartesianDraft;
    string cartesianQueue, cartesianNotice;
    long cartesianReply, cartesianCompleted;
    double cartesianReplyDeadline;
    CartesianStatus cartesianPreview;
    ArmTwinPulseView ghost;
    Material ghostMaterial;

    CartesianStatus Cartesian => Fresh ? status.pwm?.cartesian : null;
    bool CartesianBusy => Cartesian?.state == "moving" || cartesianQueue != null || cartesianReply != 0;
    bool CartesianReady => Owned && tcpKnown && Cartesian?.ready == true && !Returning && !ReturnPending && pendingTarget == null;
    bool DraftCurrent => cartesianDraft != null && Fresh && tcpKnown && SamePulses(cartesianDraft.Seed, status.pwm?.commanded_us);
    bool CanExecuteCartesian => CartesianReady && DraftCurrent && cartesianPreview != null &&
        Cartesian?.state == "preview" && cartesianPreview.token == Cartesian.token && cartesianPreview.execution_allowed &&
        (status.mode == "mock" || cartesianClearance);

    void ClearCartesianPreview()
    {
        cartesianPreview = null;
        cartesianClearance = false;
        if (ghost) ghost.gameObject.SetActive(false);
    }

    void InvalidateCartesian(string reason = null)
    {
        cartesianDraft = null;
        cartesianQueue = null;
        cartesianReply = 0;
        ClearCartesianPreview();
        cartesianNotice = reason;
    }

    void UpdateCartesianFeedback()
    {
        var report = Cartesian;
        if (report?.state == "reached" && Owned && seededFeedback && report.sequence != cartesianCompleted)
        {
            cartesianCompleted = report.sequence;
            target = (double[])status.pwm.commanded_us.Clone();
            Array.Copy(target, staged, staged.Length);
            InvalidateCartesian("Cartesian target reached by the commanded setpoint.");
        }
        if (cartesianReply != 0 && Now >= cartesianReplyDeadline)
            InvalidateCartesian("No Cartesian acknowledgement. Check controller status and preview again.");
        if (cartesianReply != 0 && report?.sequence == cartesianReply)
        {
            cartesianReply = 0;
            if (report.state == "preview" && DraftCurrent && SamePulses(report.seed_us, cartesianDraft.Seed))
            {
                if (TryShowGhost(report))
                {
                    cartesianPreview = report;
                    cartesianNotice = string.IsNullOrEmpty(report.reason) ? "Solution ready for review." : report.reason;
                }
                else
                    InvalidateCartesian("Pi and Unity FK disagree, or the ghost material is unavailable.");
            }
            else if (report.state == "rejected")
                cartesianNotice = report.reason;
        }
        if (cartesianDraft != null && !DraftCurrent)
            InvalidateCartesian(report?.state == "moving" ? null : "Commanded pose changed. Draft cleared.");
        else if (cartesianPreview != null && (report?.state != "preview" || report.token != cartesianPreview.token))
        {
            ClearCartesianPreview();
            cartesianNotice = report?.reason ?? "Preview is no longer current.";
        }
    }

    bool SendQueuedCartesian()
    {
        if (cartesianQueue == null) return false;
        string action = cartesianQueue;
        cartesianQueue = null;
        bool execute = action == "cartesian_execute";
        if ((execute ? CanExecuteCartesian : CartesianReady && DraftCurrent) &&
            Send(action, draft: execute ? null : cartesianDraft, previewToken: cartesianPreview?.token))
        {
            cartesianReply = sequence;
            cartesianReplyDeadline = Now + 2;
            if (execute) ClearCartesianPreview();
        }
        else
            InvalidateCartesian("Cartesian request is no longer valid. Preview again.");
        return true;
    }

    bool TryShowGhost(CartesianStatus report)
    {
        if (report.predicted_m?.Length != 3 || !Valid(report.pulse_us) ||
            !forwardKinematics.TryEvaluatePwm(report.effective_us, out var estimate) ||
            Vector3.Distance(estimate, new Vector3(report.predicted_m[0], report.predicted_m[1], report.predicted_m[2])) > .0001f)
            return false;
        if (!ghost)
        {
            var shader = Shader.Find("Universal Render Pipeline/Unlit");
            if (!shader) return false;
            ghostMaterial = new Material(shader) { color = new Color(.1f, .85f, 1f, .38f), renderQueue = 3000 };
            ghostMaterial.SetOverrideTag("RenderType", "Transparent");
            ghostMaterial.SetFloat("_Surface", 1);
            ghostMaterial.SetFloat("_SrcBlend", (float)BlendMode.SrcAlpha);
            ghostMaterial.SetFloat("_DstBlend", (float)BlendMode.OneMinusSrcAlpha);
            ghostMaterial.SetFloat("_ZWrite", 0);
            ghostMaterial.EnableKeyword("_SURFACE_TYPE_TRANSPARENT");
            ghost = Instantiate(twin, twin.transform.parent, false);
            ghost.name = "Cartesian preview ghost";
            foreach (var script in ghost.GetComponentsInChildren<MonoBehaviour>(true))
                if (script != ghost) script.enabled = false;
            foreach (var collider in ghost.GetComponentsInChildren<Collider>(true)) collider.enabled = false;
            foreach (var renderer in ghost.GetComponentsInChildren<MeshRenderer>(true))
            {
                var materials = renderer.sharedMaterials;
                for (int i = 0; i < materials.Length; i++) materials[i] = ghostMaterial;
                renderer.sharedMaterials = materials;
                renderer.shadowCastingMode = ShadowCastingMode.Off;
            }
        }
        ghost.Show(report.effective_us, GripperOpenReference, GripperClosedReference);
        ghost.gameObject.SetActive(true);
        return true;
    }

    void DrawCartesian()
    {
        var report = Cartesian;
        GUILayout.Label("Point-to-point XYZ · wrist and gripper held", textStyle);
        if (report?.state == "moving")
        {
            GUILayout.Label($"Executing Cartesian move · {report.progress:P0}", textStyle);
            return;
        }
        if (!CartesianReady)
            GUILayout.Label(!string.IsNullOrEmpty(report?.config_error) ? report.config_error :
                report?.supported == true ? "Enable the arm and wait for valid, settled feedback." :
                "Waiting for a controller with Cartesian support.", warningStyle);
        GUI.enabled = CartesianReady && !CartesianBusy;
        int mode = GUILayout.Toolbar(absoluteMode ? 1 : 0, new[] { "Relative jog", "Absolute XYZ" });
        if ((mode == 1) != absoluteMode)
        {
            absoluteMode = mode == 1;
            InvalidateCartesian();
        }
        if (absoluteMode)
        {
            for (int i = 0; i < 3; i++)
            {
                GUILayout.BeginHorizontal();
                GUILayout.Label($"{(char)('X' + i)} (mm)", GUILayout.Width(64));
                string edited = GUILayout.TextField(absoluteFields[i], 16);
                GUILayout.EndHorizontal();
                if (edited != absoluteFields[i])
                {
                    absoluteFields[i] = edited;
                    InvalidateCartesian();
                    if (TryAbsolute(out var goal))
                    {
                        cartesianDraft = new ArmCartesianTarget(status.pwm.commanded_us, tcpBaseMetres);
                        cartesianDraft.SetAbsolute(goal);
                    }
                }
            }
        }
        else
        {
            jogStep = GUILayout.Toolbar(jogStep, new[] { "1 mm", "5 mm", "10 mm" });
            for (int i = 0; i < JogLabels.Length; i += 2)
            {
                GUILayout.BeginHorizontal();
                for (int j = i; j < i + 2; j++)
                    if (GUILayout.Button(JogLabels[j]))
                    {
                        cartesianDraft ??= new ArmCartesianTarget(status.pwm.commanded_us, tcpBaseMetres);
                        cartesianDraft.SetRelative(cartesianDraft.DisplacementMetres + JogDirection(j)*(JogSteps[jogStep]/1000f));
                        ClearCartesianPreview();
                        cartesianNotice = null;
                    }
                GUILayout.EndHorizontal();
            }
        }
        if (cartesianDraft != null)
        {
            GUILayout.Label("Displacement " + CartesianMm(cartesianDraft.DisplacementMetres), mutedStyle);
            GUILayout.Label("Absolute target " + CartesianMm(cartesianDraft.TargetMetres), mutedStyle);
        }
        else if (absoluteMode && TryAbsolute(out var entered))
            GUILayout.Label("Absolute target " + CartesianMm(entered), mutedStyle);
        GUILayout.BeginHorizontal();
        if (GUILayout.Button("Clear Target"))
        {
            InvalidateCartesian();
            Array.Clear(absoluteFields, 0, absoluteFields.Length);
        }
        var displacement = cartesianDraft?.DisplacementMetres.magnitude ??
            (absoluteMode && TryAbsolute(out var goalValue) && tcpKnown ? (goalValue - tcpBaseMetres).magnitude : 0);
        bool withinLimit = report != null && displacement > 0 && displacement <= report.max_displacement_m + 1e-7f;
        GUI.enabled = GUI.enabled && withinLimit;
        if (GUILayout.Button("Preview Target"))
        {
            if (cartesianDraft == null && TryAbsolute(out var goal))
            {
                cartesianDraft = new ArmCartesianTarget(status.pwm.commanded_us, tcpBaseMetres);
                cartesianDraft.SetAbsolute(goal);
            }
            ClearCartesianPreview();
            cartesianQueue = "cartesian_preview";
            cartesianNotice = "Waiting for the Pi to solve the target.";
        }
        GUILayout.EndHorizontal();
        GUI.enabled = true;
        if (displacement > 0 && !withinLimit && report != null)
            GUILayout.Label($"Jog limit {report.max_displacement_m*1000:g} mm per move.", warningStyle);
        if (!string.IsNullOrEmpty(cartesianNotice)) GUILayout.Label(cartesianNotice, mutedStyle);
        if (cartesianPreview == null) return;
        var preview = cartesianPreview;
        GUILayout.Label("Predicted TCP " + CartesianMm(new Vector3(preview.predicted_m[0], preview.predicted_m[1], preview.predicted_m[2])) +
            $" · error {preview.residual_m*1000:F1} mm", textStyle);
        GUILayout.Label($"Proposed PWM (µs)  {string.Join("  ", Array.ConvertAll(preview.pulse_us, p => p.ToString("F1")))}", mutedStyle);
        for (int i = 0; i < 5; i++)
            GUILayout.Label($"{Labels[i]}: {twin.rotaryJoints[i].RelativeDegrees(preview.effective_us[i]):F1}° vs CAD cradle", mutedStyle);
        if (status.mode == "real")
        {
            if (GUILayout.Button("Copy geometry fingerprint")) GUIUtility.systemCopyBuffer = preview.geometry_sha256;
            if (preview.execution_allowed)
                cartesianClearance = GUILayout.Toggle(cartesianClearance, "I checked clearance along the joint move.");
        }
        GUI.enabled = CanExecuteCartesian && !CartesianBusy;
        if (GUILayout.Button("Execute Movement")) cartesianQueue = "cartesian_execute";
        GUI.enabled = true;
    }

    bool TryAbsolute(out Vector3 targetMetres)
    {
        targetMetres = default;
        for (int i = 0; i < 3; i++)
        {
            if (!float.TryParse(absoluteFields[i], NumberStyles.Float, CultureInfo.InvariantCulture, out float value) ||
                !RobotConfiguration.Finite(value)) return false;
            targetMetres[i] = value / 1000f;
        }
        return true;
    }

    static string CartesianMm(Vector3 value) => $"X {value.x*1000:F1}  Y {value.y*1000:F1}  Z {value.z*1000:F1} mm";

    void DrawCartesianMarkers(Camera camera, Rect region, float scale, Transform robotBase)
    {
        if (!DraftCurrent) return;
        Vector3 ToWorld(Vector3 point) => robotBase.TransformPoint(ArmForwardKinematics.ToUnityLocal(point));
        Vector3 goal = ToWorld(cartesianDraft.TargetMetres);
        DrawBaseAxis(camera, region, scale, ToWorld(cartesianDraft.ReferenceMetres), goal, "Goal", Color.yellow, true);
        if (cartesianPreview != null && ghost && Project(camera, region, scale, ghost.toolTip.position, out var point))
        {
            Fill(new Rect(point.x - 3, point.y - 3, 6, 6), Color.cyan);
            GUI.Label(new Rect(point.x + 5, point.y - 16, 85, 20), "Predicted TCP", smallStyle);
        }
    }
}
