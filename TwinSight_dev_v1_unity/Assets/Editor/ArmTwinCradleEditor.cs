using System.Linq;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

[CustomEditor(typeof(ArmTwinPulseView))]
public sealed class ArmTwinCradleEditor : Editor
{
    int previewChannel;
    float previewPulse = ArmTwinPulseView.CradlePulseUs;
    string result;

    public override void OnInspectorGUI()
    {
        DrawDefaultInspector();
        var twin = (ArmTwinPulseView)target;
        EditorGUILayout.HelpBox("Visual only. In Prefab Mode, adjust the joint pivots to match the supported physical cradle, capture, then save the prefab. Preview changes are undoable. Reset to cradle before saving a previewed pose.", MessageType.Info);
        using (new EditorGUI.DisabledScope(EditorApplication.isPlayingOrWillChangePlaymode || EditorUtility.IsPersistent(twin)))
        {
            if (GUILayout.Button("Validate joint references"))
                result = twin.ValidateReferences(out var problem) ? "Joint hierarchy and axes are valid." : problem;
            if (GUILayout.Button("Capture current pose as visual cradle"))
                Apply(twin, true, ArmTwinPulseView.CradlePulses());
            if (GUILayout.Button("Preview / reset to visual cradle (1500 µs)"))
                Apply(twin, false, ArmTwinPulseView.CradlePulses());
            int channel = EditorGUILayout.Popup("Preview channel", previewChannel,
                new[] { "CH0 Base", "CH1 Shoulder", "CH2 Elbow", "CH3 Wrist pitch", "CH4 Wrist roll", "CH5 Gripper" });
            if (channel != previewChannel) previewPulse = ArmTwinPulseView.CradlePulseUs;
            previewChannel = channel;
            previewPulse = EditorGUILayout.Slider("Preview pulse (µs)", previewPulse,
                ArmTwinPulseView.MinimumPreviewPulse(channel), ArmTwinPulseView.MaximumPreviewPulse(channel));
            if (GUILayout.Button("Preview selected channel"))
            {
                var pulses = ArmTwinPulseView.CradlePulses();
                pulses[channel] = previewPulse;
                Apply(twin, false, pulses);
            }
        }
        if (!string.IsNullOrEmpty(result)) EditorGUILayout.LabelField(result, EditorStyles.wordWrappedLabel);
    }

    void Apply(ArmTwinPulseView twin, bool capture, double[] pulses)
    {
        if (!twin.ValidateReferences(out result)) return;
        if (capture)
        {
            Undo.RecordObject(twin, "Capture visual cradle");
            foreach (var joint in twin.rotaryJoints)
                joint.cradleLocalRotation = joint.pivot.localRotation *
                    Quaternion.AngleAxis(-joint.angularOffsetDegrees, joint.localAxis.normalized);
            twin.drivenCradle = twin.drivenFinger.localRotation;
            twin.followerCradle = twin.followerFinger.localRotation;
            twin.visualCradleCaptured = true;
            PrefabUtility.RecordPrefabInstancePropertyModifications(twin);
            result = "Visual cradle captured. Save the prefab or scene to persist it.";
        }
        else
        {
            var pivots = twin.rotaryJoints.Select(joint => joint.pivot)
                .Concat(new[] { twin.drivenFinger, twin.followerFinger }).ToArray();
            Undo.RecordObjects(pivots, "Preview visual servo pose");
            twin.Show(pulses);
            foreach (var pivot in pivots) PrefabUtility.RecordPrefabInstancePropertyModifications(pivot);
            result = "Visual preview applied.";
        }
        EditorSceneManager.MarkSceneDirty(twin.gameObject.scene);
    }
}
