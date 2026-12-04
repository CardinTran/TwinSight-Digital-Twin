using System;
using UnityEngine;

public sealed partial class ArmIntegrationDesktop
{
    public static readonly string[] PoseNames = { "CRADLE", "LEFT_APPROACH", "LEFT_GRASP", "LEFT_LIFT" };

    [Serializable] public class TaughtPoseStatus
    {
        public string[] names;
        public string state, name, error;
        public float progress;
        public long sequence;
    }

    string queuedPoseName, taughtAction;
    bool taughtClearance;
    long completedPoseSequence;
    int teachIndex;
    TaughtPoseStatus CurrentTaught => Fresh ? status.pwm?.taught_poses : null;
    public bool TaughtBusy => taughtAction != null || CurrentTaught?.state == "moving";
    public string TaughtSummary => CurrentTaught?.state == "moving" ?
        $"{CurrentTaught.name} · {CurrentTaught.progress:P0}" : CurrentTaught?.state == "reached" ?
        $"{CurrentTaught.name} commanded target reached" : "";
    bool TaughtReady => Owned && seededFeedback && !TaughtBusy && !Returning && !ReturnPending &&
        !CartesianBusy && pendingTarget == null && CurrentTaught != null &&
        string.IsNullOrEmpty(CurrentTaught.error) && SamePulses(status.pwm.commanded_us, status.pwm.accepted_us);

    public bool VrPoseAvailable(string name) => TaughtReady && VrEnabled && !VrGripAcknowledged &&
        !VrGripPending && Array.IndexOf(CurrentTaught.names ?? Array.Empty<string>(), name) >= 0;

    public void VrPlayPose(string name, bool clearance)
    {
        if (!VrPoseAvailable(name) || (status.mode == "real" && !clearance)) return;
        queuedPoseName = name;
        taughtAction = "play_pose";
        taughtClearance = clearance;
    }

    bool SendTaughtPose()
    {
        if (taughtAction == null) return false;
        if (Send(taughtAction)) ClearTaughtQueue();
        return true;
    }

    void ClearTaughtQueue()
    {
        taughtAction = queuedPoseName = null;
        taughtClearance = false;
    }

    void SyncTaughtPose()
    {
        var pose = CurrentTaught;
        if (!Owned || !seededFeedback || pose?.state != "reached" || pose.sequence == completedPoseSequence) return;
        completedPoseSequence = pose.sequence;
        target = (double[])status.pwm.commanded_us.Clone();
        Array.Copy(target, staged, staged.Length);
    }

    void DrawTeachPoses(PwmStatus pwm)
    {
        if (pwm?.taught_poses == null) return;
        var taught = pwm.taught_poses;
        GUILayout.Label("Teach from the latest settled controller-commanded PWM", mutedStyle);
        teachIndex = GUILayout.Toolbar(teachIndex, PoseNames);
        GUI.enabled = TaughtReady;
        if (GUILayout.Button("Save commanded pose as " + PoseNames[teachIndex]))
        {
            queuedPoseName = PoseNames[teachIndex];
            taughtAction = "teach_pose";
        }
        GUI.enabled = true;
        if (!string.IsNullOrEmpty(taught.error)) GUILayout.Label(taught.error, warningStyle);
        else if (taught.names?.Length > 0) GUILayout.Label("Saved: " + string.Join(", ", taught.names), mutedStyle);
        if (!string.IsNullOrEmpty(pwm.result)) GUILayout.Label(pwm.result, mutedStyle);
    }
}
