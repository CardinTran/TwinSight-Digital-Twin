using System;
using UnityEngine;

// Optional CAD finger/gear followers. Values describe visual linkage only and
// must not be treated as servo calibration or a force/contact simulation.
public class GripperVisualCoupling : MonoBehaviour
{
    [Serializable]
    public class Follower
    {
        public Transform pivot;
        public Quaternion restRotation = Quaternion.identity;
        public Vector3 localAxis = Vector3.right;
        public float ratio = 1;
        public float offsetRad;
    }
    public Follower[] followers = Array.Empty<Follower>();

    public bool SetAngle(float radians)
    {
        if (!Finite(radians) || followers == null) return false;
        foreach (var follower in followers)
            if (follower == null || !follower.pivot || !Finite(follower.ratio) || !Finite(follower.offsetRad) ||
                !Finite(follower.localAxis.x) || !Finite(follower.localAxis.y) || !Finite(follower.localAxis.z) ||
                follower.localAxis.sqrMagnitude < 1e-8f || !Finite(follower.restRotation.x) || !Finite(follower.restRotation.y) ||
                !Finite(follower.restRotation.z) || !Finite(follower.restRotation.w) ||
                Quaternion.Dot(follower.restRotation, follower.restRotation) < 1e-8f) return false;
        foreach (var follower in followers)
            follower.pivot.localRotation = follower.restRotation.normalized * Quaternion.AngleAxis(
                (radians * follower.ratio + follower.offsetRad) * Mathf.Rad2Deg, follower.localAxis.normalized);
        return true;
    }
    static bool Finite(float value) => !float.IsNaN(value) && !float.IsInfinity(value);
}
