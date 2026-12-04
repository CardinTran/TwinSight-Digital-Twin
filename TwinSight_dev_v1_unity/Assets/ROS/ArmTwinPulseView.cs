using System;
using UnityEngine;

// Visual only. Neither this component nor its calibration publishes commands.
public sealed class ArmTwinPulseView : MonoBehaviour
{
    [Serializable]
    public class RotaryJoint
    {
        public Transform pivot;
        public Vector3 localAxis = Vector3.down;
        public Quaternion cadRest = Quaternion.identity;
        public float geometryOffsetDegrees;
        public float referenceUs = 1500;
        [Min(0)] public float degreesPerUs = .09f;
        public bool increasingPulseClockwise;
    }

    public RotaryJoint[] rotaryJoints;
    public Transform drivenFinger, followerFinger;
    public Quaternion drivenRest = Quaternion.identity, followerRest = Quaternion.identity;
    public Vector3 drivenAxis = Vector3.down, followerAxis = Vector3.down;
    public float visualFingerTravelDegrees = 20;
    public float Opening { get; private set; }
    public static float OpeningForPulse(double pulseUs) => Mathf.Clamp01((1500f - (float)pulseUs) / 500f);

    public void Show(double[] pulse)
    {
        if (pulse == null || pulse.Length != 6 || rotaryJoints == null || rotaryJoints.Length != 5) return;
        for (int i = 0; i < pulse.Length; i++)
            if (double.IsNaN(pulse[i]) || double.IsInfinity(pulse[i])) return;
        for (int i = 0; i < rotaryJoints.Length; i++)
        {
            var joint = rotaryJoints[i];
            float direction = joint.increasingPulseClockwise ? 1 : -1;
            float angle = (float)(pulse[i] - joint.referenceUs) * joint.degreesPerUs * direction;
            joint.pivot.localRotation = joint.cadRest *
                Quaternion.AngleAxis(joint.geometryOffsetDegrees + angle, joint.localAxis.normalized);
        }
        Opening = OpeningForPulse(pulse[5]);
        drivenFinger.localRotation = drivenRest * Quaternion.AngleAxis(Opening * visualFingerTravelDegrees, drivenAxis.normalized);
        followerFinger.localRotation = followerRest * Quaternion.AngleAxis(-Opening * visualFingerTravelDegrees, followerAxis.normalized);
    }
}
