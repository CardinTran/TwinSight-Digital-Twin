using System;
using UnityEngine;
using UnityEngine.Serialization;

// Visual only. Neither this component nor its calibration publishes commands.
public sealed class ArmTwinPulseView : MonoBehaviour
{
    public const int CradlePulseUs = 1500;
    static readonly int[] PreviewMinimum = { 1000, 1000, 1500, 1500, 1000, 1000 };
    static readonly int[] PreviewMaximum = { 2000, 1500, 2000, 2000, 2000, 1500 };
    public static int MinimumPreviewPulse(int channel) => PreviewMinimum[channel];
    public static int MaximumPreviewPulse(int channel) => PreviewMaximum[channel];
    public static double[] CradlePulses(double gripperUs = CradlePulseUs) => new double[] { CradlePulseUs, CradlePulseUs,
        CradlePulseUs, CradlePulseUs, CradlePulseUs, gripperUs };

    [Serializable]
    public class RotaryJoint
    {
        public string jointName;
        public int channel;
        public Transform pivot;
        public Vector3 localAxis = Vector3.down;
        [FormerlySerializedAs("cadRest")] public Quaternion cradleLocalRotation = Quaternion.identity;
        [Tooltip("Display direction around this Unity local axis. Verify against the physical viewing direction.")]
        [Min(0)] public float degreesPerUs = .09f;
        public bool increasingPulseClockwise;
        [Tooltip("Provisional visual angle at the cradle pulse relative to the captured CAD rotation.")]
        public float angularOffsetDegrees;

        public float SignedDegreesPerUs => increasingPulseClockwise ? degreesPerUs : -degreesPerUs;
        public float RelativeDegrees(double pulseUs) =>
            ArmForwardKinematics.PulseDegrees(pulseUs, SignedDegreesPerUs, angularOffsetDegrees);
    }

    public RotaryJoint[] rotaryJoints;
    public Transform toolTip;
    public Transform RobotBase => rotaryJoints?.Length > 0 ? rotaryJoints[0]?.pivot?.parent : null;
    public Transform drivenFinger, followerFinger;
    [FormerlySerializedAs("drivenRest")] public Quaternion drivenCradle = Quaternion.identity;
    [FormerlySerializedAs("followerRest")] public Quaternion followerCradle = Quaternion.identity;
    public Vector3 drivenAxis = Vector3.down, followerAxis = Vector3.down;
    public float visualFingerTravelDegrees = 20;
    [Tooltip("Visual pose captured manually. This flag has no hardware authority.")]
    public bool visualCradleCaptured;
    public float Opening { get; private set; }
    public static float OpeningForPulse(double pulseUs) => OpeningForPulse(pulseUs, PreviewMinimum[5]);

    public static float OpeningForPulse(double pulseUs, double minimumUs, double pwmOpen = CradlePulseUs) =>
        pwmOpen > CradlePulseUs ? Mathf.Clamp01((float)((pulseUs - CradlePulseUs) / (pwmOpen - CradlePulseUs))) :
        minimumUs < CradlePulseUs ? Mathf.Clamp01((float)((CradlePulseUs - pulseUs) / (CradlePulseUs - minimumUs))) : 0;

    public bool ValidateReferences(out string problem)
    {
        problem = null;
        if (rotaryJoints?.Length != 5 || !drivenFinger || !followerFinger || drivenFinger == followerFinger ||
            drivenAxis.sqrMagnitude < .0001f || followerAxis.sqrMagnitude < .0001f)
            problem = "Assign five rotary pivots and both independent jaw pivots with local axes.";
        else
        {
            for (int i = 0; i < rotaryJoints.Length; i++)
            {
                var joint = rotaryJoints[i];
                if (joint == null || !joint.pivot || string.IsNullOrEmpty(joint.jointName) || joint.channel != i ||
                    joint.localAxis.sqrMagnitude < .0001f ||
                    (i > 0 && (joint.pivot == rotaryJoints[i-1].pivot || !joint.pivot.IsChildOf(rotaryJoints[i-1].pivot))))
                { problem = $"Channel {i} must have an axis and a pivot nested beneath the previous joint."; break; }
            }
            if (problem == null && (!drivenFinger.IsChildOf(rotaryJoints[4].pivot) ||
                !followerFinger.IsChildOf(rotaryJoints[4].pivot) || drivenFinger == rotaryJoints[4].pivot ||
                followerFinger == rotaryJoints[4].pivot || drivenFinger.IsChildOf(followerFinger) ||
                followerFinger.IsChildOf(drivenFinger)))
                problem = "Jaw pivots must be independent descendants of the wrist roll pivot.";
        }
        return problem == null;
    }

    public void Show(double[] pulse) => Show(pulse, PreviewMinimum[5]);

    public void Show(double[] pulse, double gripperMinimumUs, double pwmOpen = CradlePulseUs)
    {
        if (pulse?.Length != 6 || !ValidateReferences(out _)) return;
        for (int i = 0; i < pulse.Length; i++)
            if (double.IsNaN(pulse[i]) || double.IsInfinity(pulse[i])) return;
        for (int i = 0; i < rotaryJoints.Length; i++)
        {
            var joint = rotaryJoints[i];
            joint.pivot.localRotation = joint.cradleLocalRotation *
                Quaternion.AngleAxis(joint.RelativeDegrees(pulse[joint.channel]), joint.localAxis.normalized);
        }
        Opening = OpeningForPulse(pulse[5], gripperMinimumUs, pwmOpen);
        drivenFinger.localRotation = drivenCradle * Quaternion.AngleAxis(Opening * visualFingerTravelDegrees, drivenAxis.normalized);
        followerFinger.localRotation = followerCradle * Quaternion.AngleAxis(-Opening * visualFingerTravelDegrees, followerAxis.normalized);
    }
}
