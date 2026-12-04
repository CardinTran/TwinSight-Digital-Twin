using System;
using UnityEngine;

// Read-only snapshot of the CAD chain. Evaluation does not read or move scene transforms.
public sealed class ArmForwardKinematics
{
    readonly struct Joint
    {
        public readonly Vector3 Centre, Axis;
        public readonly Quaternion Cradle;
        public readonly float DegreesPerUs, OffsetDegrees;

        public Joint(ArmTwinPulseView.RotaryJoint source)
        {
            Centre = source.pivot.localPosition;
            Axis = source.localAxis.normalized;
            Cradle = source.cradleLocalRotation;
            DegreesPerUs = source.SignedDegreesPerUs;
            OffsetDegrees = source.angularOffsetDegrees;
        }
    }

    readonly Joint[] joints;
    readonly Vector3 toolOffset;
    readonly Quaternion toolRotation;
    public string GeometryJson { get; }

    [Serializable] sealed class GeometryData
    {
        public int version = 1;
        public float[] tool;
        public JointData[] joints;
    }

    [Serializable] sealed class JointData
    {
        public float[] centre, axis, cradle;
        public float rate, offset;
    }

    ArmForwardKinematics(ArmTwinPulseView view)
    {
        joints = Array.ConvertAll(view.rotaryJoints, source => new Joint(source));
        toolOffset = view.toolTip.localPosition;
        toolRotation = view.toolTip.localRotation;
        GeometryJson = JsonUtility.ToJson(new GeometryData
        {
            tool = Components(toolOffset),
            joints = Array.ConvertAll(joints, joint => new JointData
            {
                centre = Components(joint.Centre), axis = Components(joint.Axis),
                cradle = new[] { joint.Cradle.x, joint.Cradle.y, joint.Cradle.z, joint.Cradle.w },
                rate = joint.DegreesPerUs, offset = joint.OffsetDegrees
            })
        });
    }

    public static bool TryExtract(ArmTwinPulseView view, out ArmForwardKinematics model, out string problem)
    {
        model = null;
        if (!view.ValidateReferences(out problem)) return false;
        var parent = view.RobotBase;
        for (int i = 0; i < view.rotaryJoints.Length; i++)
        {
            var joint = view.rotaryJoints[i];
            if (!parent || joint.pivot.parent != parent ||
                (joint.pivot.localScale - Vector3.one).sqrMagnitude > 1e-8f ||
                !Finite(joint.localAxis) || !Finite(joint.pivot.localPosition) ||
                !Finite(joint.angularOffsetDegrees) || !Finite(joint.degreesPerUs) || joint.degreesPerUs < 0 ||
                !UnitRotation(joint.cradleLocalRotation))
            {
                problem = $"Channel {i} requires a direct, unit-scale CAD pivot and finite angular calibration.";
                return false;
            }
            parent = joint.pivot;
        }
        if (!view.toolTip || view.toolTip.parent != parent ||
            !Finite(view.toolTip.localPosition) || !UnitRotation(view.toolTip.localRotation))
        {
            problem = "The CAD TCP must be a direct child of the wrist-roll pivot.";
            return false;
        }
        model = new ArmForwardKinematics(view);
        return true;
    }

    // Returns metres in the robot's forward-left-up frame. Channel 5 actuates the jaws only.
    public bool TryEvaluatePwm(double[] pwm, out Vector3 baseMetres) => TryEvaluatePwm(pwm, out baseMetres, out _);

    public bool TryEvaluatePwm(double[] pwm, out Vector3 baseMetres, out Quaternion baseRotation)
    {
        baseMetres = default;
        baseRotation = Quaternion.identity;
        if (pwm?.Length != joints.Length + 1) return false;
        foreach (double pulse in pwm)
            if (double.IsNaN(pulse) || double.IsInfinity(pulse)) return false;

        var centre = Vector3.zero;
        var rotation = Quaternion.identity;
        for (int i = 0; i < joints.Length; i++)
        {
            var joint = joints[i];
            float angle = PulseDegrees(pwm[i], joint.DegreesPerUs, joint.OffsetDegrees);
            if (!Finite(angle)) return false;
            centre += rotation * joint.Centre;
            rotation = rotation * joint.Cradle * Quaternion.AngleAxis(angle, joint.Axis);
        }
        baseMetres = ToBaseMetres(centre + rotation * toolOffset);
        var orientation = (rotation * toolRotation).normalized;
        baseRotation = new Quaternion(-orientation.z, orientation.x, -orientation.y, orientation.w);
        return Finite(baseMetres);
    }

    public static Vector3 ToBaseMetres(Vector3 unityLocal) => new Vector3(unityLocal.z, -unityLocal.x, unityLocal.y);
    public static Vector3 ToUnityLocal(Vector3 baseMetres) => new Vector3(-baseMetres.y, baseMetres.z, baseMetres.x);
    public static float PulseDegrees(double pulse, float signedDegreesPerUs, float offsetDegrees) =>
        (float)(pulse - ArmTwinPulseView.CradlePulseUs) * signedDegreesPerUs + offsetDegrees;

    static float[] Components(Vector3 value) => new[] { value.x, value.y, value.z };
    static bool Finite(float value) => !float.IsNaN(value) && !float.IsInfinity(value);
    static bool Finite(Vector3 value) => Finite(value.x) && Finite(value.y) && Finite(value.z);
    static bool UnitRotation(Quaternion value) => Finite(value.x) && Finite(value.y) && Finite(value.z) &&
        Finite(value.w) && Mathf.Abs(Quaternion.Dot(value, value) - 1f) < .001f;
}
