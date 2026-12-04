using System;
using UnityEngine;

[Serializable] public sealed class ArmVrJointSettings
{
    [Tooltip("Signed microseconds per metre. Positive follows operator right, up and forward.")]
    public Vector3 translationGain = new Vector3(620, 600, 650);
    [Tooltip("Signed microseconds per degree of relative pitch and roll.")]
    public Vector2 wristGain = new Vector2(2.5f, 5f);
    [Min(0)] public float positionDeadZone = .005f, rotationDeadZone = 2;
    [Min(0)] public float smoothingSeconds = .045f;
    [Range(0, 2)] public float sensitivity = 1;
    [Range(10, 40)] public float updatesPerSecond = 30;
    [Min(0)] public float maxPositionJump = .12f, maxRotationJump = 35;
    [Range(.1f, .95f)] public float gripOn = .45f;
    [Range(0, .9f)] public float gripOff = .25f;
    [Range(.05f, 1)] public float cartesianScale = .5f;
}

// Maps relative controller motion to targets. Target backends retain their own motion authority.
public sealed class ArmVrJointMapping
{
    Pose reference, last;
    Quaternion operatorFrame;
    double[] seed;
    readonly double[] filtered = new double[6];
    public bool Captured => seed != null;
    public int LimitChannel { get; private set; } = -1;
    public static bool Grip(bool previous, float value, float on, float off)
    {
        if (!ValidTrigger(value) || !Finite(on) || !Finite(off)) return false;
        on = Mathf.Clamp(on, .1f, .95f);
        return value >= (previous ? Mathf.Clamp(off, 0, on-.03f) : on);
    }
    public static bool ValidPose(Pose pose) => Finite(pose.position.x) && Finite(pose.position.y) && Finite(pose.position.z) &&
        ValidRotation(pose.rotation);

    static bool ValidRotation(Quaternion q) => Finite(q.x) && Finite(q.y) && Finite(q.z) && Finite(q.w) &&
        Mathf.Abs(Quaternion.Dot(q, q) - 1) < .02f;
    public static bool ValidTrigger(float trigger) => Finite(trigger) && trigger >= 0 && trigger <= 1;
    static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);

    public bool Capture(Pose pose, Quaternion frame, float trigger, double[] commanded)
    {
        Release();
        if (!ValidPose(pose) || !ValidRotation(frame) || !ValidTrigger(trigger) || commanded?.Length != 6)
            return false;
        foreach (double pulse in commanded) if (!Finite(pulse)) return false;
        reference = last = pose;
        operatorFrame = frame;
        seed = (double[])commanded.Clone();
        Array.Copy(seed, filtered, 6);
        return true;
    }

    public void Release() => seed = null;

    public bool Sample(Pose pose, float trigger, ArmVrJointSettings settings, double[] minimum, double[] maximum,
        float dt, double[] output, float? configuredRollGain = null)
    {
        if (!Captured || !ValidPose(pose) || !ValidTrigger(trigger) || !Finite(dt) || dt < 0 ||
            !Finite(settings.maxPositionJump) || !Finite(settings.maxRotationJump) ||
            Vector3.Distance(pose.position, last.position) > settings.maxPositionJump ||
            Quaternion.Angle(last.rotation, pose.rotation) > settings.maxRotationJump)
        {
            Release();
            return false;
        }
        last = pose;
        var position = Quaternion.Inverse(operatorFrame) * (pose.position - reference.position);
        var rotation = Quaternion.Inverse(reference.rotation) * pose.rotation;
        if (rotation.w < 0) rotation = new Quaternion(-rotation.x, -rotation.y, -rotation.z, -rotation.w);
        var axis = new Vector3(rotation.x, rotation.y, rotation.z);
        float magnitude = axis.magnitude;
        var degrees = magnitude < .000001f ? Vector3.zero :
            axis * (2 * Mathf.Atan2(magnitude, rotation.w) * Mathf.Rad2Deg / magnitude);
        float smoothing = settings.smoothingSeconds <= 0 ? 1 : 1 - Mathf.Exp(-Mathf.Min(dt, .05f) / settings.smoothingSeconds);
        LimitChannel = -1;
        for (int i = 0; i < 6; i++)
        {
            float delta;
            if (i < 3) delta = DeadZone(position[i], settings.positionDeadZone) * settings.translationGain[i];
            else if (i < 5) delta = DeadZone(i == 3 ? degrees.x : degrees.z, settings.rotationDeadZone) *
                (i == 3 ? settings.wristGain.x : configuredRollGain ?? settings.wristGain.y);
            else delta = 0;
            delta *= settings.sensitivity;
            if (!Finite(delta) || !Finite(smoothing) || !Finite(minimum[i]) || !Finite(maximum[i]) ||
                seed[i] < minimum[i] || seed[i] > maximum[i])
            {
                Release();
                return false;
            }
            double requested = seed[i] + delta;
            double target = Math.Max(minimum[i], Math.Min(maximum[i], requested));
            if (target != requested) LimitChannel = i;
            filtered[i] += (target - filtered[i]) * smoothing;
            output[i] = filtered[i];
        }
        return true;
    }

    static float DeadZone(float input, float deadZone) =>
        Mathf.Sign(input) * Mathf.Max(0, Mathf.Abs(input) - Mathf.Max(0, deadZone));
}

// Match the current jaw command before allowing the absolute trigger to take over.
public sealed class ArmVrGripper
{
    float? previousPressure;
    float initialPressure;
    bool pickedUp;

    public void Reset() { previousPressure = null; pickedUp = false; }

    public bool Sample(float pressure, double commanded, double closed, double open, out double target)
    {
        target = commanded;
        if (!ArmVrJointMapping.ValidTrigger(pressure) || !(closed < open && commanded >= closed && commanded <= open))
        {
            Reset();
            return false;
        }
        if (!previousPressure.HasValue)
        {
            previousPressure = initialPressure = pressure;
            return false;
        }
        double match = (open - commanded) / (open - closed);
        if (!pickedUp && Mathf.Abs(pressure - initialPressure) >= .02f &&
            (Math.Abs(initialPressure - match) <= .018 || Math.Abs(pressure - match) <= .018 ||
                (previousPressure.Value - match) * (pressure - match) <= 0))
        {
            pickedUp = true;
            previousPressure = pressure;
            return false; // The pickup sample itself holds the current command.
        }
        previousPressure = pressure;
        if (!pickedUp) return false;
        target = open + (closed - open) * pressure;
        return true;
    }
}
