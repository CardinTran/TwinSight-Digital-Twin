using System;

// Local only. This backend has no ROS reference and owns only virtual pulse limits.
public sealed class ArmVrSimulation
{
    public readonly double[] Commanded;
    readonly double[] target, cradle;
    readonly double[] velocity = new double[6];
    readonly double[] minimum, maximum;
    double streamVelocity = 150;
    public string Profile { get; private set; } = "Prototype";
    public bool Enabled { get; private set; }
    public bool Returning { get; private set; }
    public bool Playing { get; private set; }
    public bool CradleReached { get; private set; }
    public bool Moving
    {
        get
        {
            for (int i = 0; i < target.Length; i++)
                if (Math.Abs(target[i]-Commanded[i]) > .01 || Math.Abs(velocity[i]) > .01) return true;
            return false;
        }
    }

    public ArmVrSimulation(double[] minimum, double[] maximum, double gripperCradle = 1500)
    {
        cradle = ArmTwinPulseView.CradlePulses(gripperCradle);
        Commanded = (double[])cradle.Clone();
        target = (double[])cradle.Clone();
        this.minimum = (double[])minimum.Clone();
        this.maximum = (double[])maximum.Clone();
        if (minimum.Length != 6 || maximum.Length != 6) throw new ArgumentException("Expected six virtual joint limits");
        for (int i = 0; i < 6; i++)
            if (!(minimum[i] >= 500 && minimum[i] < maximum[i] && minimum[i] <= cradle[i] && maximum[i] >= cradle[i] && maximum[i] <= 3000))
                throw new ArgumentException("Virtual limits must contain cradle and stay within 500–3000 µs");
    }

    public void Enable() { if (!Returning) Enabled = true; }
    public void CycleProfile()
    {
        if (Enabled) return;
        streamVelocity = streamVelocity == 50 ? 100 : streamVelocity == 100 ? 150 : 50;
        Profile = streamVelocity == 50 ? "Baseline" : streamVelocity == 100 ? "Moderate" : "Prototype";
    }
    public void Hold()
    {
        Array.Copy(Commanded, target, 6);
        Array.Clear(velocity, 0, 6);
        Returning = false;
        Playing = false;
    }
    public void Disable() { Hold(); Enabled = false; }
    public void Return()
    {
        if (!Enabled) return;
        Hold();
        CradleReached = false;
        Returning = true;
        Array.Copy(cradle, target, 6);
    }

    public void SetTarget(double[] pulses, bool spatialOnly = false)
    {
        if (!Enabled || Returning || Playing || pulses?.Length != 6) return;
        for (int i = 0; i < 6; i++)
            if (!(pulses[i] >= minimum[i] && pulses[i] <= maximum[i])) { Disable(); return; }
        Array.Copy(pulses, target, spatialOnly ? 5 : 6);
    }

    public void HoldSpatial() { for (int i = 0; i < 5; i++) { target[i] = Commanded[i]; velocity[i] = 0; } }

    public void SetGripper(bool active, double value)
    {
        if (!Enabled || Returning || Playing) return;
        if (active && minimum[5] <= value && value <= maximum[5]) target[5] = value;
        else { target[5] = Commanded[5]; velocity[5] = 0; }
    }

    public bool Play(double[] pulses)
    {
        if (!Enabled || Moving || Returning || Playing || pulses?.Length != 6) return false;
        for (int i = 0; i < 6; i++)
            if (!(pulses[i] >= minimum[i] && pulses[i] <= maximum[i])) return false;
        Array.Copy(pulses, target, 6);
        Playing = true;
        return true;
    }

    public void Tick(float elapsed)
    {
        if (!Enabled || !(elapsed > 0)) return;
        double dt = Math.Min(elapsed, .05);
        bool settled = true;
        for (int i = 0; i < 6; i++)
        {
            double acceleration = Playing ? 100 : 2 * streamVelocity;
            double limit = Returning ? Math.Min(60, streamVelocity) : Playing ? 20 : streamVelocity;
            double error = target[i] - Commanded[i];
            int sign = Math.Sign(error);
            double last = velocity[i];
            double a = acceleration * dt;
            double braking = Math.Max(0, (-a + Math.Sqrt(Math.Max(0, a*a - 4*a*last*sign + 8*acceleration*Math.Abs(error))))*.5);
            velocity[i] += Math.Max(-a, Math.Min(a, sign*Math.Min(limit, braking) - last));
            double next = Commanded[i] + (last + velocity[i])*.5*dt;
            if (Math.Abs(target[i] - next) < 1e-7 && Math.Abs(last) <= a) { next = target[i]; velocity[i] = 0; }
            Commanded[i] = Math.Max(minimum[i], Math.Min(maximum[i], next));
            if (Commanded[i] != next) velocity[i] = 0;
            settled &= Commanded[i] == target[i] && velocity[i] == 0;
        }
        if (Returning && settled) { CradleReached = true; Returning = false; }
        if (Playing && settled) Playing = false;
    }
}
