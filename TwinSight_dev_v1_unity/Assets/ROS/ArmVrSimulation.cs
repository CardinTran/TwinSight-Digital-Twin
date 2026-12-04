using System;

// Local only. This backend has no ROS reference and owns only virtual pulse limits.
public sealed class ArmVrSimulation
{
    public readonly double[] Commanded = ArmTwinPulseView.CradlePulses();
    readonly double[] target = ArmTwinPulseView.CradlePulses();
    readonly double[] velocity = new double[6];
    readonly double[] minimum, maximum;
    public bool Enabled { get; private set; }
    public bool Returning { get; private set; }
    public bool CradleReached { get; private set; }

    public ArmVrSimulation(double[] minimum, double[] maximum)
    {
        this.minimum = (double[])minimum.Clone();
        this.maximum = (double[])maximum.Clone();
        if (minimum.Length != 6 || maximum.Length != 6) throw new ArgumentException("Expected six virtual joint limits");
        for (int i = 0; i < 6; i++)
            if (!(minimum[i] >= 500 && minimum[i] < maximum[i] && minimum[i] <= 1500 && maximum[i] >= 1500 && maximum[i] <= 2500))
                throw new ArgumentException("Virtual limits must contain cradle and stay within 500–2500 µs");
    }

    public void Enable() { if (!Returning) Enabled = true; }
    public void Hold()
    {
        Array.Copy(Commanded, target, 6);
        Array.Clear(velocity, 0, 6);
        Returning = false;
    }
    public void Disable() { Hold(); Enabled = false; }
    public void Return()
    {
        if (!Enabled) return;
        Hold();
        CradleReached = false;
        Returning = true;
        Array.Copy(ArmTwinPulseView.CradlePulses(), target, 6);
    }

    public void SetTarget(double[] pulses)
    {
        if (!Enabled || Returning || pulses?.Length != 6) return;
        for (int i = 0; i < 6; i++)
            if (!(pulses[i] >= minimum[i] && pulses[i] <= maximum[i])) { Disable(); return; }
        Array.Copy(pulses, target, 6);
    }

    public void Tick(float elapsed)
    {
        if (!Enabled || !(elapsed > 0)) return;
        double dt = Math.Min(elapsed, .05);
        const double acceleration = 100;
        double limit = Returning ? 20 : 50;
        bool settled = true;
        for (int i = 0; i < 6; i++)
        {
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
        if (Returning && settled) { CradleReached = true; Disable(); }
    }
}
