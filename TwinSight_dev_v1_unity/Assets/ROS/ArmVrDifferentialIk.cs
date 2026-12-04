using System;
using UnityEngine;

// Position-only damped differential IK over the existing CAD FK in PWM coordinates.
// Joint headroom, an error leash, and per-target lead limits prevent unreachable wind-up.
public sealed class ArmVrDifferentialIk
{
    readonly ArmForwardKinematics fk;
    readonly double[] sample = new double[6], trial = new double[6];
    readonly Vector3[] jacobian = new Vector3[3];
    const float Damping = .00018f; // metres per microsecond
    const float ErrorLeash = .035f;
    public float ResidualMetres { get; private set; }
    public bool WorkspaceLimited { get; private set; }

    public ArmVrDifferentialIk(ArmForwardKinematics fk) => this.fk = fk;

    public bool Solve(Vector3 requested, double[] current, double[] low, double[] high, double[] output)
    {
        if (!Finite(requested.x) || !Finite(requested.y) || !Finite(requested.z) ||
            !fk.TryEvaluatePwm(current, out var position)) return false;
        Vector3 target = position + Vector3.ClampMagnitude(requested - position, ErrorLeash);
        // Pitch, roll and grip are direct inputs. XYZ compensates for the resulting tool shift
        // with base/shoulder/elbow where possible; the solver never overwrites those inputs.
        for (int i = 0; i < 6; i++)
            sample[i] = i < 3 ? current[i] : Bound(output[i], low[i], high[i]);
        if (!fk.TryEvaluatePwm(sample, out position)) return false;
        for (int iteration = 0; iteration < 6 && (target-position).sqrMagnitude > .000001f; iteration++)
        {
            for (int joint = 0; joint < 3; joint++)
            {
                double seed = sample[joint];
                double a = Math.Max(low[joint], seed-3), b = Math.Min(high[joint], seed+3);
                sample[joint] = a;
                bool lower = fk.TryEvaluatePwm(sample, out var start);
                sample[joint] = b;
                bool upper = fk.TryEvaluatePwm(sample, out var end);
                sample[joint] = seed;
                jacobian[joint] = lower && upper && b-a > .0001 ? (end-start)/(float)(b-a) : Vector3.zero;
            }
            var error = target-position;
            Vector3 dual = Damp(error);
            // Recalculate with saturated joints removed from directions that push outward.
            for (int j = 0; j < 3; j++)
            {
                float change = Vector3.Dot(jacobian[j], dual);
                if ((sample[j] <= low[j]+.0001 && change < 0) || (sample[j] >= high[j]-.0001 && change > 0))
                    jacobian[j] = Vector3.zero;
            }
            dual = Damp(error);
            Array.Copy(sample, trial, 6);
            for (int i = 0; i < 3; i++)
            {
                double change = Mathf.Clamp(Vector3.Dot(jacobian[i], dual), -28, 28);
                trial[i] = Bound(sample[i] + change, Math.Max(low[i], current[i]-85), Math.Min(high[i], current[i]+85));
            }
            if (!fk.TryEvaluatePwm(trial, out var next) || (target-next).sqrMagnitude >= error.sqrMagnitude) break;
            Array.Copy(trial, sample, 6);
            position = next;
        }
        for (int i = 0; i < 3; i++) output[i] = sample[i];
        ResidualMetres = Vector3.Distance(requested, position);
        WorkspaceLimited = Vector3.Distance(position, target) > .008f;
        return true;
    }

    Vector3 Damp(Vector3 error)
    {
        float d = Damping*Damping;
        Vector3 x = new Vector3(d, 0, 0), y = new Vector3(0, d, 0), z = new Vector3(0, 0, d);
        foreach (var col in jacobian) { x += col*col.x; y += col*col.y; z += col*col.z; }
        Vector3 yz = Vector3.Cross(y, z);
        float determinant = Vector3.Dot(x, yz);
        return determinant > 0 ? new Vector3(Vector3.Dot(error, yz), Vector3.Dot(error, Vector3.Cross(z, x)),
            Vector3.Dot(error, Vector3.Cross(x, y))) / determinant : Vector3.zero;
    }

    static bool Finite(float v) => !float.IsNaN(v) && !float.IsInfinity(v);
    static double Bound(double value, double low, double high) => Math.Max(low, Math.Min(high, value));
}
