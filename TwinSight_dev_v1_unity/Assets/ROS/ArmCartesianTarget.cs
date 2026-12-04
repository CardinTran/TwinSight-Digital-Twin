using UnityEngine;

// A target draft bound to one commanded configuration. Inputs supply base-frame metres.
public sealed class ArmCartesianTarget
{
    public double[] Seed { get; }
    public Vector3 ReferenceMetres { get; }
    public Vector3 TargetMetres { get; private set; }
    public Vector3 DisplacementMetres => TargetMetres - ReferenceMetres;

    public ArmCartesianTarget(double[] commandedPwm, Vector3 referenceMetres)
    {
        Seed = (double[])commandedPwm.Clone();
        ReferenceMetres = TargetMetres = referenceMetres;
    }

    public void SetRelative(Vector3 displacementMetres) => TargetMetres = ReferenceMetres + displacementMetres;
    public void SetAbsolute(Vector3 targetMetres) => TargetMetres = targetMetres;
}
