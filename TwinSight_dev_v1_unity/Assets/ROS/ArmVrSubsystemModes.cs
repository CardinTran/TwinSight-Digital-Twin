using UnityEngine;

public enum VrSubsystemMode { ALL_HOLD, ARM_ONLY, DRIVE_ONLY, COMBINED }

// The local simulator uses the same exclusive mode transitions as the ROS supervisor.
public sealed class ArmVrSubsystemModes
{
    public VrSubsystemMode Mode { get; private set; }
    public Vector3 ChassisVelocity { get; private set; }

    public bool Enable(VrSubsystemMode requested, bool armHeld, bool chassisHeld)
    {
        if (Mode != VrSubsystemMode.ALL_HOLD || !armHeld || !chassisHeld ||
            (requested != VrSubsystemMode.ARM_ONLY && requested != VrSubsystemMode.DRIVE_ONLY)) return false;
        Mode = requested;
        return true;
    }

    public void TrackDrive(Vector3 velocity, float elapsed)
    {
        if (Mode == VrSubsystemMode.DRIVE_ONLY)
            ChassisVelocity = Vector3.MoveTowards(ChassisVelocity, velocity, .5f * Mathf.Clamp(elapsed, 0, .05f));
    }

    public void Hold()
    {
        ChassisVelocity = Vector3.zero;
        Mode = VrSubsystemMode.ALL_HOLD;
    }
}
