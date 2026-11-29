using UnityEngine;

// Visual coupling only. The actual jaw/servo relationship still needs commissioning.
[ExecuteAlways]
public class CadGripperFollower : MonoBehaviour
{
    public ArmPreviewIK arm;
    public Transform follower;
    public Quaternion followerRestRotation = Quaternion.identity;
    public Vector3 axis = Vector3.down;
    public float ratio = -1;

    public void Apply()
    {
        if (!arm || arm.joints == null || arm.joints.Length < 6 || !follower) return;
        follower.localRotation = followerRestRotation *
            Quaternion.AngleAxis(arm.joints[5].angleRad * Mathf.Rad2Deg * ratio, axis);
    }

    void LateUpdate() { Apply(); }
}
