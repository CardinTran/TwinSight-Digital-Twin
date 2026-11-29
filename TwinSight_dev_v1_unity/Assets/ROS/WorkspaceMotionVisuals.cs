using UnityEngine;

// Geometric outer reach only; it is not a collision-free or calibrated workspace.
public class WorkspaceMotionVisuals : MonoBehaviour
{
    public QuestArmTeleop controls;
    public TeleopWorkspaceView view;
    public bool showOuterReach = true;
    LineRenderer commanded, reported;
    readonly LineRenderer[] rings = new LineRenderer[3];
    Material amber, blue, dim;
    void Start()
    {
        amber = MakeMaterial(new Color(1,.65f,.12f));
        blue = MakeMaterial(new Color(.15f,.7f,1));
        dim = MakeMaterial(new Color(.13f,.23f,.29f));
        commanded = MakeLine("Commanded joint skeleton", amber, .0025f);
        reported = MakeLine("Reported joint skeleton", blue, .002f);
        for (int i=0;i<3;i++) rings[i]=MakeLine("Geometric outer reach (not guaranteed reachable)",dim,.001f);
    }
    void LateUpdate()
    {
        if (!controls || !controls.arm || !controls.reportedArm) return;
        bool visible = !view || view.viewMode == TeleopWorkspaceView.ViewMode.TwinWithMiniCamera;
        commanded.enabled=reported.enabled=visible;
        DrawChain(commanded,controls.arm); DrawChain(reported,controls.reportedArm);
        float radius=0;
        for(int i=1;i<5;i++) radius+=Vector3.Distance(controls.arm.joints[i-1].pivot.position,controls.arm.joints[i].pivot.position);
        radius+=Vector3.Distance(controls.arm.joints[4].pivot.position,controls.arm.toolTip.position);
        Vector3 centre=controls.arm.joints[0].pivot.position;
        for(int axis=0;axis<3;axis++)
        {
            rings[axis].enabled=visible&&showOuterReach;
            rings[axis].positionCount=65;
            for(int i=0;i<=64;i++)
            {
                float angle=i*2*Mathf.PI/64;
                Vector3 point=axis==0?new Vector3(Mathf.Cos(angle),0,Mathf.Sin(angle)):
                    axis==1?new Vector3(0,Mathf.Cos(angle),Mathf.Sin(angle)):new Vector3(Mathf.Cos(angle),Mathf.Sin(angle),0);
                rings[axis].SetPosition(i,centre+point*radius);
            }
        }
    }
    static void DrawChain(LineRenderer line,ArmPreviewIK arm)
    {
        line.positionCount=6;
        for(int i=0;i<5;i++) line.SetPosition(i,arm.joints[i].pivot.position);
        line.SetPosition(5,arm.toolTip.position);
    }
    LineRenderer MakeLine(string label,Material material,float width)
    {
        var item=new GameObject(label).AddComponent<LineRenderer>();
        item.transform.SetParent(transform,false); item.sharedMaterial=material;
        item.startWidth=item.endWidth=width; item.useWorldSpace=true;
        item.shadowCastingMode=UnityEngine.Rendering.ShadowCastingMode.Off;
        return item;
    }
    static Material MakeMaterial(Color colour)
    {
        var material=new Material(Shader.Find("Universal Render Pipeline/Unlit"));
        material.color=colour; return material;
    }
    void OnDestroy()
    {
        if(amber) Destroy(amber); if(blue) Destroy(blue); if(dim) Destroy(dim);
    }
    void OnDrawGizmosSelected()
    {
        if(!controls || !controls.arm || !controls.arm.baseCollisionFrame) return;
        Gizmos.color=Color.yellow; Gizmos.matrix=controls.arm.baseCollisionFrame.localToWorldMatrix;
        Gizmos.DrawWireCube(controls.arm.baseBoundsLocal.center,controls.arm.baseBoundsLocal.size);
    }
}
