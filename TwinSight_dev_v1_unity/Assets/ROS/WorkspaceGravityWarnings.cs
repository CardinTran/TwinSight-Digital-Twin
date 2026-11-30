using System;
using UnityEngine;
using TwinSight.Teleoperation;

// Optional analysis overlay. It cannot send torque commands or establish physical safety.
public class WorkspaceGravityWarnings : MonoBehaviour
{
    public QuestArmTeleop controls;
    public TextAsset loadModel;
    public bool estimateLoads, restrictSimulationCandidates;
    [Min(0)] public float payloadKg;
    public string Status { get; private set; } = "Gravity estimate disabled; masses/continuous ratings unverified";
    GravityLoadModel model;
    TextAsset parsedAsset;
    Renderer[] indicators;
    MaterialPropertyBlock properties;
    public bool AcceptCandidate(double[] joints)
    {
        var e = Evaluate(joints);
        return e == null || !e.valid || !restrictSimulationCandidates || !controls ||
            controls.output != QuestArmTeleop.ArmOutput.OfflineSimulation || e.maxRatio <= 1;
    }
    GravityLoadModel.Evaluation Evaluate(double[] joints)
    {
        if (!estimateLoads) { Status="Gravity estimate disabled; masses/continuous ratings unverified"; return null; }
        if (!loadModel) { Status="Gravity model missing; adequacy UNVERIFIED"; return null; }
        try
        {
            if (model==null || parsedAsset!=loadModel) { model=GravityLoadModel.FromJson(loadModel.text); parsedAsset=loadModel; }
            model.enabled=true;
            var e=model.Evaluate(joints,payloadKg);
            Status=!e.valid?"Gravity estimate incomplete; actual adequacy UNVERIFIED":
                "SIMULATION gravity / payload "+payloadKg.ToString("0.000")+" kg / max provisional budget ratio "+e.maxRatio.ToString("0.00")+" / hardware adequacy UNVERIFIED";
            return e;
        }
        catch (Exception error) { Status="Gravity model rejected: "+error.Message; return null; }
    }
    void LateUpdate()
    {
        if (!controls || !controls.arm) return;
        var e=Evaluate(controls.arm.Angles());
        if(indicators==null && estimateLoads)
        {
            indicators=new Renderer[controls.arm.joints.Length];
            for(int i=0;i<indicators.Length;i++)
            {
                var marker=GameObject.CreatePrimitive(PrimitiveType.Sphere);marker.name="SIMULATION gravity warning / "+controls.arm.joints[i].rosName;
                Destroy(marker.GetComponent<Collider>());marker.transform.SetParent(controls.arm.joints[i].pivot,false);marker.transform.localScale=Vector3.one*.012f;
                indicators[i]=marker.GetComponent<Renderer>();
            }
        }
        if(indicators==null)return;
        if(properties==null)properties=new MaterialPropertyBlock();
        for(int i=0;i<indicators.Length;i++)
        {
            indicators[i].enabled=estimateLoads && GetComponent<TeleopWorkspaceView>().viewMode==TeleopWorkspaceView.ViewMode.TwinWithMiniCamera;
            bool overloaded=e!=null&&e.valid&&i<e.warningRatios.Length&&e.warningRatios[i]>1;
            var color=overloaded?new Color(1,.3f,.05f):new Color(.5f,.55f,.6f);
            properties.SetColor("_BaseColor",color);properties.SetColor("_Color",color);indicators[i].SetPropertyBlock(properties);
        }
    }
}
