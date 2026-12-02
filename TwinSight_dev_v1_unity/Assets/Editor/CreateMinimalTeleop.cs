using System;
using System.Linq;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;
using UnityEngine.UI;
using UnityEngine.XR.ARFoundation;
using Unity.Robotics.ROSTCPConnector;
using TwinSight.Teleoperation;

public static class CreateMinimalTeleop
{
    public const string ScenePath="Assets/Scenes/MinimalTeleop.unity";
    [MenuItem("TwinSight/Create minimal hardware teleop scene")]
    public static void Create()
    {
        if(System.IO.File.Exists(ScenePath)) throw new InvalidOperationException("Minimal scene already exists; open it rather than overwriting operator changes.");
        // Reuse the working tracked rig without copying the virtual environment.
        var source=SceneManager.GetSceneByPath("Assets/Scenes/ArmTeleopWorkspace.unity");
        bool alreadyOpen=source.IsValid() && source.isLoaded;
        if(!alreadyOpen)source=EditorSceneManager.OpenScene("Assets/Scenes/ArmTeleopWorkspace.unity",OpenSceneMode.Additive);
        var sourceRig=source.GetRootGameObjects().SelectMany(r=>r.GetComponentsInChildren<Transform>(true))
            .FirstOrDefault(t=>t.name=="XR Origin (XR Rig)")?.gameObject;
        if(!sourceRig) throw new InvalidOperationException("Existing XR rig missing");
        var scene=EditorSceneManager.NewScene(NewSceneSetup.EmptyScene,NewSceneMode.Additive);
        SceneManager.SetActiveScene(scene);
        var rig=UnityEngine.Object.Instantiate(sourceRig);
        rig.name="XR Origin (XR Rig)";
        SceneManager.MoveGameObjectToScene(rig,scene);
        if(!alreadyOpen)EditorSceneManager.CloseScene(source,true);
        rig.transform.SetPositionAndRotation(Vector3.zero,Quaternion.identity);
        // Locomotion moves the operator's virtual frame; it is not robot control.
        foreach(var behaviour in rig.GetComponentsInChildren<MonoBehaviour>(true))
            if(behaviour && (behaviour.GetType().Name.Contains("Locomotion") || behaviour.GetType().Name.Contains("MoveProvider") ||
                behaviour.GetType().Name.Contains("TurnProvider") || behaviour.GetType().Name.Contains("TeleportationProvider")))
                UnityEngine.Object.DestroyImmediate(behaviour);
        var head=rig.GetComponentInChildren<Camera>();
        head.tag="MainCamera";head.clearFlags=CameraClearFlags.SolidColor;head.backgroundColor=Color.clear;
        head.nearClipPlane=.05f;
        if(!head.GetComponent<ARCameraManager>())head.gameObject.AddComponent<ARCameraManager>();
        var session=new GameObject("Passthrough AR Session",typeof(ARSession),typeof(ARInputManager));
        var connection=UnityEngine.Object.Instantiate(Resources.Load<GameObject>("ROSConnectionPrefab"));
        connection.name="ROS Connection";
        var ros=connection.GetComponent<ROSConnection>();
        ros.RosIPAddress="192.168.149.1";ros.RosPort=10000;ros.ConnectOnStart=true;ros.ShowHud=false;
        var serialized=new SerializedObject(ros);
        serialized.FindProperty("listenForTFMessages").boolValue=false;serialized.ApplyModifiedPropertiesWithoutUndo();
        var root=new GameObject("Minimal teleoperation");
        var controls=root.AddComponent<MinimalTeleop>();
        controls.trackingSpace=rig.transform;
        controls.input=root.AddComponent<QuestControllerInput>();
        controls.input.allowDesktopInput=false;
        controls.input.rightController=rig.GetComponentsInChildren<Transform>(true).First(t=>t.name=="Right Controller");
        var prefab=AssetDatabase.LoadAssetAtPath<GameObject>(ImportRoboticArmCad.PrefabPath);
        if(!prefab)throw new InvalidOperationException("Existing CAD arm prefab missing; run TwinSight/Build CAD arm prefab first");
        var kinematics=(GameObject)PrefabUtility.InstantiatePrefab(prefab);
        kinematics.name="Arm kinematics (hidden; no twin synchronization)";
        kinematics.transform.SetParent(root.transform,false);
        kinematics.transform.localPosition=new Vector3(0,.18f,1);
        controls.arm=kinematics.GetComponent<ArmPreviewIK>();
        controls.arm.toolDirectionLocal=Vector3.forward;
        controls.arm.solveInPlayModeWithoutGrip=false;
        foreach(var renderer in kinematics.GetComponentsInChildren<Renderer>(true))renderer.enabled=false;
        foreach(var collider in kinematics.GetComponentsInChildren<Collider>(true))collider.enabled=false;
        // Existing CAD IK requires a target transform; it does not render it.
        controls.arm.target=new GameObject("Relative IK target").transform;
        controls.arm.target.SetParent(root.transform,false);
        controls.arm.target.SetPositionAndRotation(controls.arm.toolTip.position,controls.arm.toolTip.rotation);
        controls.explicitMock=false;controls.physicalGeometryConfirmed=false;
        var canvasObject=new GameObject("Minimal floating HUD",typeof(RectTransform),typeof(Canvas));
        canvasObject.transform.SetParent(head.transform,false);
        canvasObject.transform.localPosition=new Vector3(.36f,-.22f,1.2f);
        canvasObject.transform.localScale=Vector3.one*.00055f;
        var canvas=canvasObject.GetComponent<Canvas>();canvas.renderMode=RenderMode.WorldSpace;canvas.worldCamera=head;
        canvas.GetComponent<RectTransform>().sizeDelta=new Vector2(700,350);
        var textObject=new GameObject("Status",typeof(RectTransform),typeof(CanvasRenderer),typeof(Text));
        textObject.transform.SetParent(canvasObject.transform,false);
        var text=textObject.GetComponent<Text>();text.font=Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");
        text.fontSize=24;text.color=Color.white;text.alignment=TextAnchor.UpperLeft;
        text.rectTransform.sizeDelta=new Vector2(700,350);text.text="TwinSight | REAL HARDWARE\nMotion DISABLED";
        controls.hud=text;
        EditorSceneManager.SaveScene(scene,ScenePath);AssetDatabase.SaveAssets();
        Debug.Log("MINIMAL_TELEOP_CREATED "+ScenePath);
    }

    [MenuItem("TwinSight/Validate minimal hardware teleop")]
    public static void Validate()
    {
        var scene=SceneManager.GetSceneByPath(ScenePath);
        if(!scene.IsValid() || !scene.isLoaded) throw new InvalidOperationException("Open MinimalTeleop first");
        var roots=scene.GetRootGameObjects();
        var controls=roots.SelectMany(r=>r.GetComponentsInChildren<MinimalTeleop>(true)).Single();
        if(controls.explicitMock || controls.physicalGeometryConfirmed || controls.input.allowDesktopInput ||
            !controls.arm || !controls.input.rightController || !controls.trackingSpace || !controls.hud)
            throw new Exception("Default hardware scene must be real, gated, tracked and completely wired");
        if(roots.SelectMany(r=>r.GetComponentsInChildren<QuestArmTeleop>(true)).Any() ||
            roots.SelectMany(r=>r.GetComponentsInChildren<RosRobotTransport>(true)).Any())
            throw new Exception("Competing old workspace command route in minimal scene");
        foreach(var node in roots.SelectMany(r=>r.GetComponentsInChildren<Transform>(true)))
            if(GameObjectUtility.GetMonoBehavioursWithMissingScriptCount(node.gameObject)>0)throw new Exception("Missing script: "+node.name);
        ArmKinematicsChecks.Run();
        Debug.Log("MINIMAL_TELEOP_SCENE_VALIDATED: real default, disabled startup, original Quest input/CAD IK wired; live ROS and XR remain untested");
    }
}
