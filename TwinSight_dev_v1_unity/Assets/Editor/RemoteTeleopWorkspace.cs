using System;
using System.IO;
using System.Linq;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.UI;
using TwinSight.Teleoperation;

public static class RemoteTeleopWorkspace
{
    public const string ScenePath = "Assets/Scenes/ArmTeleopWorkspace.unity";
    [MenuItem("TwinSight/Upgrade remote teleoperation workspace")]
    public static void Upgrade()
    {
        // Keep one editable schema as the source; Unity receives an exact packaged copy.
        string lifecycleSource = Path.GetFullPath(Path.Combine(Application.dataPath,
            "../../turbopi_ros2/ros2_ws/src/arm_control/config/arm_lifecycle.simulation.json"));
        Directory.CreateDirectory("Assets/Resources");
        File.Copy(lifecycleSource, "Assets/Resources/arm_lifecycle.simulation.json", true);
        AssetDatabase.ImportAsset("Assets/Resources/arm_lifecycle.simulation.json");
        if (!File.Exists(ScenePath)) CreateArmWorkspace.Create();
        var scene = EditorSceneManager.OpenScene(ScenePath);
        var controls = UnityEngine.Object.FindAnyObjectByType<QuestArmTeleop>();
        var view = UnityEngine.Object.FindAnyObjectByType<TeleopWorkspaceView>();
        if (!controls || !view) throw new Exception("Secondary workspace is missing its coordinator.");
        var robot = GameObject.Find("turbopi").transform;
        var rig = GameObject.Find("XR Origin (XR Rig)").transform;
        var oldArm = controls.arm;
        if (oldArm) UnityEngine.Object.DestroyImmediate(oldArm.gameObject);
        if (controls.reportedArm) UnityEngine.Object.DestroyImmediate(controls.reportedArm.gameObject);
        foreach (var old in UnityEngine.Object.FindObjectsByType<VRVideoFeed>()) UnityEngine.Object.DestroyImmediate(old);
        foreach (var old in UnityEngine.Object.FindObjectsByType<TwinOrientation>()) UnityEngine.Object.DestroyImmediate(old);
        // This workspace renders reported state; physics and importer keyboard drivers must not fight it.
        foreach (var component in robot.GetComponentsInChildren<MonoBehaviour>(true))
            if (component && component.GetType().Namespace != null && component.GetType().Namespace.StartsWith("Unity.Robotics.UrdfImporter"))
                UnityEngine.Object.DestroyImmediate(component);
        foreach (var body in robot.GetComponentsInChildren<ArticulationBody>(true).Reverse())
            UnityEngine.Object.DestroyImmediate(body);
        foreach (var collider in robot.GetComponentsInChildren<Collider>(true)) collider.enabled = false;
        var prefab = ImportRoboticArmCad.BuildPrefab();
        var report = (GameObject)PrefabUtility.InstantiatePrefab(prefab);
        report.name = "CAD arm / REPORTED (source labeled in panel)";
        report.transform.SetParent(robot, false);
        // No mounting adapter supplied. This is a layout offset, explicitly unverified.
        report.transform.localPosition = new Vector3(0, .18f, 0);
        var command = (GameObject)PrefabUtility.InstantiatePrefab(prefab);
        command.name = "CAD arm / COMMANDED ghost";
        command.transform.SetParent(robot, false);
        command.transform.localPosition = report.transform.localPosition;
        controls.arm = command.GetComponent<ArmPreviewIK>();
        controls.reportedArm = report.GetComponent<ArmPreviewIK>();
        controls.arm.toolDirectionLocal = controls.reportedArm.toolDirectionLocal = Vector3.forward;
        var target = GameObject.Find("Arm target - move in Play mode to test IK");
        if (!target) target = GameObject.CreatePrimitive(PrimitiveType.Sphere);
        target.name = "Arm target - move in Play mode to test IK";
        target.transform.SetParent(controls.transform, true);
        target.transform.localScale = Vector3.one * .015f;
        target.transform.SetPositionAndRotation(controls.arm.toolTip.position, controls.arm.toolTip.rotation);
        if (target.GetComponent<Collider>()) UnityEngine.Object.DestroyImmediate(target.GetComponent<Collider>());
        controls.arm.target = target.transform;
        controls.reportedArm.target = target.transform;
        ConfigureGhost(command);
        controls.twin = robot; controls.trackingSpace = rig;
        controls.rightController = GameObject.Find("Right Controller").transform;
        controls.output = QuestArmTeleop.ArmOutput.OfflineSimulation;
        controls.geometryAndCalibrationConfirmed = false;
        controls.offlineTransport = controls.GetComponent<OfflineRobotTransport>();
        if (!controls.offlineTransport) controls.offlineTransport = controls.gameObject.AddComponent<OfflineRobotTransport>();
        controls.rosTransport = controls.GetComponent<RosRobotTransport>();
        if (!controls.rosTransport) controls.rosTransport = controls.gameObject.AddComponent<RosRobotTransport>();
        controls.offlineTransport.simulateDisconnected = controls.offlineTransport.simulateStaleFeedback = controls.offlineTransport.simulateFault = false;
        var input = controls.GetComponent<QuestControllerInput>();
        if (!input) input = controls.gameObject.AddComponent<QuestControllerInput>();
        input.rightController = controls.rightController;
        controls.inputSource = input;
        var feed = controls.GetComponent<WorkspaceCameraFeed>();
        if (!feed) feed = controls.gameObject.AddComponent<WorkspaceCameraFeed>();
        feed.displayScreen = view.videoImage.GetComponent<RawImage>();
        feed.simulationRobot = robot; feed.offlineSource = true; feed.clocksSynchronized = false;
        if (!feed.simulationCamera)
        {
            var cameraObject = new GameObject("SIMULATED robot camera (not calibrated)");
            cameraObject.transform.SetParent(robot, false);
            cameraObject.transform.localPosition = new Vector3(0, .15f, .08f);
            feed.simulationCamera = cameraObject.AddComponent<Camera>();
        }
        feed.simulationCamera.enabled = false;
        feed.simulationCamera.nearClipPlane = .015f;
        feed.simulationCamera.fieldOfView = 70;
        feed.simulationCamera.cullingMask &= ~(1 << 5);
        view.cameraFeed = feed; view.controls = controls; view.twin = robot;
        view.Configure();
        ConfigureCollisions(controls.arm, robot, report);
        controls.reportedArm.checkSelfCollision = controls.reportedArm.checkBaseCollision = false;
        var visuals = controls.GetComponent<WorkspaceMotionVisuals>();
        if (!visuals) visuals = controls.gameObject.AddComponent<WorkspaceMotionVisuals>();
        visuals.controls = controls; visuals.view = view;
        var gravity = controls.GetComponent<WorkspaceGravityWarnings>();
        if (!gravity) gravity = controls.gameObject.AddComponent<WorkspaceGravityWarnings>();
        gravity.controls = controls;
        gravity.loadModel = AssetDatabase.LoadAssetAtPath<TextAsset>("Assets/Teleoperation/Gravity/arm_load_model.runtime.json");
        gravity.estimateLoads = gravity.restrictSimulationCandidates = false;
        EditorSceneManager.SaveScene(scene); AssetDatabase.SaveAssets();
        ValidateScene();
        Debug.Log("REMOTE_WORKSPACE_UPGRADED CAD reported/commanded, offline transport, configurable Quest input, camera/UI, provisional collision bounds");
    }

    static void ConfigureCollisions(ArmPreviewIK arm, Transform robot, GameObject report)
    {
        // Broad-phase proxies from the CAD link spacing and TurboPi renderer bounds.
        // Physical collision clearances and mount exclusions still require commissioning.
        float shortest = float.PositiveInfinity;
        for (int i = 1; i < 5; i++) shortest = Mathf.Min(shortest, Vector3.Distance(arm.joints[i-1].pivot.position, arm.joints[i].pivot.position));
        arm.capsuleRadiusMetres = Mathf.Min(.008f, shortest * .15f);
        arm.checkSelfCollision = true;
        arm.ignoredSelfCollisionPairs = new [] { new Vector2Int(0,2), new Vector2Int(2,4) };
        var renderers = robot.GetComponentsInChildren<Renderer>(true).Where(r => !r.transform.IsChildOf(arm.transform) && !r.transform.IsChildOf(report.transform)).ToArray();
        Bounds bounds = new Bounds(Vector3.zero, Vector3.zero);
        bool first = true;
        foreach (var renderer in renderers)
        {
            Bounds world = renderer.bounds;
            for (int x = -1; x <= 1; x += 2) for (int y = -1; y <= 1; y += 2) for (int z = -1; z <= 1; z += 2)
            {
                Vector3 point = robot.InverseTransformPoint(world.center + Vector3.Scale(world.extents, new Vector3(x,y,z)));
                if (first) { bounds = new Bounds(point, Vector3.zero); first = false; } else bounds.Encapsulate(point);
            }
        }
        arm.baseCollisionFrame = robot; arm.baseBoundsLocal = bounds;
        arm.baseCollisionFirstSegment = 1;
        arm.checkBaseCollision = !first && bounds.size.sqrMagnitude > 0;
    }

    static void ConfigureGhost(GameObject command)
    {
        const string path = "Assets/Materials/ArmWorkspace/CommandGhost.mat";
        var material = AssetDatabase.LoadAssetAtPath<Material>(path);
        if (!material)
        {
            material = new Material(Shader.Find("Universal Render Pipeline/Lit"));
            material.SetColor("_BaseColor", new Color(1, .65f, .12f, .18f));
            material.SetFloat("_Surface", 1); material.SetFloat("_SrcBlend", (float)BlendMode.SrcAlpha);
            material.SetFloat("_DstBlend", (float)BlendMode.OneMinusSrcAlpha); material.SetFloat("_ZWrite", 0);
            material.EnableKeyword("_SURFACE_TYPE_TRANSPARENT"); material.renderQueue = 3000;
            AssetDatabase.CreateAsset(material, path);
        }
        foreach (var renderer in command.GetComponentsInChildren<Renderer>())
        { renderer.sharedMaterial = material; renderer.shadowCastingMode = ShadowCastingMode.Off; }
    }

    public static void ValidateScene()
    {
        var controls = UnityEngine.Object.FindAnyObjectByType<QuestArmTeleop>();
        if (!controls || !controls.arm || !controls.reportedArm || controls.arm == controls.reportedArm ||
            !controls.inputSource || !controls.twin || !controls.trackingSpace)
            throw new Exception("Missing or shared commanded/reported workspace references.");
        if (controls.output != QuestArmTeleop.ArmOutput.OfflineSimulation || controls.geometryAndCalibrationConfirmed)
            throw new Exception("Saved workspace must default to unverified offline simulation.");
        if (UnityEngine.Object.FindObjectsByType<VRVideoFeed>().Length != 0 || UnityEngine.Object.FindObjectsByType<TwinOrientation>().Length != 0)
            throw new Exception("Original ROS subscribers must not run in the offline workspace.");
        foreach (var root in controls.gameObject.scene.GetRootGameObjects())
            foreach (var node in root.GetComponentsInChildren<Transform>(true))
                if (GameObjectUtility.GetMonoBehavioursWithMissingScriptCount(node.gameObject) > 0) throw new Exception("Missing script on " + node.name);
        if (!controls.arm.SetAngles(new double[6]) || !controls.reportedArm.SetAngles(new double[6]))
            throw new Exception("CAD zero pose configuration failed.");
        if (Vector3.Distance(controls.arm.toolTip.position, controls.reportedArm.toolTip.position) > .00001f)
            throw new Exception("Commanded/reported CAD placement mismatch.");
        WorkspaceUiChecks.ValidateScene();
        Debug.Log("REMOTE_WORKSPACE_SCENE_CHECKS_PASSED");
    }

    public static void ValidateAndRender()
    {
        EditorSceneManager.OpenScene(ScenePath);
        ValidateScene(); ArmKinematicsChecks.Run(); GravityChecks.Run(); LifecycleChecks.Run();
        var controls = UnityEngine.Object.FindAnyObjectByType<QuestArmTeleop>();
        var temp = new GameObject("Temporary review camera");
        var camera = temp.AddComponent<Camera>();
        camera.transform.position = controls.twin.position + new Vector3(.85f, .65f, -.85f);
        camera.transform.LookAt(controls.twin.position + new Vector3(0,.25f,.12f));
        camera.nearClipPlane = .01f; camera.fieldOfView = 45;
        var texture = new RenderTexture(1280,960,24);
        var image = new Texture2D(1280,960,TextureFormat.RGB24,false);
        var previous = RenderTexture.active;
        bool async = ShaderUtil.allowAsyncCompilation;
        try
        {
            ShaderUtil.allowAsyncCompilation = false;
            var request = new UnityEngine.Rendering.Universal.UniversalRenderPipeline.SingleCameraRequest { destination = texture };
            RenderPipeline.SubmitRenderRequest(camera, request); RenderPipeline.SubmitRenderRequest(camera, request);
            RenderTexture.active = texture; image.ReadPixels(new Rect(0,0,1280,960),0,0); image.Apply();
            File.WriteAllBytes("Library/RemoteTeleopPreview.png", image.EncodeToPNG());
        }
        finally
        {
            RenderTexture.active = previous; ShaderUtil.allowAsyncCompilation = async;
            texture.Release(); UnityEngine.Object.DestroyImmediate(texture);
            UnityEngine.Object.DestroyImmediate(image); UnityEngine.Object.DestroyImmediate(temp);
        }
        Debug.Log("REMOTE_TELEOP_EDIT_VALIDATION_PASSED");
    }
    public static void BuildAndValidate() { Upgrade(); ValidateAndRender(); }
}
