using System;
using System.IO;
using System.Linq;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.UI;
using Unity.Robotics.UrdfImporter.Control;

// Run once. All scene edits happen after copying, never in HighFaceCount.
public static class CreateArmWorkspace
{
    public const string ScenePath = "Assets/Scenes/ArmTeleopWorkspace.unity";

    [MenuItem("TwinSight/Create separate arm workspace")]
    public static void Create()
    {
        if (File.Exists(ScenePath)) throw new InvalidOperationException("Workspace already exists; refusing to overwrite it.");
        if (!AssetDatabase.CopyAsset("Assets/Scenes/HighFaceCount.unity", ScenePath))
            throw new InvalidOperationException("Could not copy the original scene.");
        var scene = EditorSceneManager.OpenScene(ScenePath);
        var robot = GameObject.Find("turbopi").transform;
        var rig = GameObject.Find("XR Origin (XR Rig)").transform;
        var head = Camera.main.transform;

        // The original has multiple input writers and a local physics simulation.
        // Only this copy uses the new single teleop component.
        foreach (var item in UnityEngine.Object.FindObjectsByType<MecanumTeleop>())
            UnityEngine.Object.DestroyImmediate(item);
        foreach (var item in UnityEngine.Object.FindObjectsByType<TurboPiTeleop>())
            UnityEngine.Object.DestroyImmediate(item);
        foreach (var item in UnityEngine.Object.FindObjectsByType<VRTurboPiTeleop>())
            UnityEngine.Object.DestroyImmediate(item);
        foreach (var item in robot.GetComponentsInChildren<Controller>()) UnityEngine.Object.DestroyImmediate(item);
        foreach (var body in robot.GetComponentsInChildren<ArticulationBody>())
        {
            body.useGravity = false;
            if (body.isRoot) body.immovable = true;
            var drive = body.xDrive;
            drive.targetVelocity = 0;
            body.xDrive = drive;
        }
        foreach (var collider in robot.GetComponentsInChildren<Collider>()) collider.enabled = false;
        // Keep the inherited track assets in this scene, but hide them for a clear workspace.
        foreach (string name in new[] { "Finn Le research thingy 2", "line_follower", "Track_Collision" })
        {
            var track = GameObject.Find(name);
            if (track) track.SetActive(false);
        }
        rig.SetPositionAndRotation(Vector3.zero, Quaternion.identity);
        robot.SetPositionAndRotation(new Vector3(0, 0.05f, 1.3f), Quaternion.identity);

        var workspace = new GameObject("Arm Teleop Workspace");
        var floor = GameObject.CreatePrimitive(PrimitiveType.Plane);
        floor.name = "Workspace floor";
        floor.transform.SetParent(workspace.transform);
        floor.transform.localScale = Vector3.one * 0.5f;
        floor.GetComponent<Renderer>().sharedMaterial = MaterialAsset("WorkspaceFloor", new Color(0.08f, 0.11f, 0.14f));
        var blue = MaterialAsset("ArmPreviewBlue", new Color(0.12f, 0.55f, 0.72f));
        var dark = MaterialAsset("ArmPreviewJoint", new Color(0.18f, 0.22f, 0.28f));
        var amber = MaterialAsset("ArmTargetAmber", new Color(1, 0.65f, 0.15f));

        var mount = new GameObject("Arm mount - PLACEHOLDER offset").transform;
        mount.SetParent(robot, false);
        mount.localPosition = new Vector3(0, 0.18f, 0);
        var arm = mount.gameObject.AddComponent<ArmPreviewIK>();
        string[] names = { "base_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint", "wrist_roll_joint", "gripper_joint" };
        float[] lows = { -0.5f, -0.35f, -0.4f, -0.35f, -0.5f, -0.15f };
        float[] highs = { 0.5f, 0.35f, 0.4f, 0.35f, 0.5f, 0.3f };
        float[] lengths = { 0.055f, 0.16f, 0.14f, 0.07f, 0.045f, 0.045f };
        arm.joints = new ArmPreviewIK.Joint[6];
        Transform parent = mount;
        for (int i = 0; i < 6; i++)
        {
            var pivot = new GameObject(names[i]).transform;
            pivot.SetParent(parent, false);
            if (i > 0) pivot.localPosition = Vector3.up * lengths[i - 1];
            arm.joints[i] = new ArmPreviewIK.Joint {
                rosName = names[i], pivot = pivot, minimumRad = lows[i], maximumRad = highs[i],
                axis = i == 0 || i >= 4 ? Vector3.up : Vector3.right,
                angleRad = i == 5 ? -0.1f : 0
            };
            Shape("Joint", PrimitiveType.Sphere, pivot, Vector3.zero, Vector3.one * 0.045f, dark);
            Shape("Link", PrimitiveType.Cylinder, pivot, Vector3.up * lengths[i] * 0.5f,
                new Vector3(0.023f, lengths[i] * 0.5f, 0.023f), blue);
            parent = pivot;
        }
        arm.toolTip = new GameObject("Tool tip").transform;
        arm.toolTip.SetParent(parent, false);
        arm.toolTip.localPosition = Vector3.up * lengths[5];
        Shape("Gripper finger L", PrimitiveType.Cube, parent, new Vector3(-0.025f, 0.045f, 0),
            new Vector3(0.01f, 0.06f, 0.025f), dark);
        Shape("Gripper finger R", PrimitiveType.Cube, parent, new Vector3(0.025f, 0.045f, 0),
            new Vector3(0.01f, 0.06f, 0.025f), dark);
        arm.ApplyAngles();
        var target = Shape("Arm target - move in Play mode to test IK", PrimitiveType.Sphere,
            workspace.transform, Vector3.zero, Vector3.one * 0.025f, amber);
        target.transform.position = arm.toolTip.position;
        arm.target = target.transform;

        var controls = workspace.AddComponent<QuestArmTeleop>();
        controls.arm = arm;
        controls.rightController = GameObject.Find("Right Controller").transform;
        controls.trackingSpace = rig;
        var video = UnityEngine.Object.FindAnyObjectByType<VRVideoFeed>();
        var canvas = video.GetComponent<Canvas>();
        canvas.renderMode = RenderMode.WorldSpace;
        canvas.worldCamera = Camera.main;
        canvas.transform.SetParent(workspace.transform, true);
        canvas.GetComponent<RectTransform>().sizeDelta = new Vector2(800, 600);
        var image = video.displayScreen.rectTransform;
        image.anchorMin = image.anchorMax = new Vector2(0.5f, 0.5f);
        image.anchoredPosition = Vector2.zero;
        image.sizeDelta = new Vector2(800, 600);
        canvas.transform.SetPositionAndRotation(head.TransformPoint(new Vector3(0.48f, -0.22f, 1.2f)), head.rotation);
        canvas.transform.localScale = Vector3.one * 0.0006f;

        var statusObject = new GameObject("Workspace status", typeof(RectTransform), typeof(CanvasRenderer), typeof(Text));
        statusObject.transform.SetParent(canvas.transform, false);
        var text = statusObject.GetComponent<Text>();
        text.font = Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");
        text.fontSize = 25;
        text.color = Color.white;
        text.alignment = TextAnchor.UpperLeft;
        text.text = "TWIN SIGHT / ARM WORKSPACE\nPreview only - hardware commands off\nPlaceholder arm - CAD geometry pending";
        text.rectTransform.sizeDelta = new Vector2(950, 180);
        text.rectTransform.anchoredPosition = new Vector2(75, 400);
        var view = workspace.AddComponent<TeleopWorkspaceView>();
        view.head = head;
        view.twin = robot;
        view.videoCanvas = canvas;
        view.videoImage = image;
        view.controls = controls;
        view.statusText = text;
        ConfigureCameraPlaceholder(view);

        ValidateIk(arm);
        EditorSceneManager.SaveScene(scene);
        AssetDatabase.SaveAssets();
        Debug.Log("ARM_WORKSPACE_CREATED " + ScenePath);
    }

    static Material MaterialAsset(string name, Color color)
    {
        const string folder = "Assets/Materials/ArmWorkspace";
        if (!AssetDatabase.IsValidFolder(folder)) AssetDatabase.CreateFolder("Assets/Materials", "ArmWorkspace");
        var material = new Material(Shader.Find("Universal Render Pipeline/Lit"));
        material.color = color;
        AssetDatabase.CreateAsset(material, folder + "/" + name + ".mat");
        return material;
    }

    static GameObject Shape(string name, PrimitiveType type, Transform parent, Vector3 position, Vector3 scale, Material material)
    {
        var item = GameObject.CreatePrimitive(type);
        item.name = name;
        item.transform.SetParent(parent, false);
        item.transform.localPosition = position;
        item.transform.localScale = scale;
        item.GetComponent<Renderer>().sharedMaterial = material;
        UnityEngine.Object.DestroyImmediate(item.GetComponent<Collider>());
        return item;
    }

    static void ValidateIk(ArmPreviewIK arm)
    {
        // Reach a target generated from known joint angles, then reject an unreachable target.
        arm.joints[0].angleRad = 0.2f;
        arm.joints[1].angleRad = 0.18f;
        arm.joints[2].angleRad = -0.1f;
        arm.ApplyAngles();
        arm.target.position = arm.toolTip.position;
        foreach (var joint in arm.joints) joint.angleRad = 0;
        arm.ApplyAngles();
        for (int i = 0; i < 10 && !arm.Reached; i++) arm.Solve();
        if (!arm.Reached) throw new Exception("IK did not reach a known reachable position.");
        if (arm.joints.Any(joint => joint.angleRad < joint.minimumRad || joint.angleRad > joint.maximumRad))
            throw new Exception("IK violated joint limits.");
        arm.target.position += Vector3.up * 5;
        if (arm.Solve()) throw new Exception("IK accepted an unreachable target.");
        foreach (var joint in arm.joints) joint.angleRad = joint.rosName == "gripper_joint" ? -0.1f : 0;
        arm.ApplyAngles();
        arm.target.position = arm.toolTip.position;
        Debug.Log("ARM_IK_CHECKS_PASSED reachable, unreachable, joint limits");
    }

    // Re-runnable without saving or recreating the scene.
    public static void ValidateAndPreview() { RemoteTeleopWorkspace.ValidateAndRender(); }

    static void ConfigureCameraPlaceholder(TeleopWorkspaceView view)
    {
        view.videoImage.GetComponent<RawImage>().color = new Color(0.025f, 0.035f, 0.045f);
        if (view.cameraPlaceholder) return;
        var item = new GameObject("Camera connection placeholder", typeof(RectTransform), typeof(CanvasRenderer), typeof(Text));
        item.transform.SetParent(view.videoCanvas.transform, false);
        var text = item.GetComponent<Text>();
        text.font = Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");
        text.fontSize = 28;
        text.alignment = TextAnchor.MiddleCenter;
        text.color = Color.white;
        text.text = "TURBOPI CAMERA\nWaiting for /image_raw/compressed";
        text.rectTransform.sizeDelta = new Vector2(760, 150);
        view.cameraPlaceholder = text;
    }

    public static void FinishAndValidate() { RemoteTeleopWorkspace.BuildAndValidate(); }
}
