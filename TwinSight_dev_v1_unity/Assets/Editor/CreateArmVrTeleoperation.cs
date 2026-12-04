using System;
using System.IO;
using System.Linq;
using TwinSight.Teleoperation;
using Unity.Robotics.ROSTCPConnector;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;
using UnityEngine.UI;
using Object = UnityEngine.Object;

public static class CreateArmVrTeleoperation
{
    public const string ScenePath = "Assets/Scenes/ArmVRTeleoperation.unity";
    const string RigScene = "Assets/Scenes/MinimalTeleop.unity";
    static readonly string[] Captions = { "LOCAL SIM", "ROS MOCK", "REAL", "Connect", "Disconnect",
        "Arm Motors ON", "All Hold", "Stop All", "Return to Cradle", "Reset Fault", "Confirm path clear",
        "Wheel Motors ON", "Next saved pose", "Play selected pose", "Use Cartesian", "Sensitivity", "Diagnostics", "Local profile" };

    [MenuItem("TwinSight/Play VR arm teleoperation")]
    public static void Play()
    {
        if (EditorApplication.isPlayingOrWillChangePlaymode ||
            !EditorSceneManager.SaveCurrentModifiedScenesIfUserWantsTo()) return;
        EditorSceneManager.OpenScene(ScenePath, OpenSceneMode.Single);
        EditorApplication.ExecuteMenuItem("Window/General/Game");
        EditorApplication.EnterPlaymode();
    }

    // Build from the version-controlled rig and CAD assets. Existing scenes are only read.
    public static void Create()
    {
        if (File.Exists(ScenePath)) throw new InvalidOperationException("VR arm scene already exists.");
        if (!Application.isBatchMode && !EditorSceneManager.SaveCurrentModifiedScenesIfUserWantsTo()) return;
        var source = EditorSceneManager.OpenScene(RigScene, OpenSceneMode.Single);
        var sourceRig = source.GetRootGameObjects().Single(root => root.name == "XR Origin (XR Rig)");
        var scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Additive);
        SceneManager.SetActiveScene(scene);
        var rig = Object.Instantiate(sourceRig);
        rig.name = sourceRig.name;
        if (rig.scene != scene) SceneManager.MoveGameObjectToScene(rig, scene);
        EditorSceneManager.CloseScene(source, true);
        var head = rig.GetComponentInChildren<Camera>(true);
        var left = NamedChild(rig.transform, "Left Controller");
        var right = NamedChild(rig.transform, "Right Controller");
        var legacyHud = rig.GetComponentsInChildren<Transform>(true).FirstOrDefault(item => item.name == "Minimal floating HUD");
        if (legacyHud) Object.DestroyImmediate(legacyHud.gameObject);
        head.tag = "MainCamera";
        head.nearClipPlane = .04f;
        head.clearFlags = CameraClearFlags.SolidColor;
        head.backgroundColor = new Color(.12f, .16f, .22f);
        foreach (var component in rig.GetComponentsInChildren<MonoBehaviour>(true))
        {
            if (!component) continue;
            var name = component.GetType().Name;
            if (name.StartsWith("AR", StringComparison.Ordinal) || name.Contains("Locomotion") ||
                name.EndsWith("Interactor", StringComparison.Ordinal) || name.Contains("MoveProvider") ||
                name.Contains("TurnProvider") || name.Contains("Teleportation") || name.Contains("LineVisual"))
                Object.DestroyImmediate(component);
        }
        var main = new GameObject("Direct joint VR arm");
        var vr = main.AddComponent<ArmVrTeleoperation>();
        vr.headset = head;
        vr.input = main.AddComponent<QuestControllerInput>();
        vr.input.allowDesktopInput = false;
        vr.input.requireLiveArmPose = true;
        vr.input.rightController = right;
        var shared = main.AddComponent<ArmIntegrationDesktop>();
        shared.vrInterface = true;
        vr.ros = shared;
        var connector = (GameObject)PrefabUtility.InstantiatePrefab(Resources.Load<GameObject>("ROSConnectionPrefab"), scene);
        connector.name = "ROS-TCP (explicit connect only)";
        shared.connection = connector.GetComponent<ROSConnection>();
        shared.connection.ConnectOnStart = false;
        shared.connection.RosIPAddress = shared.robotIp = "192.168.149.1";
        shared.connection.RosPort = shared.tcpPort = 10000;
        shared.connection.ShowHud = false;
        var serialized = new SerializedObject(shared.connection);
        serialized.FindProperty("listenForTFMessages").boolValue = false;
        serialized.ApplyModifiedPropertiesWithoutUndo();
        var prefab = AssetDatabase.LoadAssetAtPath<GameObject>("Assets/RoboticArmCAD/ArmIntegrationTwin.prefab");
        var twin = (GameObject)PrefabUtility.InstantiatePrefab(prefab, scene);
        twin.transform.position = new Vector3(-.38f, .12f, 1.4f);
        vr.twin = shared.twin = twin.GetComponent<ArmTwinPulseView>();

        var floor = AssetDatabase.LoadAssetAtPath<Material>("Assets/Materials/ArmWorkspace/WorkspaceFloor.mat");
        var blue = AssetDatabase.LoadAssetAtPath<Material>("Assets/Materials/ArmWorkspace/ArmPreviewBlue.mat");
        var amber = AssetDatabase.LoadAssetAtPath<Material>("Assets/Materials/ArmWorkspace/ArmTargetAmber.mat");
        Primitive("Floor", PrimitiveType.Cube, Vector3.down * .06f, new Vector3(5, .1f, 5), floor);
        vr.chassisDeck = Primitive("TurboPi chassis proxy", PrimitiveType.Cube, new Vector3(-.38f, .075f, 1.4f),
            new Vector3(.24f, .09f, .26f), blue).transform;
        Axis(vr.twin.RobotBase, Vector3.forward, "X forward", new Color(1, .45f, .36f), amber);
        Axis(vr.twin.RobotBase, Vector3.left, "Y left", new Color(.5f, 1, .54f), blue);
        Axis(vr.twin.RobotBase, Vector3.up, "Z up", new Color(.46f, .72f, 1), blue);
        vr.tcpMarker = Primitive("Estimated TCP", PrimitiveType.Sphere, Vector3.zero, Vector3.one*.024f, amber).transform;
        var tcpLabel = new GameObject("TCP").AddComponent<TextMesh>();
        tcpLabel.transform.SetParent(vr.tcpMarker, false);
        tcpLabel.transform.localPosition = Vector3.up * .9f;
        tcpLabel.characterSize = 1.1f;
        tcpLabel.fontSize = 42;
        tcpLabel.text = "TCP";
        vr.tcpMarker.gameObject.SetActive(false);
        ControllerMark(left, "Left tracking marker", floor);
        ControllerMark(right, "Right tracking marker", blue);
        vr.pointer = new GameObject("Right panel pointer").AddComponent<LineRenderer>();
        vr.pointer.useWorldSpace = true;
        vr.pointer.positionCount = 2;
        vr.pointer.startWidth = vr.pointer.endWidth = .003f;
        vr.pointer.sharedMaterial = blue;
        vr.pointer.enabled = false;
        Light directional = new GameObject("Key light").AddComponent<Light>();
        directional.type = LightType.Directional;
        directional.intensity = 2.1f;
        directional.transform.rotation = Quaternion.Euler(48, -32, 0);
        Panel(vr);
        EditorSceneManager.SaveScene(scene, ScenePath);
        Validate();
        Debug.Log("ARM_VR_SCENE_CREATED");
    }

    static Transform NamedChild(Transform parent, string name) =>
        parent.GetComponentsInChildren<Transform>(true).Single(item => item.name == name);

    static GameObject Primitive(string name, PrimitiveType type, Vector3 position, Vector3 scale, Material material)
    {
        GameObject item = GameObject.CreatePrimitive(type);
        item.name = name;
        item.transform.SetPositionAndRotation(position, Quaternion.identity);
        item.transform.localScale = scale;
        Object.DestroyImmediate(item.GetComponent<Collider>());
        if (material) item.GetComponent<Renderer>().sharedMaterial = material;
        return item;
    }

    static void ControllerMark(Transform parent, string name, Material material)
    {
        var marker = Primitive(name, PrimitiveType.Sphere, Vector3.zero, Vector3.one, material);
        marker.transform.SetParent(parent, false);
        marker.transform.localScale = Vector3.one * .045f;
    }

    static void Axis(Transform robot, Vector3 direction, string title, Color color, Material material)
    {
        var axis = Primitive(title, PrimitiveType.Cube, Vector3.zero, Vector3.one, material);
        axis.transform.SetParent(robot, false);
        axis.transform.localPosition = direction * .075f;
        axis.transform.localRotation = Quaternion.FromToRotation(Vector3.up, direction);
        axis.transform.localScale = new Vector3(.007f, .15f, .007f);
        var text = new GameObject(title + " label").AddComponent<TextMesh>();
        text.text = title;
        text.color = color;
        text.fontSize = 44;
        text.characterSize = .045f;
        text.transform.SetParent(robot, false);
        text.transform.localPosition = direction * .17f + Vector3.up * .01f;
    }

    static void Panel(ArmVrTeleoperation vr)
    {
        var panel = new GameObject("VR status and controls", typeof(RectTransform), typeof(Canvas), typeof(Image));
        var rect = panel.GetComponent<RectTransform>();
        rect.sizeDelta = new Vector2(760, 950);
        rect.position = new Vector3(.49f, 1.46f, 1.58f);
        rect.localScale = Vector3.one*.00113f;
        var canvas = panel.GetComponent<Canvas>();
        canvas.renderMode = RenderMode.WorldSpace;
        canvas.worldCamera = vr.headset;
        panel.GetComponent<Image>().color = new Color(.035f, .07f, .105f, .96f);
        vr.hud = Label(rect, new Vector2(0, 155), new Vector2(708, 510), 26, TextAnchor.UpperLeft);
        vr.hud.text = "TwinSight VR · Select mode";
        vr.buttons = new Button[Captions.Length];
        for (int i = 0; i < Captions.Length; i++)
        {
            var item = new GameObject(Captions[i], typeof(RectTransform), typeof(Image), typeof(Button));
            var buttonRect = item.GetComponent<RectTransform>();
            buttonRect.SetParent(rect, false);
            buttonRect.anchoredPosition = new Vector2((i % 3 - 1) * 240, -116 - i/3 * 64);
            buttonRect.sizeDelta = new Vector2(228, 55);
            var image = item.GetComponent<Image>();
            image.color = i == (int)ArmVrTeleoperation.Action.Stop ?
                new Color(.52f, .19f, .2f) : new Color(.16f, .32f, .43f);
            var button = item.GetComponent<Button>();
            button.targetGraphic = image;
            vr.buttons[i] = button;
            Label(buttonRect, Vector2.zero, buttonRect.sizeDelta, 23, TextAnchor.MiddleCenter).text = Captions[i];
        }
    }

    static Text Label(RectTransform parent, Vector2 position, Vector2 size, int fontSize, TextAnchor alignment)
    {
        var text = new GameObject("Label", typeof(RectTransform), typeof(Text)).GetComponent<Text>();
        text.rectTransform.SetParent(parent, false);
        text.rectTransform.sizeDelta = size;
        text.rectTransform.anchoredPosition = position;
        text.font = Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");
        text.fontSize = fontSize;
        text.color = Color.white;
        text.alignment = alignment;
        text.raycastTarget = false;
        return text;
    }

    [MenuItem("TwinSight/Validate VR arm teleoperation")]
    public static void Validate()
    {
        var scene = SceneManager.GetSceneByPath(ScenePath);
        if (!scene.isLoaded) scene = EditorSceneManager.OpenScene(ScenePath, OpenSceneMode.Additive);
        var roots = scene.GetRootGameObjects();
        var vr = roots.SelectMany(root => root.GetComponentsInChildren<ArmVrTeleoperation>(true)).Single();
        if (!vr.input.rightController || !vr.headset || !vr.chassisDeck ||
            vr.input.allowDesktopInput || !vr.input.requireLiveArmPose || !vr.ros.vrInterface ||
            vr.ros.connection.ConnectOnStart ||
            (vr.buttons.Length != Captions.Length && vr.buttons.Length != (int)ArmVrTeleoperation.Action.Cartesian &&
             vr.buttons.Length != (int)ArmVrTeleoperation.Action.NextPose &&
             vr.buttons.Length != (int)ArmVrTeleoperation.Action.ChassisEnable) ||
            !ArmForwardKinematics.TryExtract(vr.twin, out _, out _))
            throw new InvalidOperationException("VR arm scene wiring is invalid.");
        if (roots.SelectMany(root => root.GetComponentsInChildren<MonoBehaviour>(true)).Any(
            script => script is MinimalTeleop || script is QuestArmTeleop || script is RosRobotTransport))
            throw new InvalidOperationException("Conflicting ROS movement component in arm-only scene.");
        foreach (var item in roots.SelectMany(root => root.GetComponentsInChildren<Transform>(true)))
        {
            if (item.name == "Minimal floating HUD") throw new InvalidOperationException("A legacy HUD was copied from the XR source.");
            if (GameObjectUtility.GetMonoBehavioursWithMissingScriptCount(item.gameObject) != 0)
                throw new InvalidOperationException("Missing script on " + item.name);
        }
        ValidateMapping();
        ValidateDifferential(vr.twin);
        var virtualLimits = new double[] { 3000, 2500, 3000, 3000, 3000, 1500 };
        if (!vr.virtualMaximum.SequenceEqual(virtualLimits))
            throw new InvalidOperationException("VR demonstration scene virtual ranges changed.");
        var expanded = new ArmVrSimulation(vr.virtualMinimum, vr.virtualMaximum, vr.virtualGripperCradle);
        if (expanded.Commanded[5] != 1000 || vr.settings.wristGain != new Vector2(2.5f, 5f))
            throw new InvalidOperationException("Incorrect scene gripper cradle or wrist gains.");
        expanded.Enable();
        expanded.SetGripper(true, 1500);
        expanded.HoldSpatial();
        for (int tick = 0; tick < 450; tick++) expanded.Tick(.05f);
        if (Math.Abs(expanded.Commanded[5] - 1500) > .001)
            throw new InvalidOperationException("Grip release prevented gripper motion.");
        expanded.SetTarget(virtualLimits);
        for (int tick = 0; tick < 800; tick++) expanded.Tick(.05f);
        if (!expanded.Commanded.SequenceEqual(virtualLimits))
            throw new InvalidOperationException("Local simulation did not reach its configured limits.");
        var modes = new ArmVrSubsystemModes();
        if (modes.Enable(VrSubsystemMode.COMBINED, true, true) ||
            !modes.Enable(VrSubsystemMode.ARM_ONLY, true, true) ||
            modes.Enable(VrSubsystemMode.DRIVE_ONLY, true, true))
            throw new InvalidOperationException("Local mode manager accepted concurrent movement.");
        modes.Hold();
        if (modes.Enable(VrSubsystemMode.DRIVE_ONLY, false, true) ||
            !modes.Enable(VrSubsystemMode.DRIVE_ONLY, true, true))
            throw new InvalidOperationException("Local drive did not require a confirmed arm hold.");
        modes.TrackDrive(Vector3.right, .02f);
        float travel = modes.ChassisDistance;
        modes.ReleaseDriveGrip();
        modes.TrackDrive(Vector3.zero, .02f);
        if (travel <= 0 || modes.ChassisDistance != travel || modes.ChassisVelocity != Vector3.zero ||
            modes.Mode != VrSubsystemMode.DRIVE_ONLY)
            throw new InvalidOperationException("Left grip release did not stop the chassis while retaining drive permission.");
        modes.Hold();
        if (modes.ChassisVelocity != Vector3.zero || modes.Mode != VrSubsystemMode.ALL_HOLD)
            throw new InvalidOperationException("Local stop failed to zero chassis motion.");
        Debug.Log("ARM_VR_SUBSYSTEM_MODES_VALIDATED");
        Debug.Log("ARM_VR_SCENE_VALIDATED");
    }

    static void ValidateMapping()
    {
        var min = new double[] { 1000, 1000, 1500, 1500, 1000, 1000 };
        var max = new double[] { 2000, 1500, 2000, 2000, 2000, 1500 };
        var source = new double[] { 1500, 1250, 1720, 1730, 1500, 1290 };
        var map = new ArmVrJointMapping();
        var settings = new ArmVrJointSettings();
        var pulses = new double[6];
        if (!map.Capture(Pose.identity, Quaternion.identity, .6f, source) ||
            !map.Sample(Pose.identity, .6f, settings, min, max, .02f, pulses) || !pulses.SequenceEqual(source))
            throw new InvalidOperationException("Grip engagement moved a joint or gripper.");
        var small = new Pose(Vector3.one*.001f, Quaternion.Euler(.2f, 0, .2f));
        if (!map.Sample(small, .61f, settings, min, max, .02f, pulses) || !pulses.SequenceEqual(source))
            throw new InvalidOperationException("VR dead zone failed.");
        var gesture = new Pose(new Vector3(.04f, .05f, .03f), Quaternion.Euler(14, 0, 12));
        map.Sample(gesture, .8f, settings, min, max, .02f, pulses);
        if (pulses.Take(5).Where((p, i) => p <= source[i]).Any() || pulses[0] >= 1521 || pulses[5] != source[5])
            throw new InvalidOperationException("Translation, relative wrist or gripper isolation failed.");
        var configured = new ArmVrJointMapping();
        var configuredPulses = new double[6];
        configured.Capture(Pose.identity, Quaternion.identity, .6f, source);
        if (!configured.Sample(gesture, .8f, settings, min, max, .02f, configuredPulses, configuredRollGain: 10) ||
            configuredPulses[4] <= pulses[4] ||
            configuredPulses.Where((pulse, channel) => channel != 4 && pulse != pulses[channel]).Any())
            throw new InvalidOperationException("ROS wrist gain must affect only CH4.");
        foreach (double open in new double[] { 1000, 2500 })
        {
            var gripper = new ArmVrGripper();
            if (gripper.Sample(0, 1500, 1500, open, out _) || gripper.Sample(.01f, 1500, 1500, open, out _))
                throw new InvalidOperationException("Gripper moved before deliberate trigger input.");
            gripper.Sample(.25f, 1500, 1500, open, out _);
            foreach (float pressure in new[] { 0f, .25f, .5f, .75f, 1f })
            {
                double expected = open + (1500 - open) * pressure;
                if (!gripper.Sample(pressure, expected, 1500, open, out double pulse) || pulse != expected ||
                    ArmTwinPulseView.OpeningForPulse(pulse, open, 1500) != 1f - pressure)
                    throw new InvalidOperationException("Absolute trigger or estimated jaw opening failed.");
            }
            gripper.Reset();
            if (gripper.Sample(0, 1500, 1500, open, out _))
                throw new InvalidOperationException("Reset gripper input resumed movement.");
        }
        map.Release();
        if (map.Sample(gesture, .8f, settings, min, max, .02f, pulses))
            throw new InvalidOperationException("Released grip still generated motion.");
        map.Capture(gesture, Quaternion.identity, .8f, source);
        map.Sample(gesture, .8f, settings, min, max, .02f, pulses);
        if (!pulses.SequenceEqual(source)) throw new InvalidOperationException("Recenter did not preserve the commanded reference.");
        var jump = new Pose(Vector3.one*2, Quaternion.identity);
        if (map.Sample(jump, 1, settings, min, max, .02f, pulses) || map.Captured ||
            map.Capture(Pose.identity, Quaternion.identity, float.NaN, source))
            throw new InvalidOperationException("Rejected tracking sample retained a reference.");
        settings.translationGain.x = -10000;
        settings.smoothingSeconds = 0;
        var narrow = (double[])min.Clone();
        narrow[0] = 1492;
        map.Capture(Pose.identity, Quaternion.identity, 0, source);
        map.Sample(gesture, 1, settings, narrow, max, .02f, pulses);
        if (pulses[0] != narrow[0] || pulses[5] > max[5])
            throw new InvalidOperationException("Signed or bounded servo mapping failed.");
        var simulation = new ArmVrSimulation(min, max);
        simulation.SetTarget(source);
        simulation.Tick(.05f);
        if (!simulation.Commanded.All(value => value == 1500))
            throw new InvalidOperationException("Local simulation moved on startup.");
        simulation.Enable();
        simulation.SetTarget(source);
        for (int i = 0; i < 120; i++) simulation.Tick(.02f);
        simulation.Hold();
        var held = (double[])simulation.Commanded.Clone();
        for (int i = 0; i < 30; i++) simulation.Tick(.02f);
        if (!held.SequenceEqual(simulation.Commanded) || held.All(value => value == 1500))
            throw new InvalidOperationException("Local simulation hold failed.");
        simulation.Return();
        for (int i = 0; i < 1000 && simulation.Returning; i++) simulation.Tick(.02f);
        if (!simulation.Enabled || simulation.Returning || simulation.Commanded.Any(value => Math.Abs(value-1500) > .0001))
            throw new InvalidOperationException("Local cradle did not settle and retain control.");
        simulation.Disable();
        if (simulation.Play(held)) throw new InvalidOperationException("Disabled simulator accepted playback.");
        simulation.Enable();
        if (!simulation.Play(held)) throw new InvalidOperationException("Local taught playback was rejected.");
        for (int i = 0; i < 1000 && simulation.Playing; i++) simulation.Tick(.02f);
        if (simulation.Playing || !simulation.Commanded.SequenceEqual(held))
            throw new InvalidOperationException("Local playback did not reach the taught pose.");
        Debug.Log("ARM_VR_MAPPING_AND_SIMULATION_VALIDATED");
    }

    static void ValidateDifferential(ArmTwinPulseView twin)
    {
        for (int i = 0; i < 50; i++)
        {
            if (ArmVrJointMapping.Grip(false, .43f, .45f, .25f) ||
                !ArmVrJointMapping.Grip(false, .48f, .45f, .25f) ||
                !ArmVrJointMapping.Grip(true, .30f, .45f, .25f) ||
                ArmVrJointMapping.Grip(true, .20f, .45f, .25f))
                throw new InvalidOperationException("VR grip hysteresis failed.");
            var map = new ArmVrJointMapping();
            var seed = ArmTwinPulseView.CradlePulses();
            if (!map.Capture(Pose.identity, Quaternion.identity, .7f, seed))
                throw new InvalidOperationException("Repeated grip capture failed.");
            map.Release();
            if (map.Captured) throw new InvalidOperationException("Released grip stayed captured.");
        }
        if (!ArmForwardKinematics.TryExtract(twin, out var fk, out _))
            throw new InvalidOperationException("Cartesian demo has no CAD model.");
        var solver = new ArmVrDifferentialIk(fk);
        var current = new double[] { 1450, 1250, 1750, 1700, 1500, 1300 };
        var min = new double[] { 1000, 1000, 1500, 1500, 1000, 1000 };
        var max = new double[] { 2000, 1500, 2000, 2000, 2000, 1500 };
        fk.TryEvaluatePwm(current, out var tcp);
        foreach (var axis in new[] { Vector3.right, Vector3.left, Vector3.up, Vector3.down, Vector3.forward, Vector3.back })
        {
            var output = (double[])current.Clone();
            if (!solver.Solve(tcp+axis*.006f, current, min, max, output) ||
                solver.ResidualMetres > .003f || output.Skip(3).Where((p, i) => p != current[i+3]).Any())
                throw new InvalidOperationException($"Differential Cartesian jog {axis} failed, residual {solver.ResidualMetres}.");
        }
        var saturated = (double[])current.Clone();
        if (!solver.Solve(tcp + Vector3.up, current, current, current, saturated) ||
            !solver.WorkspaceLimited || !saturated.SequenceEqual(current))
            throw new InvalidOperationException("Cartesian workspace saturation did not hold bounds.");
        Debug.Log("ARM_VR_GRIP_50_AND_CARTESIAN_VALIDATED");
    }
}
