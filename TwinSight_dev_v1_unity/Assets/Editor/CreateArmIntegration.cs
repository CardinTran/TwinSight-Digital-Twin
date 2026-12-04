using System;
using System.IO;
using System.Reflection;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Std;
using TwinSight.Teleoperation;

public static class CreateArmIntegration
{
    const string ScenePath = "Assets/Scenes/ArmIntegration.unity";
    const string PrefabPath = "Assets/RoboticArmCAD/ArmIntegrationTwin.prefab";

    [MenuItem("TwinSight/Open desktop arm controls", priority = 0)]
    public static void Open() => OpenDesktop();

    [MenuItem("TwinSight/Play desktop arm controls", priority = 1)]
    public static void Play()
    {
        if (OpenDesktop()) EditorApplication.EnterPlaymode();
    }

    static bool OpenDesktop()
    {
        if (EditorApplication.isPlayingOrWillChangePlaymode ||
            !EditorSceneManager.SaveCurrentModifiedScenesIfUserWantsTo()) return false;
        EditorSceneManager.OpenScene(ScenePath, OpenSceneMode.Single);
        EditorApplication.ExecuteMenuItem("Window/General/Game");
        return true;
    }

    [MenuItem("TwinSight/Create desktop arm integration")]
    public static void Create()
    {
        if (File.Exists(ScenePath)) throw new InvalidOperationException("ArmIntegration already exists.");
        var scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene,
            Application.isBatchMode ? NewSceneMode.Single : NewSceneMode.Additive);
        SceneManager.SetActiveScene(scene);
        var prefab = AssetDatabase.LoadAssetAtPath<GameObject>(PrefabPath);
        if (!prefab) prefab = CreateTwin(scene);
        var twin = (GameObject)PrefabUtility.InstantiatePrefab(prefab, scene);

        var camera = new GameObject("Desktop camera", typeof(Camera)).GetComponent<Camera>();
        camera.tag = "MainCamera";
        camera.stereoTargetEye = StereoTargetEyeMask.None;
        camera.clearFlags = CameraClearFlags.SolidColor;
        camera.backgroundColor = new Color(.15f, .18f, .22f);
        camera.rect = new Rect(.55f, 0, .45f, 1);
        camera.transform.position = new Vector3(.68f, .48f, -.78f);
        camera.transform.LookAt(new Vector3(0, .19f, 0));
        camera.fieldOfView = 38;
        camera.nearClipPlane = .02f;

        AddLight("Key light", new Vector3(55, -40, 0), 2);
        AddLight("Fill light", new Vector3(25, 145, 0), .65f);
        var floor = GameObject.CreatePrimitive(PrimitiveType.Plane);
        floor.name = "Visualization ground";
        floor.transform.position = new Vector3(0, -.01f, 0);
        floor.transform.localScale = new Vector3(.18f, 1, .18f);
        UnityEngine.Object.DestroyImmediate(floor.GetComponent<Collider>());

        var connectionObject = UnityEngine.Object.Instantiate(Resources.Load<GameObject>("ROSConnectionPrefab"));
        connectionObject.name = "ROS Connection";
        var ros = connectionObject.GetComponent<ROSConnection>();
        ros.ConnectOnStart = false;
        ros.ShowHud = false;
        var settings = new SerializedObject(ros);
        settings.FindProperty("listenForTFMessages").boolValue = false;
        settings.ApplyModifiedPropertiesWithoutUndo();
        var desktop = new GameObject("Arm desktop controls").AddComponent<ArmIntegrationDesktop>();
        desktop.connection = ros;
        desktop.twin = twin.GetComponent<ArmTwinPulseView>();
        if (!desktop.twin || !desktop.connection) throw new InvalidOperationException("ArmIntegration scene wiring failed.");
        EditorSceneManager.SaveScene(scene, ScenePath);
        AssetDatabase.SaveAssets();
        Validate();
        Debug.Log("ARM_INTEGRATION_CREATED " + ScenePath);
    }

    [MenuItem("TwinSight/Validate desktop arm integration")]
    public static void Validate()
    {
        var scene = SceneManager.GetSceneByPath(ScenePath);
        if (!scene.isLoaded && Application.isBatchMode)
            scene = EditorSceneManager.OpenScene(ScenePath, OpenSceneMode.Single);
        if (!scene.isLoaded) throw new InvalidOperationException("Open ArmIntegration first.");
        ArmIntegrationDesktop desktop = null;
        foreach (var root in scene.GetRootGameObjects())
        {
            if (root.TryGetComponent<ArmIntegrationDesktop>(out var found)) desktop = found;
            foreach (var child in root.GetComponentsInChildren<Transform>(true))
                if (GameObjectUtility.GetMonoBehavioursWithMissingScriptCount(child.gameObject) != 0)
                    throw new InvalidOperationException("Missing script on " + child.name);
        }
        if (!desktop || !desktop.connection || desktop.connection.ConnectOnStart || !desktop.twin ||
            desktop.twin.rotaryJoints.Length != 5 || !desktop.twin.drivenFinger || !desktop.twin.followerFinger)
            throw new InvalidOperationException("Desktop scene wiring or disconnected startup failed.");
        var scratch = UnityEngine.Object.Instantiate(desktop.twin.gameObject);
        try
        {
            var view = scratch.GetComponent<ArmTwinPulseView>();
            if (!view.ValidateReferences(out var problem)) throw new InvalidOperationException(problem);
            ValidateForwardKinematics(view);
            var basePlate = Array.Find(scratch.GetComponentsInChildren<MeshFilter>(), mesh => mesh.name == "Base_Plate");
            var upperArm = Array.Find(scratch.GetComponentsInChildren<MeshFilter>(), mesh => mesh.name == "Upper_Arm_Link");
            if (!basePlate || !upperArm || basePlate.transform.IsChildOf(view.rotaryJoints[0].pivot) ||
                !upperArm.transform.IsChildOf(view.rotaryJoints[1].pivot))
                throw new InvalidOperationException("CAD base/upper arm parentage is incorrect.");
            var dimensions = basePlate.sharedMesh.bounds.size;
            var sides = new[] { dimensions.x, dimensions.y, dimensions.z };
            Array.Sort(sides);
            if (Math.Abs(sides[0] - .005) > .002 || Math.Abs(sides[1] - .120) > .004 || Math.Abs(sides[2] - .120) > .004)
                throw new InvalidOperationException("Imported base plate is not approximately 120 × 120 × 5 mm in metres.");
            view.rotaryJoints[0].cradleLocalRotation = Quaternion.Euler(7, 12, -9);
            view.Show(ArmTwinPulseView.CradlePulses());
            foreach (var joint in view.rotaryJoints)
                AssertRotation(joint.cradleLocalRotation, joint.pivot.localRotation);
            AssertRotation(view.drivenCradle, view.drivenFinger.localRotation);
            AssertRotation(view.followerCradle, view.followerFinger.localRotation);
            var stationary = basePlate.transform.position;
            var downstream = upperArm.transform.position;
            view.Show(new double[] { 2000, 1500, 1500, 1500, 1500, 1000 });
            var first = view.rotaryJoints[0];
            var expected = first.cradleLocalRotation * Quaternion.AngleAxis(-45, first.localAxis);
            for (int n = 0; n < 100; n++)
                view.Show(new double[] { 2000, 1500, 1500, 1500, 1500, 1000 });
            AssertRotation(expected, first.pivot.localRotation);
            AssertRotation(view.rotaryJoints[4].cradleLocalRotation, view.rotaryJoints[4].pivot.localRotation);
            if (view.Opening != 1 || basePlate.transform.position != stationary ||
                Vector3.Distance(upperArm.transform.position, downstream) < .001f ||
                Quaternion.Angle(view.drivenCradle, view.drivenFinger.localRotation) < 1f)
                throw new InvalidOperationException("Reported-pulse visualization did not apply calibrated display settings.");

            // Exercise desktop status parsing and pose synchronization without opening a socket.
            var listener = scratch.AddComponent<ArmIntegrationDesktop>();
            listener.twin = view;
            listener.connection = desktop.connection;
            var report = new ArmIntegrationDesktop.ArmStatus
            {
                mode = "real",
                state = "READY",
                controller_epoch = "editor-validation",
                position_valid = true,
                stamp_sec = RosCoordinates.UtcNow - 1.8,
                pwm = new ArmIntegrationDesktop.PwmStatus
                {
                    estimated_us = new double[] { 1600, 1500, 1500, 1500, 1500, 1500 },
                    commanded_us = new double[] { 1700, 1400, 1600, 1600, 1400, 1400 },
                    minimum_us = new double[] { 1000, 1000, 1500, 1500, 1000, 1000 },
                    maximum_us = new double[] { 2000, 1500, 2000, 2000, 2000, 1500 }
                }
            };
            const BindingFlags privateInstance = BindingFlags.Instance | BindingFlags.NonPublic;
            var desktopType = typeof(ArmIntegrationDesktop);
            var receive = desktopType.GetMethod("ReceiveStatus", privateInstance);
            var sync = desktopType.GetMethod("SyncCommandedPose", privateInstance);
            var staged = (double[])desktopType.GetField("staged", privateInstance).GetValue(listener);
            var seeded = desktopType.GetField("seededFeedback", privateInstance);
            var tcpKnown = desktopType.GetField("tcpKnown", privateInstance);
            receive.Invoke(listener, new object[] { new StringMsg(JsonUtility.ToJson(report)) });
            sync.Invoke(listener, new object[] { true });
            if ((bool)seeded.GetValue(listener) || (bool)tcpKnown.GetValue(listener))
                throw new InvalidOperationException("Unknown position seeded the sliders or TCP.");
            AssertRotation(expected, first.pivot.localRotation);

            report.commanded_valid = true;
            report.stamp_sec += .001;
            receive.Invoke(listener, new object[] { new StringMsg(JsonUtility.ToJson(report)) });
            sync.Invoke(listener, new object[] { true });
            if (!(bool)tcpKnown.GetValue(listener)) throw new InvalidOperationException("Valid commanded feedback did not populate the TCP.");
            var reportedRotation = first.cradleLocalRotation * Quaternion.AngleAxis(-18, first.localAxis);
            AssertRotation(reportedRotation, first.pivot.localRotation);
            ValidateCartesian(listener, view, report.pwm.commanded_us);
            for (int i = 0; i < staged.Length; i++)
                if (staged[i] != report.pwm.commanded_us[i]) throw new InvalidOperationException("Slider did not seed from commanded PWM.");

            staged[0] = 1900;
            sync.Invoke(listener, new object[] { true });
            if (staged[0] != 1900) throw new InvalidOperationException("Feedback overwrote a staged manual edit.");
            sync.Invoke(listener, new object[] { false });
            if ((bool)seeded.GetValue(listener) || (bool)tcpKnown.GetValue(listener))
                throw new InvalidOperationException("Disconnected position or TCP still showed as current.");
            report.stamp_sec += .001;
            report.pwm.result = "Rejected target";
            receive.Invoke(listener, new object[] { new StringMsg(JsonUtility.ToJson(report)) });
            sync.Invoke(listener, new object[] { true });
            if (staged[0] != 1700) throw new InvalidOperationException("Reconnect did not reseed from commanded PWM.");
            AssertRotation(reportedRotation, first.pivot.localRotation);
        }
        finally { UnityEngine.Object.DestroyImmediate(scratch); }
        ValidateDesktopTiming();
        Debug.Log("ARM_INTEGRATION_SCENE_VALIDATED");
    }

    static void ValidateCartesian(ArmIntegrationDesktop listener, ArmTwinPulseView view, double[] seed)
    {
        if (!ArmForwardKinematics.TryExtract(view, out var fk, out var problem) ||
            !fk.TryEvaluatePwm(seed, out var origin))
            throw new InvalidOperationException(problem ?? "Cartesian seed failed FK.");
        var draft = new ArmCartesianTarget(seed, origin);
        var expected = new[] { Vector3.right, Vector3.left, Vector3.up, Vector3.down, Vector3.forward, Vector3.back };
        for (int i = 0; i < expected.Length; i++)
            if (ArmIntegrationDesktop.JogDirection(i) != expected[i])
                throw new InvalidOperationException("Desktop jog has the wrong base-frame sign.");
        draft.SetRelative(ArmIntegrationDesktop.JogDirection(0)*.005f);
        draft.SetRelative(draft.DisplacementMetres + ArmIntegrationDesktop.JogDirection(5)*.005f);
        if (Vector3.Distance(draft.TargetMetres, origin + new Vector3(.005f, 0, -.005f)) > 1e-6f)
            throw new InvalidOperationException("Relative cartesian target did not use a fixed reference.");
        draft.SetAbsolute(Vector3.one*.005f);
        if (draft.TargetMetres != Vector3.one*.005f || draft.ReferenceMetres != origin)
            throw new InvalidOperationException("Absolute target changed the Cartesian reference.");

        var candidate = (double[])seed.Clone();
        candidate[0] = 1750;
        fk.TryEvaluatePwm(candidate, out var predicted);
        if (string.IsNullOrEmpty(fk.GeometryJson)) throw new InvalidOperationException("CAD geometry export is missing.");
        var report = new ArmIntegrationDesktop.CartesianStatus
        {
            pulse_us = candidate,
            effective_us = candidate,
            predicted_m = new[] { predicted.x, predicted.y, predicted.z }
        };
        const BindingFlags privateInstance = BindingFlags.Instance | BindingFlags.NonPublic;
        var type = typeof(ArmIntegrationDesktop);
        var show = type.GetMethod("TryShowGhost", privateInstance);
        var prior = view.toolTip.position;
        try
        {
            if (!(bool)show.Invoke(listener, new object[] { report }))
                throw new InvalidOperationException("A consistent Cartesian preview was rejected.");
            var ghost = (ArmTwinPulseView)type.GetField("ghost", privateInstance).GetValue(listener);
            if (!ghost || ghost == view || view.toolTip.position != prior ||
                Vector3.Distance(ghost.RobotBase.InverseTransformPoint(ghost.toolTip.position),
                    ArmForwardKinematics.ToUnityLocal(predicted)) > .0001f)
                throw new InvalidOperationException("Ghost pose is incorrect or changed the live twin.");
            report.predicted_m[0] += .01f;
            if ((bool)show.Invoke(listener, new object[] { report }))
                throw new InvalidOperationException("Unity accepted a preview that disagreed with local FK.");
        }
        finally
        {
            var ghost = (ArmTwinPulseView)type.GetField("ghost", privateInstance).GetValue(listener);
            var material = (Material)type.GetField("ghostMaterial", privateInstance).GetValue(listener);
            if (ghost) UnityEngine.Object.DestroyImmediate(ghost.gameObject);
            if (material) UnityEngine.Object.DestroyImmediate(material);
        }
        Debug.Log("ARM_CARTESIAN_PREVIEW_VALIDATED");
    }

    static void ValidateForwardKinematics(ArmTwinPulseView view)
    {
        if (!ArmForwardKinematics.TryExtract(view, out var model, out string problem))
            throw new InvalidOperationException(problem);
        AssertTcp(view, model, ArmTwinPulseView.CradlePulses(), new Vector3(.3366974f, -.016f, .1614401f));
        var combined = new double[] { 1700, 1400, 1600, 1600, 1400, 1400 };
        AssertTcp(view, model, combined, new Vector3(.2987183f, -.1169258f, .1431903f));
        model.TryEvaluatePwm(combined, out var beforeGrip);
        combined[5] = 1000;
        AssertTcp(view, model, combined, beforeGrip);

        var original = view.transform.rotation;
        view.transform.rotation = Quaternion.Euler(14, 52, 7) * original;
        var random = new System.Random(1092);
        for (int sample = 0; sample < 64; sample++)
        {
            var pulses = ArmTwinPulseView.CradlePulses();
            for (int i = 0; i < pulses.Length; i++)
            {
                int min = ArmTwinPulseView.MinimumPreviewPulse(i);
                int max = ArmTwinPulseView.MaximumPreviewPulse(i);
                pulses[i] = min + random.NextDouble() * (max - min);
            }
            AssertTcp(view, model, pulses);
        }
        view.transform.rotation = original;

        var shoulder = view.rotaryJoints[1];
        bool originalDirection = shoulder.increasingPulseClockwise;
        float originalOffset = shoulder.angularOffsetDegrees;
        shoulder.increasingPulseClockwise = !originalDirection;
        shoulder.angularOffsetDegrees = 9;
        if (!ArmForwardKinematics.TryExtract(view, out var calibrated, out problem))
            throw new InvalidOperationException(problem);
        AssertTcp(view, calibrated, combined);
        calibrated.TryEvaluatePwm(combined, out var offsetTcp);
        if (Vector3.Distance(beforeGrip, offsetTcp) < .001f)
            throw new InvalidOperationException("Changing joint calibration did not affect FK.");
        shoulder.increasingPulseClockwise = originalDirection;
        shoulder.angularOffsetDegrees = originalOffset;
        if (model.TryEvaluatePwm(new double[] { 1500 }, out _) ||
            model.TryEvaluatePwm(new double[] { 1500, 1500, 1500, 1500, 1500, double.NaN }, out _))
            throw new InvalidOperationException("FK accepted incomplete/non-finite PWM input.");
        Debug.Log("ARM_FORWARD_KINEMATICS_VALIDATED");
    }

    static void AssertTcp(ArmTwinPulseView view, ArmForwardKinematics model, double[] pulses, Vector3? expected = null)
    {
        var previous = view.toolTip.position;
        if (!model.TryEvaluatePwm(pulses, out var calculated, out var rotation) || view.toolTip.position != previous)
            throw new InvalidOperationException("FK evaluation failed or moved the scene.");
        view.Show(pulses);
        var cadLocal = view.RobotBase.InverseTransformPoint(view.toolTip.position);
        var cadFlu = new Vector3(cadLocal.z, -cadLocal.x, cadLocal.y);
        if (Vector3.Distance(calculated, cadFlu) > .0001f ||
            (expected.HasValue && Vector3.Distance(calculated, expected.Value) > .0001f))
            throw new InvalidOperationException($"FK TCP {calculated} differs from CAD TCP {cadFlu} or the extracted reference.");
        var cadForward = view.RobotBase.InverseTransformDirection(view.toolTip.forward);
        var forwardFlu = new Vector3(cadForward.z, -cadForward.x, cadForward.y);
        if (Vector3.Distance(rotation * Vector3.right, forwardFlu) > .0001f)
            throw new InvalidOperationException("FK tool direction does not match the CAD TCP.");
    }

    public static void ValidateDesktopTiming()
    {
        const double remote = 1_750_000_000;
        var status = new DesktopArmStatusTiming();
        if (!status.Accept("epoch", 1, remote, 10) || !status.Fresh(true, 10.59) ||
            status.Fresh(true, 10.61) || status.Fresh(false, 10.1) ||
            status.Accept("epoch", 1, remote, 11) || status.Fresh(true, 11))
            throw new InvalidOperationException("Lifecycle liveness or stale/replayed frame handling failed.");
        status.Invalidate();
        if (status.Fresh(true, 10.2) || !status.Accept("epoch", 2, remote - 1.8, 11) ||
            !status.Fresh(true, 11.1))
            throw new InvalidOperationException("Lifecycle reconnect or clock-step handling failed.");

        foreach (double offset in new[] { -86400, -3600, -1.8, 1.8, 3600, 86400 })
        {
            status.Reset();
            if (!status.Accept("new", 1, remote + offset, 20) || !status.Fresh(true, 20.1) ||
                !status.Accept("new", 2, 0, 20.2) || !status.Fresh(true, 20.3) ||
                status.Accept("new", 1, remote, 21) || status.Fresh(true, 21))
                throw new InvalidOperationException("Wall-clock change or stale sequence affected session liveness.");
        }
        Debug.Log("ARM_DESKTOP_TIMING_VALIDATED");
    }

    static void AssertRotation(Quaternion expected, Quaternion actual)
    {
        if (Quaternion.Angle(expected, actual) > .05f)
            throw new InvalidOperationException("Unexpected cradle-relative joint rotation.");
    }

    static GameObject CreateTwin(Scene scene)
    {
        var cad = AssetDatabase.LoadAssetAtPath<GameObject>(ImportRoboticArmCad.PrefabPath);
        if (!cad) throw new InvalidOperationException("TwinSight CAD prefab is missing.");
        var root = new GameObject("TwinSight CAD arm — estimated pulse visualization");
        var nested = (GameObject)PrefabUtility.InstantiatePrefab(cad, scene);
        nested.transform.SetParent(root.transform, false);
        var geometry = nested.GetComponent<ArmPreviewIK>();
        var follower = nested.GetComponent<CadGripperFollower>();
        var view = root.AddComponent<ArmTwinPulseView>();
        view.toolTip = geometry.toolTip;
        view.rotaryJoints = new ArmTwinPulseView.RotaryJoint[5];
        for (int i = 0; i < 5; i++)
        {
            var joint = geometry.joints[i];
            view.rotaryJoints[i] = new ArmTwinPulseView.RotaryJoint
            {
                jointName = joint.rosName,
                channel = i,
                pivot = joint.pivot,
                localAxis = joint.axis,
                cradleLocalRotation = joint.restRotation
            };
        }
        view.drivenFinger = geometry.joints[5].pivot;
        view.drivenCradle = geometry.joints[5].restRotation;
        view.drivenAxis = geometry.joints[5].axis;
        view.followerFinger = follower.follower;
        view.followerCradle = follower.followerRestRotation;
        view.followerAxis = follower.axis;
        geometry.enabled = false;
        follower.enabled = false;
        var prefab = PrefabUtility.SaveAsPrefabAsset(root, PrefabPath);
        UnityEngine.Object.DestroyImmediate(root);
        return prefab;
    }

    static void AddLight(string name, Vector3 direction, float intensity)
    {
        var light = new GameObject(name, typeof(Light)).GetComponent<Light>();
        light.type = LightType.Directional;
        light.transform.rotation = Quaternion.Euler(direction);
        light.intensity = intensity;
    }
}
