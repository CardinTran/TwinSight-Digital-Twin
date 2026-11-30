using System;
using System.IO;
using System.Linq;
using UnityEditor;
using UnityEditor.Build.Reporting;
using UnityEditor.SceneManagement;
using UnityEditor.XR.Management;
using UnityEditor.XR.Management.Metadata;
using UnityEngine;
using UnityEngine.EventSystems;
using UnityEngine.InputSystem.XR;
using UnityEngine.InputSystem;
using UnityEngine.Rendering;
using UnityEngine.XR.Management;
using UnityEngine.XR.OpenXR;
using UnityEngine.XR.OpenXR.Features;
using UnityEngine.XR.OpenXR.Features.Interactions;
using UnityEngine.XR.Interaction.Toolkit.Inputs;
using UnityEngine.XR.Interaction.Toolkit.UI;
using TwinSight.Teleoperation;
#pragma warning disable CS0618 // Retain the existing XRI ActionBasedController rig.

// Reuses the existing rig and input. Only Standalone XR settings are changed.
public static class WindowsPcvrWorkspace
{
    [MenuItem("TwinSight/Configure Windows PCVR")]
    public static void Configure()
    {
        if (EditorApplication.isPlayingOrWillChangePlaymode) throw new InvalidOperationException("Exit Play Mode before configuring PCVR.");
        if (EditorUserBuildSettings.activeBuildTarget != BuildTarget.StandaloneWindows64)
        {
            if (Application.isBatchMode) throw new InvalidOperationException("Start batch Unity with -buildTarget Win64.");
            if (!EditorUserBuildSettings.SwitchActiveBuildTarget(BuildTargetGroup.Standalone, BuildTarget.StandaloneWindows64))
                throw new InvalidOperationException("Windows target switch failed.");
        }
        EditorUserBuildSettings.standaloneBuildSubtarget = StandaloneBuildSubtarget.Player;
        var general = XRGeneralSettingsPerBuildTarget.XRGeneralSettingsForBuildTarget(BuildTargetGroup.Standalone);
        if (!general || !general.Manager) throw new InvalidOperationException("Existing Standalone XR settings are missing.");
        if (!general.Manager.activeLoaders.Any(loader => loader is OpenXRLoader) &&
            !XRPackageMetadataStore.AssignLoader(general.Manager, typeof(OpenXRLoader).FullName, BuildTargetGroup.Standalone))
            throw new InvalidOperationException("Could not assign the installed OpenXR loader.");
        general.InitManagerOnStart = true;
        EditorUtility.SetDirty(general);
        var settings = OpenXRSettings.GetSettingsForBuildTargetGroup(BuildTargetGroup.Standalone);
        Enable<OculusTouchControllerProfile>(settings);
        Enable<MetaQuestTouchPlusControllerProfile>(settings);
        // Keep the existing D3D11 renderer; avoid automatic selection of D3D12 for Link.
        PlayerSettings.SetUseDefaultGraphicsAPIs(BuildTarget.StandaloneWindows64, false);
        PlayerSettings.SetGraphicsAPIs(BuildTarget.StandaloneWindows64, new[] { GraphicsDeviceType.Direct3D11 });
        AssetDatabase.SaveAssets();
        ConfigureRigActions();
        Validate();
        Debug.Log("PCVR_CONFIGURATION_COMPLETED Windows x86-64, OpenXR startup, Touch/Touch Plus, D3D11. Android unchanged; headset runtime not verified.");
    }

    const string ActionsPath = "Assets/Samples/XR Interaction Toolkit/2.6.5/Starter Assets/XRI Default Input Actions.inputactions";

    static void OpenWorkspace()
    {
        if (EditorSceneManager.GetActiveScene().path == RemoteTeleopWorkspace.ScenePath) return;
        if (!Application.isBatchMode && !EditorSceneManager.SaveCurrentModifiedScenesIfUserWantsTo())
            throw new InvalidOperationException("Scene switch cancelled; existing edits preserved.");
        EditorSceneManager.OpenScene(RemoteTeleopWorkspace.ScenePath);
    }

    static void ConfigureRigActions()
    {
        OpenWorkspace();
        var asset = AssetDatabase.LoadAssetAtPath<InputActionAsset>(ActionsPath);
        if (!asset) throw new InvalidOperationException("Existing XRI action asset missing.");
        var references = AssetDatabase.LoadAllAssetsAtPath(ActionsPath).OfType<InputActionReference>().ToArray();
        bool changed = false;
        InputActionProperty Bind(InputActionProperty current, string path)
        {
            if (current.action != null && current.action.bindings.Count > 0) return current;
            var action = asset.FindAction(path, true);
            var reference = references.FirstOrDefault(r => r.action != null && r.action.id == action.id);
            if (!reference) throw new InvalidOperationException("Imported action reference missing: " + path);
            changed = true; return new InputActionProperty(reference);
        }
        foreach (var manager in UnityEngine.Object.FindObjectsByType<InputActionManager>())
        {
            if (manager.actionAssets.Count != 0) continue;
            manager.actionAssets.Add(asset); EditorUtility.SetDirty(manager); changed = true;
        }
        foreach (string side in new[] { "Left", "Right" })
        {
            var controller = GameObject.Find(side + " Controller").GetComponent<UnityEngine.XR.Interaction.Toolkit.ActionBasedController>();
            if (!controller) throw new InvalidOperationException("Existing controller missing: " + side);
            string pose = "XRI " + side + "Hand/", interaction = "XRI " + side + "Hand Interaction/";
            controller.positionAction = Bind(controller.positionAction, pose + "Position");
            controller.rotationAction = Bind(controller.rotationAction, pose + "Rotation");
            controller.isTrackedAction = Bind(controller.isTrackedAction, pose + "Is Tracked");
            controller.trackingStateAction = Bind(controller.trackingStateAction, pose + "Tracking State");
            controller.selectAction = Bind(controller.selectAction, interaction + "Select");
            controller.selectActionValue = Bind(controller.selectActionValue, interaction + "Select Value");
            controller.activateAction = Bind(controller.activateAction, interaction + "Activate");
            controller.activateActionValue = Bind(controller.activateActionValue, interaction + "Activate Value");
            controller.uiPressAction = Bind(controller.uiPressAction, interaction + "UI Press");
            controller.uiPressActionValue = Bind(controller.uiPressActionValue, interaction + "UI Press Value");
            controller.uiScrollAction = Bind(controller.uiScrollAction, interaction + "UI Scroll");
            controller.hapticDeviceAction = Bind(controller.hapticDeviceAction, pose + "Haptic Device");
            EditorUtility.SetDirty(controller);
        }
        if (changed)
        {
            EditorSceneManager.MarkSceneDirty(EditorSceneManager.GetActiveScene());
            EditorSceneManager.SaveScene(EditorSceneManager.GetActiveScene());
        }
    }

    static void Enable<T>(OpenXRSettings settings) where T : OpenXRFeature
    {
        if (!settings) throw new InvalidOperationException("OpenXR Standalone settings missing.");
        var feature = settings.GetFeature<T>();
        if (!feature) throw new InvalidOperationException("Installed OpenXR feature missing: " + typeof(T).Name);
        feature.enabled = true; EditorUtility.SetDirty(feature);
    }

    [MenuItem("TwinSight/Validate Windows PCVR configuration")]
    public static void Validate()
    {
        if (EditorUserBuildSettings.activeBuildTarget != BuildTarget.StandaloneWindows64) throw new InvalidOperationException("Windows x86-64 is not active.");
        var general = XRGeneralSettingsPerBuildTarget.XRGeneralSettingsForBuildTarget(BuildTargetGroup.Standalone);
        if (!general || !general.InitManagerOnStart || general.Manager.activeLoaders.Count != 1 || !(general.Manager.activeLoaders[0] is OpenXRLoader))
            throw new InvalidOperationException("Standalone must initialize its single OpenXR loader on startup.");
        var xr = OpenXRSettings.GetSettingsForBuildTargetGroup(BuildTargetGroup.Standalone);
        if (!xr.GetFeature<OculusTouchControllerProfile>().enabled || !xr.GetFeature<MetaQuestTouchPlusControllerProfile>().enabled)
            throw new InvalidOperationException("Touch profiles are disabled.");
        var android = XRGeneralSettingsPerBuildTarget.XRGeneralSettingsForBuildTarget(BuildTargetGroup.Android);
        if (!android || !android.InitManagerOnStart || !android.Manager.activeLoaders.Any(loader => loader is OpenXRLoader))
            throw new InvalidOperationException("Existing Android OpenXR setup must be preserved.");
        OpenWorkspace();
        var controls = UnityEngine.Object.FindAnyObjectByType<QuestArmTeleop>();
        if (!controls || controls.output != QuestArmTeleop.ArmOutput.OfflineSimulation || controls.geometryAndCalibrationConfirmed ||
            !controls.offlineTransport || !controls.rosTransport || !(controls.inputSource is QuestControllerInput))
            throw new InvalidOperationException("Workspace must retain offline defaults, both transports and Quest input.");
        var head = Camera.main;
        if (!head || !head.GetComponent<TrackedPoseDriver>()) throw new InvalidOperationException("Head camera pose driver missing.");
        foreach (string name in new[] { "Left Controller", "Right Controller" })
        {
            var controller = GameObject.Find(name);
            if (!controller || !controller.GetComponents<MonoBehaviour>().Any(c => c && c.enabled && (c is TrackedPoseDriver || c.GetType().Name == "ActionBasedController")))
                throw new InvalidOperationException("Tracked controller missing: " + name);
            var actions = controller.GetComponent<UnityEngine.XR.Interaction.Toolkit.ActionBasedController>();
            if (actions && (actions.positionAction.action.bindings.Count == 0 || actions.rotationAction.action.bindings.Count == 0 || actions.uiPressAction.action.bindings.Count == 0))
                throw new InvalidOperationException("Controller pose/UI actions are unbound: " + name);
        }
        var managers = UnityEngine.Object.FindObjectsByType<InputActionManager>();
        foreach (var manager in managers)
            Debug.Log("PCVR_ACTION_AUDIT " + manager.name + " enabled=" + manager.enabled + " assets=" +
                string.Join(";", manager.actionAssets.Select(a => a ? a.name + ":" + string.Join(",", a.bindings.Select(b => b.path).Where(p => !string.IsNullOrEmpty(p)).Take(10)) : "NULL")));
        if (!managers.Any(m => m.enabled && m.actionAssets.Any(a => a && a.bindings.Any(b => b.path.Contains("XRController")))))
            throw new InvalidOperationException("Enabled XR input action manager/bindings missing.");
        if (!UnityEngine.Object.FindAnyObjectByType<XRUIInputModule>() || !UnityEngine.Object.FindAnyObjectByType<TrackedDeviceGraphicRaycaster>())
            throw new InvalidOperationException("Existing VR UI interaction is missing.");
        Debug.Log("PCVR_CONFIGURATION_CHECKS_PASSED existing headset/controller pose drivers, XR actions, UI, offline/ROS routes; no hardware verification implied.");
    }

    [MenuItem("TwinSight/Build Windows PCVR executable")]
    public static void Build()
    {
        Validate();
        Directory.CreateDirectory("Builds/WindowsPCVR");
        var report = BuildPipeline.BuildPlayer(new BuildPlayerOptions {
            scenes = new[] { RemoteTeleopWorkspace.ScenePath }, target = BuildTarget.StandaloneWindows64,
            locationPathName = "Builds/WindowsPCVR/TwinSight.exe", options = BuildOptions.Development });
        if (report.summary.result != BuildResult.Succeeded) throw new InvalidOperationException("Windows PCVR build failed: " + report.summary.result);
        Debug.Log("PCVR_BUILD_COMPLETED Builds/WindowsPCVR/TwinSight.exe; launch with an active Meta Horizon Link session.");
    }
}
