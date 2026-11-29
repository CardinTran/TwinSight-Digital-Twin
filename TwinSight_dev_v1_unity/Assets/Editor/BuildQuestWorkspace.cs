using System;
using System.IO;
using UnityEditor;
using UnityEditor.Build;
using UnityEditor.Build.Reporting;
using UnityEngine;

public static class BuildQuestWorkspace
{
    [MenuItem("TwinSight/Build Quest offline workspace APK")]
    public static void Build()
    {
        if (!BuildPipeline.IsBuildTargetSupported(BuildTargetGroup.Android, BuildTarget.Android))
            throw new Exception("Install Android Build Support for Unity 6000.5.9f1 first.");
        if (EditorUserBuildSettings.activeBuildTarget != BuildTarget.Android)
            throw new Exception("Switch the active target to Android first, or launch batch Unity with -buildTarget Android.");
        var scene=UnityEditor.SceneManagement.EditorSceneManager.OpenScene(RemoteTeleopWorkspace.ScenePath);
        RemoteTeleopWorkspace.ValidateScene();
        var controls=UnityEngine.Object.FindAnyObjectByType<QuestArmTeleop>();
        if (controls.output!=QuestArmTeleop.ArmOutput.OfflineSimulation || controls.geometryAndCalibrationConfirmed)
            throw new Exception("Development APK must start offline with hardware confirmation off.");
        if(PlayerSettings.Android.targetArchitectures!=AndroidArchitecture.ARM64 ||
            PlayerSettings.GetScriptingBackend(NamedBuildTarget.Android)!=ScriptingImplementation.IL2CPP)
            throw new Exception("Existing Android settings must use ARM64 and IL2CPP. Review them rather than changing them silently.");
        Directory.CreateDirectory("Builds/Quest");
        var result=BuildPipeline.BuildPlayer(new BuildPlayerOptions {
            scenes=new[]{RemoteTeleopWorkspace.ScenePath},
            locationPathName="Builds/Quest/TwinSightTeleop.apk", target=BuildTarget.Android,
            options=BuildOptions.Development
        });
        File.WriteAllText("Library/QuestBuildResult.txt", result.summary.result+"\n"+result.summary.totalErrors+" errors\n"+result.summary.totalSize+" bytes\n");
        if(result.summary.result!=BuildResult.Succeeded) throw new Exception("Quest APK build failed: "+result.summary.result);
        Debug.Log("QUEST_WORKSPACE_BUILD_PASSED Builds/Quest/TwinSightTeleop.apk "+result.summary.totalSize+" bytes");
    }
}
