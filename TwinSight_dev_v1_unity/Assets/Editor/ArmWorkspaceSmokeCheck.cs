using System;
using System.Reflection;
using System.IO;
using System.Linq;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using TwinSight.Teleoperation;
using Unity.Robotics.ROSTCPConnector;

// Deterministic scene-level Play checks. No robot, headset or ROS server is used.
public static class ArmWorkspaceSmokeCheck
{
    const string Pending = "TwinSight.RemoteWorkspaceSmoke";
    static double started;
    static bool failed;
    static int stage;
    public static void RunValidated()
    {
        RemoteTeleopWorkspace.BuildAndValidate();
        Run();
    }
    public static void Run()
    {
        RemoteTeleopWorkspace.Upgrade();
        RemoteTeleopWorkspace.ValidateScene();
        SessionState.SetBool(Pending,true);
        EditorApplication.EnterPlaymode();
    }
    [InitializeOnLoadMethod] static void Resume()
    {
        if (!SessionState.GetBool(Pending,false)) return;
        started = EditorApplication.timeSinceStartup;
        Application.logMessageReceived += (text,stack,type) => {
            if (type == LogType.Error || type == LogType.Exception) failed = true;
        };
        EditorApplication.update += Check;
    }
    static void Check()
    {
        if (EditorApplication.timeSinceStartup-started > 60) { Fail(new Exception("Play check timed out.")); return; }
        if (!EditorApplication.isPlaying || EditorApplication.timeSinceStartup-started < 3) return;
        try
        {
            if (failed) throw new Exception("Runtime logged an error; inspect the log.");
            var controls=UnityEngine.Object.FindAnyObjectByType<QuestArmTeleop>();
            var view=UnityEngine.Object.FindAnyObjectByType<TeleopWorkspaceView>();
            if (stage==0)
            {
                // EditorApplication callbacks can run before the first player
                // Update after domain reload. Wait for actual rendered frames.
                if(Time.frameCount<8 || !view.cameraFeed.IsFresh) return;
                if (UnityEngine.Object.FindObjectsByType<ROSConnection>().Length!=0) throw new Exception("Offline scene created ROS connection.");
                if (controls.Session.CanCommand || controls.Feedback==null || !controls.Feedback.source.Contains("SIMULATED")) throw new Exception("Offline defaults invalid.");
                WorkspaceUiChecks.ValidatePlayingCamera();
                if(controls.GetComponent<WorkspaceMotionVisuals>().AcceptedWorkspaceSamples<1)throw new Exception("No valid CAD workspace samples were visualized.");
                RunInputs(controls);
                view.viewMode=TeleopWorkspaceView.ViewMode.CameraFocused;
                stage++;
            }
            else if(stage==1)
            {
                if (view.twin.GetComponentInChildren<Renderer>().enabled) throw new Exception("Camera mode did not hide twin.");
                view.viewMode=TeleopWorkspaceView.ViewMode.TwinWithMiniCamera; stage++;
            }
            else
            {
                if(!view.twin.GetComponentInChildren<Renderer>().enabled) throw new Exception("Twin view did not restore model.");
                if(!view.cameraFeed.IsFresh)return;
                CapturePanel(view);
                Debug.Log("REMOTE_TELEOP_PLAY_CHECKS_PASSED supported lifecycle startup/park/shutdown, UI gates, real JPEG decoder, views, enable/stop, base lateral/yaw, tracking/disconnect recovery, invalid input");
                Finish(0);
            }
        }
        catch(Exception e) { Fail(e); }
    }
    static void RunInputs(QuestArmTeleop c)
    {
        c.enabled=false;
        typeof(QuestArmTeleop).GetField("focused",BindingFlags.Instance|BindingFlags.NonPublic).SetValue(c,true);
        double now=Time.realtimeSinceStartupAsDouble;
        var f=new TeleopInputFrame {headTracked=true,leftTracked=true,rightTracked=true,
            rightPose=new Pose(c.rightController.position,c.rightController.rotation)};
        Action<int> advance=count=> { for(int i=0;i<count;i++){now+=.02;c.StepInput(f,now,.02f);} };
        advance(10);
        f.enable=true;advance(1);f.enable=false;
        if(c.Session.CanCommand || c.Lifecycle.state!="UNKNOWN")throw new Exception("Unknown configuration accepted enable.");
        CheckLifecycleButton(c,"enable",false);
        if(!c.RequestLifecycle("confirm_parked",true)||!c.RequestLifecycle("initialize"))throw new Exception("Supported initialization rejected.");
        advance(180);
        if(c.Lifecycle.state!="READY"||c.Session.CanCommand||c.Lifecycle.measured_available)
            throw new Exception("Initialization did not reach disabled READY with honest feedback: "+c.Lifecycle.state);
        CheckLifecycleButton(c,"enable",true);
        var gravity=c.GetComponent<WorkspaceGravityWarnings>();
        var originalGravityModel=gravity.loadModel;
        gravity.estimateLoads=gravity.restrictSimulationCandidates=true;gravity.payloadKg=10;
        gravity.loadModel=AssetDatabase.LoadAssetAtPath<TextAsset>("Assets/Teleoperation/Gravity/demo_load_model.runtime.json");
        if(gravity.AcceptCandidate(c.arm.Angles()))throw new Exception("Optional simulation load budget did not reject an excessive demo payload.");
        gravity.loadModel=originalGravityModel;
        if(!gravity.AcceptCandidate(c.arm.Angles()))throw new Exception("Unknown masses were treated as a validated torque limit.");
        gravity.estimateLoads=gravity.restrictSimulationCandidates=false;gravity.payloadKg=0;
        if(!c.RequestLifecycle("enable"))throw new Exception("Lifecycle enable request did not report acceptance.");
        advance(5);
        if(!c.Session.CanCommand) throw new Exception("Explicit enable failed: "+c.Status);
        f.armClutch=true; advance(1);
        f.rightPose.position+=new Vector3(.03f,0,0); f.gripper=.75f; advance(30);
        double movement=0;for(int i=0;i<5;i++)movement+=Math.Abs(c.arm.Angles()[i]);
        if(!c.TargetAccepted || movement<.00001 || Math.Abs(c.Feedback.joints[5])<.00001) throw new Exception("Arm/gripper input did not reach commanded and reported state: "+c.TargetStatus);
        // Clutch release must hold the last command, not feed delayed reported values backwards.
        var heldCommand=(double[])typeof(QuestArmTeleop).GetField("lastIssuedJoints",BindingFlags.Instance|BindingFlags.NonPublic).GetValue(c);
        heldCommand=(double[])heldCommand.Clone();
        c.offlineTransport.feedbackDelaySeconds=.15f;
        f.armClutch=false; advance(12);
        for(int i=0;i<6;i++)if(Math.Abs(c.offlineTransport.Model.CommandedJoints[i]-heldCommand[i])>.000001)
            throw new Exception("Clutch hold replayed delayed feedback instead of the last issued command.");
        c.offlineTransport.feedbackDelaySeconds=0;
        f.stop=f.enable=true; advance(1); f.stop=f.enable=false;
        if(c.Session.State!=MotionState.Stopped || c.Feedback.enabled) throw new Exception("Stop lost precedence over enable.");
        f.enable=true; advance(1); f.enable=false; advance(5);
        f.rightTracked=false; advance(1); f.rightTracked=true; advance(3);
        if(c.Session.CanCommand) throw new Exception("Tracking recovery resumed without enable.");
        f.enable=true;advance(1);f.enable=false;advance(5);
        typeof(QuestArmTeleop).GetMethod("OnApplicationPause",BindingFlags.Instance|BindingFlags.NonPublic).Invoke(c,new object[]{true});
        advance(1);
        typeof(QuestArmTeleop).GetMethod("OnApplicationPause",BindingFlags.Instance|BindingFlags.NonPublic).Invoke(c,new object[]{false});
        advance(2);if(c.Session.CanCommand)throw new Exception("Application pause recovery resumed motion.");
        c.OperatorStop();c.RequestEnable();
        if(c.Session.State!=MotionState.Stopped || c.Feedback.enabled)throw new Exception("Same-step UI enable overrode stop.");
        c.ToggleControlMode(); advance(2);
        f.enable=true; advance(1); f.enable=false; advance(5);
        f.baseClutch=true; f.moveStick=new Vector2(.6f,.6f); f.turnStick=new Vector2(.4f,0); advance(20);
        if(c.Feedback.basePosition.sqrMagnitude<.000001f || Mathf.Abs(c.Feedback.baseVelocity.y)<.001f)
            throw new Exception("Base forward/lateral simulation did not move.");
        c.offlineTransport.simulateDisconnected=true; advance(1);
        c.offlineTransport.simulateDisconnected=false; f.baseClutch=false; f.moveStick=f.turnStick=Vector2.zero; advance(10);
        if(c.Session.CanCommand) throw new Exception("Reconnect resumed without enable.");
        Vector3 before=c.arm.target.position;
        f.rightPose.position=new Vector3(float.NaN,0,0); advance(1);
        if(c.Session.CanCommand || Vector3.Distance(before,c.arm.target.position)>.00001f) throw new Exception("Invalid pose changed target.");
        f.rightPose=new Pose(Vector3.zero,new Quaternion(float.MaxValue,0,0,1));advance(1);
        if(c.Session.CanCommand || !float.IsFinite(c.arm.target.position.x))throw new Exception("Overflowing quaternion reached a transform.");
        c.OperatorStop();
        // Recovery requires support and reinitialization; clearing a dropout never resumes.
        if(c.Lifecycle.Can("confirm_support"))c.RequestLifecycle("confirm_support",true);
        if(c.Lifecycle.Can("reset_fault")&&!c.RequestLifecycle("reset_fault"))throw new Exception("Eligible reset failed.");
        if(c.Lifecycle.state=="UNKNOWN")
        {
            f.rightPose=new Pose(c.rightController.position,c.rightController.rotation);
            if(!c.RequestLifecycle("confirm_parked",true)||!c.RequestLifecycle("initialize"))throw new Exception("Recovery initialization rejected.");
            advance(180);
        }
        if(c.Lifecycle.state!="READY")throw new Exception("Recovery did not return to READY: "+c.Lifecycle.state);
        if(!c.RequestLifecycle("park"))throw new Exception("Park rejected.");advance(180);
        if(c.Lifecycle.state!="PARKING"||!c.Lifecycle.command_complete||c.Lifecycle.support_confirmed)
            throw new Exception("Parking inferred mechanical support from command completion.");
        CheckLifecycleButton(c,"enable",false);CheckLifecycleButton(c,"confirm_support",true);
        if(!c.RequestLifecycle("confirm_support",true)||!c.RequestLifecycle("shutdown"))throw new Exception("Supported shutdown rejected.");advance(5);
        if(c.Lifecycle.outputs_enabled||c.Lifecycle.state=="POWER_OFF")throw new Exception("Shutdown falsely claimed supply-off or retained outputs.");
    }
    static void CheckLifecycleButton(QuestArmTeleop c,string action,bool expected)
    {
        var panel=c.GetComponent<ArmLifecyclePanel>();panel.Refresh();
        var button=c.GetComponent<TeleopWorkspaceView>().videoCanvas.GetComponentsInChildren<UnityEngine.UI.Button>().Single(b=>b.name==action);
        if(button.interactable!=expected)throw new Exception("Lifecycle button gate invalid: "+action);
    }
    static void CapturePanel(TeleopWorkspaceView view)
    {
        var review=new GameObject("Temporary lifecycle review camera");var camera=review.AddComponent<Camera>();
        review.transform.SetPositionAndRotation(view.head.position,view.head.rotation);
        camera.fieldOfView=100;camera.nearClipPlane=.01f;
        var texture=new RenderTexture(1920,1200,24);var pixels=new Texture2D(1920,1200,TextureFormat.RGB24,false);
        var previous=RenderTexture.active;
        try
        {
            var request=new UnityEngine.Rendering.Universal.UniversalRenderPipeline.SingleCameraRequest {destination=texture};
            UnityEngine.Rendering.RenderPipeline.SubmitRenderRequest(camera,request);
            RenderTexture.active=texture;pixels.ReadPixels(new Rect(0,0,1920,1200),0,0);pixels.Apply();
            File.WriteAllBytes("Library/LifecycleOperatorPanel.png",pixels.EncodeToPNG());
        }
        finally {RenderTexture.active=previous;texture.Release();UnityEngine.Object.Destroy(texture);UnityEngine.Object.Destroy(pixels);UnityEngine.Object.Destroy(review);}
    }
    static void Fail(Exception e){Debug.LogException(e);Finish(1);}
    static void Finish(int code)
    {
        SessionState.SetBool(Pending,false); EditorApplication.update-=Check; EditorApplication.Exit(code);
    }
}
