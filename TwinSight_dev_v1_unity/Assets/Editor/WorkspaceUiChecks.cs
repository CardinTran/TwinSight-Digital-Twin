using System;
using System.Linq;
using System.Reflection;
using UnityEditor;
using UnityEngine;
using UnityEngine.UI;
using RosMessageTypes.Sensor;

public static class WorkspaceUiChecks
{
    [MenuItem("TwinSight/Validate workspace UI")]
    public static void ValidateScene()
    {
        if (WorkspaceCameraFeed.LooksLikeJpeg(null) || WorkspaceCameraFeed.LooksLikeJpeg(new byte[] { 1, 2, 3, 4 }))
            throw new Exception("Camera accepted malformed JPEG bytes.");
        var oversized = new byte[4 * 1024 * 1024 + 1];
        oversized[0] = 0xff; oversized[1] = 0xd8; oversized[oversized.Length - 2] = 0xff; oversized[oversized.Length - 1] = 0xd9;
        if (WorkspaceCameraFeed.LooksLikeJpeg(oversized)) throw new Exception("Camera accepted oversized data.");
        // Syntactically framed SOF declares a huge image despite tiny compressed input.
        byte[] decompressionBomb = { 0xff, 0xd8, 0xff, 0xc0, 0, 11, 8, 0xff, 0xff, 0xff, 0xff, 1, 1, 0x11, 0, 0xff, 0xd9 };
        if (WorkspaceCameraFeed.LooksLikeJpeg(decompressionBomb)) throw new Exception("Camera accepted excessive decoded dimensions.");
        byte[] truncatedFrame = { 0xff, 0xd8, 0xff, 0xc0, 0, 20, 8, 0, 8, 0, 8, 0xff, 0xd9 };
        if (WorkspaceCameraFeed.LooksLikeJpeg(truncatedFrame)) throw new Exception("Camera accepted truncated SOF data.");
        var view = UnityEngine.Object.FindAnyObjectByType<TeleopWorkspaceView>();
        if (!view || !view.cameraFeed || !view.cameraFeed.displayScreen || !view.cameraFeed.simulationCamera)
            throw new Exception("Workspace camera/UI references are incomplete.");
        view.Configure();
        int count = view.videoCanvas.transform.childCount;
        view.Configure();
        if (view.videoCanvas.transform.childCount != count) throw new Exception("UI configuration duplicated controls.");
        var buttons = view.videoCanvas.GetComponentsInChildren<Button>();
        if (buttons.Count(button => button.name.StartsWith("Action ")) != 5)
            throw new Exception("Missing operator action buttons.");
        var lifecycle = view.GetComponent<ArmLifecyclePanel>();
        if (!lifecycle || !lifecycle.status || buttons.Count(button => button.transform.parent.name == "Arm lifecycle panel") != 10)
            throw new Exception("Missing lifecycle status or transition controls.");
        if (buttons.Any(button => button.transform.parent.name == "Arm lifecycle panel" && button.interactable))
            throw new Exception("Lifecycle controls enabled without authoritative backend status.");
        if (view.cameraFeed.clocksSynchronized) throw new Exception("Camera clock synchronization must default to unverified.");
        Debug.Log("WORKSPACE_UI_CHECKS_PASSED JPEG bounds, camera references, idempotent controls, five operator buttons, unverified clocks");
    }

    // Call from the coordinated offline Play-mode harness after Start has run.
    public static void ValidatePlayingCamera()
    {
        var feed = UnityEngine.Object.FindAnyObjectByType<WorkspaceCameraFeed>();
        if (!feed || !feed.offlineSource || !feed.IsFresh || !feed.SourceLabel.Contains("SIMULATED"))
            throw new Exception("Offline camera is not fresh and explicitly labeled simulated.");
        const BindingFlags flags = BindingFlags.Instance | BindingFlags.NonPublic;
        var receive = typeof(WorkspaceCameraFeed).GetMethod("ReceiveCompressed", flags);
        var update = typeof(WorkspaceCameraFeed).GetMethod("Update", flags);
        var next = typeof(WorkspaceCameraFeed).GetField("nextFrame", flags);
        var receipt = typeof(WorkspaceCameraFeed).GetField("lastDecodedReceipt", flags);
        var texture = new Texture2D(8, 8, TextureFormat.RGB24, false);
        try
        {
            texture.SetPixels(Enumerable.Repeat(Color.gray, 64).ToArray());
            texture.Apply();
            var message = new CompressedImageMsg();
            message.format = "jpeg";
            message.data = texture.EncodeToJPG();
            // Exercise the real JPEG decoder without subscribing or opening ROS networking.
            feed.offlineSource = false;
            receive.Invoke(feed, new object[] { message });
            next.SetValue(feed, 0d);
            update.Invoke(feed, null);
            if (!feed.IsFresh || feed.displayScreen.texture.width != 8)
                throw new Exception("Valid JPEG did not reach the operator display.");
            double before = (double)receipt.GetValue(feed);
            message.data = new byte[] { 1, 2, 3, 4 };
            receive.Invoke(feed, new object[] { message });
            if ((double)receipt.GetValue(feed) != before) throw new Exception("Invalid JPEG refreshed camera freshness.");
            receipt.SetValue(feed, Time.realtimeSinceStartupAsDouble - feed.staleAfterSeconds - 1);
            if (feed.IsFresh || !feed.TimingLabel.Contains("STALE")) throw new Exception("Stale video was not identified.");
        }
        finally
        {
            feed.SetSource(true);
            UnityEngine.Object.Destroy(texture);
        }
        Debug.Log("WORKSPACE_CAMERA_PLAY_CHECKS_PASSED simulated source, real JPEG decode, invalid rejection, stale frame warning, no ROS subscription");
    }
}
