using System;
using UnityEngine;
using UnityEngine.UI;
using UnityEngine.Rendering;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Sensor;
using TwinSight.Teleoperation;

// Offline mode renders locally and never creates a ROS connection.
public class WorkspaceCameraFeed : MonoBehaviour
{
    public RawImage displayScreen;
    public Camera simulationCamera;
    public Transform simulationRobot;
    public string imageTopic = "/image_raw/compressed";
    [Range(1, 30)] public float maxFPS = 15;
    [Tooltip("Reject JPEG dimensions before decoding. Default limits are 1920x1080; hard ceiling 4096 per axis and 8 megapixels.")]
    [Range(8, 4096)] public int maximumDecodedWidth = 1920;
    [Range(8, 4096)] public int maximumDecodedHeight = 1080;
    public float staleAfterSeconds = 0.75f;
    [Tooltip("Only show source-to-receipt time after verifying robot and Quest wall-clock synchronization.")]
    public bool clocksSynchronized;
    public bool offlineSource = true;
    public string LastError { get; private set; } = "Waiting for video";
    public double AgeSeconds => lastDecodedReceipt < 0 ? double.PositiveInfinity : Math.Max(0, Time.realtimeSinceStartupAsDouble - lastDecodedReceipt);
    public bool IsFresh => AgeSeconds <= Math.Max(0.05f, staleAfterSeconds);
    public string SourceLabel => offlineSource ? "SIMULATED VIEW - not a robot camera" : "ROS CAMERA - /image_raw/compressed";
    public string TimingLabel
    {
        get
        {
            if (double.IsPositiveInfinity(AgeSeconds)) return "No video frame received";
            string age = "receive age " + AgeSeconds.ToString("0.00") + " s / " + (IsFresh ? "fresh" : "STALE - last image retained");
            if (offlineSource) return age + " / local render";
            if (!clocksSynchronized) return age + " / latency unknown (clocks unverified)";
            return age + (sourceToReceipt >= 0 ? " / source-to-receipt " + sourceToReceipt.ToString("0.000") + " s (synced clocks assumed)" : " / source timestamp unavailable or inconsistent");
        }
    }
    ROSConnection ros;
    Texture2D decoded;
    RenderTexture simulated;
    readonly object bufferLock = new object();
    byte[] pending;
    double pendingReceipt, pendingUtc, pendingSource;
    double lastDecodedReceipt = -1, sourceToReceipt = -1, nextFrame;
    bool initialized, subscribed, started;
    string subscribedTopic;

    void Start() { started = true; SetSource(offlineSource); }
    void OnEnable() { if (started) SetSource(offlineSource); }

    public void SetSource(bool offline)
    {
        if (initialized && offlineSource == offline) return;
        Unsubscribe();
        offlineSource = offline;
        initialized = true;
        lastDecodedReceipt = -1;
        sourceToReceipt = -1;
        LastError = offline ? "Waiting for local simulation camera" : "Waiting for compressed robot image";
        lock (bufferLock) pending = null;
        if (displayScreen) displayScreen.texture = Texture2D.blackTexture;
        if (!Application.isPlaying || !isActiveAndEnabled) return;
        if (offline)
        {
            if (!simulationCamera) { LastError = "Simulation camera is not assigned"; return; }
            if (!simulated)
            {
                simulated = new RenderTexture(640, 360, 24) { name = "Offline simulated robot camera" };
                simulated.Create();
            }
            simulationCamera.enabled = false;
            simulationCamera.cullingMask &= ~(1 << 5); // Never recursively capture the operator panels.
            simulationCamera.targetTexture = simulated;
            if (displayScreen) displayScreen.texture = simulated;
        }
        else
        {
            ros = ROSConnection.GetOrCreateInstance();
            subscribedTopic = imageTopic;
            ros.Subscribe<CompressedImageMsg>(subscribedTopic, ReceiveCompressed);
            subscribed = true;
        }
    }

    public static bool LooksLikeJpeg(byte[] bytes)
    {
        return TryGetJpegDimensions(bytes, out _, out _);
    }

    // Read Start Of Frame dimensions before giving compressed input to Unity's decoder.
    // Encoded-size limits alone do not bound decoded texture allocations.
    public static bool TryGetJpegDimensions(byte[] bytes, out int width, out int height)
    {
        width = height = 0;
        if (bytes == null || bytes.Length < 4 || bytes.Length > 4 * 1024 * 1024 ||
            bytes[0] != 0xff || bytes[1] != 0xd8 || bytes[bytes.Length - 2] != 0xff || bytes[bytes.Length - 1] != 0xd9)
            return false;
        int offset = 2;
        while (offset < bytes.Length - 2)
        {
            if (bytes[offset++] != 0xff) return false;
            while (offset < bytes.Length && bytes[offset] == 0xff) offset++;
            if (offset >= bytes.Length) return false;
            int marker = bytes[offset++];
            if (marker == 0 || marker == 0xd8 || marker == 0xd9 || marker == 0xda) return false;
            if (marker == 1 || marker >= 0xd0 && marker <= 0xd7) continue;
            if (offset + 2 > bytes.Length) return false;
            int length = bytes[offset] * 256 + bytes[offset + 1];
            if (length < 2 || offset + length > bytes.Length) return false;
            bool startOfFrame = marker >= 0xc0 && marker <= 0xcf && marker != 0xc4 && marker != 0xc8 && marker != 0xcc;
            if (startOfFrame)
            {
                if (length < 11) return false;
                int components = bytes[offset + 7];
                if (components < 1 || components > 4 || length != 8 + components * 3) return false;
                height = bytes[offset + 3] * 256 + bytes[offset + 4];
                width = bytes[offset + 5] * 256 + bytes[offset + 6];
                return width > 2 && height > 2 && width <= 4096 && height <= 4096 && (long)width * height <= 8 * 1024 * 1024;
            }
            offset += length;
        }
        return false;
    }

    void ReceiveCompressed(CompressedImageMsg message)
    {
        if (message == null || message.header == null || message.header.stamp == null)
        { LastError = "Rejected image without a timestamp header"; return; }
        if (!TryGetJpegDimensions(message.data, out int width, out int height))
        { LastError = "Rejected malformed JPEG or excessive decoded dimensions"; return; }
        if (width > Mathf.Clamp(maximumDecodedWidth, 8, 4096) || height > Mathf.Clamp(maximumDecodedHeight, 8, 4096))
        { LastError = "Rejected JPEG exceeding configured decode dimensions"; return; }
        string format = (message.format ?? "").ToLowerInvariant();
        if (format.Length > 0 && !format.Contains("jpeg") && !format.Contains("jpg"))
        { LastError = "Unsupported compressed format: expected JPEG"; return; }
        double stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9;
        lock (bufferLock)
        {
            pending = (byte[])message.data.Clone();
            pendingReceipt = Time.realtimeSinceStartupAsDouble;
            pendingUtc = RosCoordinates.UtcNow;
            pendingSource = stamp;
        }
    }

    void Update()
    {
        if (!initialized) SetSource(offlineSource);
        double now = Time.realtimeSinceStartupAsDouble;
        if (now < nextFrame) return;
        nextFrame = now + 1.0 / Mathf.Clamp(maxFPS, 1, 30);
        if (offlineSource) { RenderSimulation(now); return; }
        byte[] bytes;
        double receipt, receiptUtc, source;
        lock (bufferLock)
        {
            bytes = pending; receipt = pendingReceipt; receiptUtc = pendingUtc; source = pendingSource; pending = null;
        }
        if (bytes == null) return;
        if (!decoded) decoded = new Texture2D(2, 2, TextureFormat.RGB24, false) { name = "Robot compressed video" };
        if (!decoded.LoadImage(bytes, false)) { LastError = "JPEG decoding failed; frame rejected"; return; }
        if (decoded.width <= 2 || decoded.height <= 2) { LastError = "Decoded camera frame is empty"; return; }
        if (displayScreen) displayScreen.texture = decoded;
        lastDecodedReceipt = receipt;
        double difference = receiptUtc - source;
        sourceToReceipt = source > 0 && difference >= 0 && difference < 60 ? difference : -1;
        LastError = "";
    }

    void RenderSimulation(double now)
    {
        if (!simulationCamera || !simulated) return;
        // Restore hidden twin renderers only for the explicitly labeled local camera render.
        var renderers = simulationRobot ? simulationRobot.GetComponentsInChildren<Renderer>() : Array.Empty<Renderer>();
        var previous = new bool[renderers.Length];
        try
        {
            for (int i = 0; i < renderers.Length; i++) { previous[i] = renderers[i].enabled; renderers[i].enabled = true; }
            RenderPipeline.SubmitRenderRequest(simulationCamera, new RenderPipeline.StandardRequest { destination = simulated });
            lastDecodedReceipt = now;
            LastError = "";
        }
        finally { for (int i = 0; i < renderers.Length; i++) renderers[i].enabled = previous[i]; }
    }

    void Unsubscribe()
    {
        if (subscribed && ros) ros.Unsubscribe(subscribedTopic);
        subscribed = false;
    }
    void OnDisable() { Unsubscribe(); initialized = false; }
    void OnDestroy()
    {
        Unsubscribe();
        if (simulationCamera && simulationCamera.targetTexture == simulated) simulationCamera.targetTexture = null;
        if (simulated) { simulated.Release(); Destroy(simulated); }
        if (decoded) Destroy(decoded);
    }
}
