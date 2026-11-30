using System;
using System.Collections.Generic;
using UnityEngine;

namespace TwinSight.Teleoperation
{
    // Deterministic model shared by the offline adapter and Edit Mode tests.
    public sealed class SimulatedRobot
    {
        readonly RobotConfiguration config;
        readonly Queue<Pending> commands = new Queue<Pending>();
        readonly Queue<Snapshot> reports = new Queue<Snapshot>();
        readonly double[] actual, velocity;
        double[] target;
        Vector3 requestedBase, actualBase, basePosition;
        float yaw;
        double lastCommand = double.NegativeInfinity, now, lastFeedbackTime = double.NegativeInfinity;
        double utcOrigin;
        bool clockInitialized;
        long lastSequence = -1, epoch = 1;
        bool connected = true, enabled, faulted;
        string state = "Disabled";
        public double commandDelay, movementDelay, feedbackDelay, watchdogSeconds = .5;
        public bool staleFeedback;
        public RobotFeedback Feedback { get; private set; }
        public double FeedbackAgeSeconds => now-lastFeedbackTime;
        public double[] CommandedJoints => (double[])target.Clone();
        public double[] SimulatedActualJoints => (double[])actual.Clone();
        // Simulation-only manual placement: never a physical servo command or encoder reading.
        public void ConfirmSupportedReference(double[] values)
        {
            if(enabled||!config.ValidJoints(values))throw new ArgumentException("Supported reference requires disabled valid simulation joints");
            Array.Copy(values,actual,actual.Length);target=(double[])actual.Clone();Array.Clear(velocity,0,velocity.Length);
            commands.Clear();reports.Clear();lastFeedbackTime=now;
            Feedback.joints=(double[])actual.Clone();Feedback.receivedAt=now;Feedback.sourceUtc=utcOrigin+now;
        }
        struct Pending { public double due; public RobotCommand command; }
        struct Snapshot { public double due, sampled; public double[] joints; public Vector3 position, speed; public Quaternion rotation; }

        public SimulatedRobot(RobotConfiguration configuration)
        {
            configuration.Validate(); config = configuration;
            actual = new double[config.names.Length]; velocity = new double[actual.Length];
            for (int i = 0; i < actual.Length; i++) actual[i] = Math.Max(config.minimumRad[i], Math.Min(config.maximumRad[i], 0));
            target = (double[])actual.Clone();
            Feedback = new RobotFeedback { joints = (double[])actual.Clone(), source = "SIMULATED / offline", connected = true, connectionEpoch = epoch };
        }

        public void SetConnection(bool value)
        {
            if (connected == value) return;
            connected = value; epoch++;
            Stop(value ? "Reconnected - enable required" : "Disconnected");
            reports.Clear();
            lastFeedbackTime = double.NegativeInfinity;
            Feedback.connected = value; Feedback.connectionEpoch = epoch;
        }
        public void SetFault(bool value)
        {
            if (faulted == value) return;
            faulted = value;
            Stop(value ? "Simulated controller fault" : "Fault cleared - enable required");
            Feedback.faulted = value;
        }
        public void Enable(bool value)
        {
            if (!value) { Stop("Disabled"); return; }
            if (!connected || faulted || staleFeedback || now - lastFeedbackTime > watchdogSeconds)
            { Stop("Enable rejected - fresh connected feedback required"); return; }
            commands.Clear(); target = (double[])actual.Clone(); requestedBase = Vector3.zero;
            enabled = true; lastCommand = now; state = "Enabled";
            Feedback.enabled = true; Feedback.status = state;
        }
        public void Stop(string reason)
        {
            enabled = false; state = reason; commands.Clear();
            target = (double[])actual.Clone(); Array.Clear(velocity, 0, velocity.Length);
            requestedBase = actualBase = Vector3.zero;
            Feedback.enabled = false; Feedback.baseVelocity = Vector3.zero; Feedback.status = reason;
        }
        public bool Send(RobotCommand command)
        {
            if (!enabled || !connected || faulted || command == null) return false;
            if (!RobotConfiguration.Finite(command.sentAt) || !RobotConfiguration.Finite(command.utcStamp) || command.sentAt > now + 1e-5 || now - command.sentAt >= watchdogSeconds ||
                command.sequence <= lastSequence || !config.ValidBase(command.baseVelocity) ||
                (command.joints != null && !config.ValidJoints(command.joints)))
            { Stop("Invalid or stale command - enable required"); return false; }
            lastSequence = command.sequence;
            // Watchdog freshness comes from source time, not delayed delivery.
            lastCommand = command.sentAt;
            commands.Enqueue(new Pending { due = now + Math.Max(0, commandDelay) + Math.Max(0, movementDelay), command = command.Copy() });
            return true;
        }
        public void Tick(double time, float deltaTime)
        {
            if (!RobotConfiguration.Finite(time) || time < now || !RobotConfiguration.Finite(deltaTime) || deltaTime < 0)
                throw new ArgumentException("Simulation time must advance with a finite nonnegative step.");
            now = time;
            if (!clockInitialized) { utcOrigin = RosCoordinates.UtcNow - now; clockInitialized = true; }
            if (enabled && (!connected || faulted || staleFeedback || now - lastCommand >= watchdogSeconds)) Stop("Watchdog / feedback timeout - enable required");
            while (commands.Count > 0 && commands.Peek().due <= now)
            {
                var pending = commands.Dequeue();
                if (!enabled || now - pending.command.sentAt >= watchdogSeconds) continue;
                if (pending.command.joints != null) target = (double[])pending.command.joints.Clone();
                requestedBase = pending.command.baseVelocity;
            }
            // Bounded integration substeps avoid delayed-frame acceleration spikes.
            float remaining = Math.Min(deltaTime, .25f);
            while (remaining > 0)
            {
                float dt = Math.Min(remaining, .01f); remaining -= dt;
                if (enabled)
                {
                    for (int i = 0; i < actual.Length; i++)
                    {
                        double error = target[i] - actual[i];
                        double desired = Math.Sign(error) * Math.Min(config.maxVelocity[i], Math.Sqrt(2 * config.maxAcceleration[i] * Math.Abs(error)));
                        velocity[i] = MoveTowards(velocity[i], desired, config.maxAcceleration[i] * dt);
                        double step = velocity[i] * dt;
                        if (Math.Sign(step) == Math.Sign(error) && Math.Abs(step) > Math.Abs(error)) { actual[i] = target[i]; velocity[i] = 0; }
                        else actual[i] = Math.Max(config.minimumRad[i], Math.Min(config.maximumRad[i], actual[i] + step));
                    }
                    for (int i = 0; i < 3; i++) actualBase[i] = (float)MoveTowards(actualBase[i], requestedBase[i], config.maximumBaseAcceleration[i] * dt);
                    yaw -= actualBase.z * dt * Mathf.Rad2Deg;
                    basePosition += Quaternion.Euler(0, yaw, 0) * new Vector3(-actualBase.y, 0, actualBase.x) * dt;
                }
            }
            if (connected && !staleFeedback)
            {
                reports.Enqueue(new Snapshot { due = now + Math.Max(0, feedbackDelay), sampled = now, joints = (double[])actual.Clone(),
                    position = basePosition, speed = actualBase, rotation = Quaternion.Euler(0, yaw, 0) });
                while (reports.Count > 0 && reports.Peek().due <= now)
                {
                    var report = reports.Dequeue(); lastFeedbackTime = report.sampled;
                    Feedback = new RobotFeedback { joints = report.joints, basePosition = report.position, baseRotation = report.rotation, baseVelocity = report.speed,
                        sourceUtc = utcOrigin + report.sampled, receivedAt = now, connectionEpoch = epoch, connected = true, enabled = enabled, faulted = faulted,
                        status = state, source = "SIMULATED / offline" };
                }
            }
            Feedback.connected = connected; Feedback.connectionEpoch = epoch; Feedback.enabled = enabled; Feedback.faulted = faulted; Feedback.status = state;
            if (enabled && now - lastFeedbackTime >= watchdogSeconds) Stop("Feedback timeout - enable required");
        }
        static double MoveTowards(double current, double desired, double maximum) => current + Math.Max(-maximum, Math.Min(maximum, desired - current));
    }
}
