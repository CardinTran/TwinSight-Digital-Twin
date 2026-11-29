using UnityEngine;

namespace TwinSight.Teleoperation
{
    public class OfflineRobotTransport : RobotTransport
    {
        [Min(0)] public float communicationDelaySeconds, movementDelaySeconds, feedbackDelaySeconds;
        [Min(.1f)] public float watchdogSeconds = .5f;
        public bool simulateDisconnected, simulateStaleFeedback, simulateFault;
        public SimulatedRobot Model { get; private set; }
        readonly RobotFeedback empty = new RobotFeedback { source = "SIMULATED / offline", status = "Not initialized" };
        public override RobotFeedback Feedback => Model == null ? empty : Model.Feedback;
        public override void Initialize(RobotConfiguration configuration) { Model = new SimulatedRobot(configuration); }
        public override void Tick(double now, float dt)
        {
            if (Model == null) return;
            Model.commandDelay = communicationDelaySeconds; Model.movementDelay = movementDelaySeconds;
            Model.feedbackDelay = feedbackDelaySeconds; Model.watchdogSeconds = Mathf.Max(.1f, watchdogSeconds);
            Model.staleFeedback = simulateStaleFeedback; Model.SetConnection(!simulateDisconnected); Model.SetFault(simulateFault);
            Model.Tick(now, dt);
        }
        public override void RequestEnable(bool enabled) { Model?.Enable(enabled); }
        public override bool SendCommand(RobotCommand command) => Model != null && Model.Send(command);
        public override void Stop(string reason) { Model?.Stop(reason); }
        public override void Shutdown() { Stop("Offline controller stopped"); }
    }
}
