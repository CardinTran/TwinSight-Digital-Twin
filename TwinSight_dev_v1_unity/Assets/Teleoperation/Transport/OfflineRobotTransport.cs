using UnityEngine;

namespace TwinSight.Teleoperation
{
    public class OfflineRobotTransport : RobotTransport
    {
        [Min(0)] public float communicationDelaySeconds, movementDelaySeconds, feedbackDelaySeconds;
        [Min(.1f)] public float watchdogSeconds = .5f;
        public bool simulateDisconnected, simulateStaleFeedback, simulateFault;
        public bool simulatePowerLoss,simulateVoltageDrop,simulateOvercurrent,simulateInitializationFailure,simulateMissingCalibration;
        public bool simulateMissingFeedback,simulateControllerRestart,simulateUnknownStart,simulateInsufficientHolding;
        [Min(0)] public float simulatedHoldingLoadRatio;
        public TextAsset lifecycleConfigurationAsset;
        public RobotLifecycleBackend Backend {get;private set;}
        public SimulatedRobot Model => Backend==null?null:Backend.Model;
        bool previousRestart,previousUnknown;
        readonly RobotFeedback empty = new RobotFeedback { source = "SIMULATED / offline", status = "Not initialized" };
        public override RobotFeedback Feedback => Backend == null ? empty : Backend.Feedback;
        public override LifecycleSnapshot Lifecycle=>Backend==null?LifecycleSnapshot.Unsupported():Backend.Status;
        public override void Initialize(RobotConfiguration configuration)
        {
            var file=lifecycleConfigurationAsset?lifecycleConfigurationAsset:Resources.Load<TextAsset>("arm_lifecycle.simulation");
            LifecycleConfiguration settings=null;
            try {if(file)settings=LifecycleConfiguration.Parse(file.text);}
            catch(System.ArgumentException){ }
            Backend=new RobotLifecycleBackend(configuration,settings);
            previousRestart=previousUnknown=false;
        }
        public override void Tick(double now, float dt)
        {
            if (Model == null) return;
            Model.commandDelay = communicationDelaySeconds; Model.movementDelay = movementDelaySeconds;
            Model.feedbackDelay = feedbackDelaySeconds; Model.watchdogSeconds = Mathf.Max(.1f, watchdogSeconds);
            Model.staleFeedback = simulateStaleFeedback; Model.SetConnection(!simulateDisconnected); Model.SetFault(simulateFault);
            Backend.powerLoss=simulatePowerLoss;Backend.voltageDrop=simulateVoltageDrop;Backend.overcurrent=simulateOvercurrent;
            Backend.initializationFailure=simulateInitializationFailure;Backend.missingCalibration=simulateMissingCalibration;
            Backend.missingFeedback=simulateMissingFeedback;
            Backend.controllerFault=simulateFault||!RobotConfiguration.Finite(communicationDelaySeconds)||communicationDelaySeconds<0||
                !RobotConfiguration.Finite(movementDelaySeconds)||movementDelaySeconds<0||!RobotConfiguration.Finite(feedbackDelaySeconds)||feedbackDelaySeconds<0||
                !RobotConfiguration.Finite(watchdogSeconds)||watchdogSeconds<=0||!RobotConfiguration.Finite(simulatedHoldingLoadRatio)||simulatedHoldingLoadRatio<0;
            Backend.insufficientHolding=simulateInsufficientHolding;Backend.simulatedHoldingLoadRatio=simulatedHoldingLoadRatio;
            if((simulateControllerRestart&&!previousRestart)||(simulateUnknownStart&&!previousUnknown))Backend.Restart();
            previousRestart=simulateControllerRestart;previousUnknown=simulateUnknownStart;
            Backend.Tick(now,dt);
        }
        public override bool RequestLifecycle(string action,bool confirmed=false)=>Backend!=null&&Backend.Request(action,confirmed);
        public override void RequestEnable(bool enabled) { Backend?.Request(enabled?"enable":"disable"); }
        public override bool SendCommand(RobotCommand command) => Backend != null && Backend.Send(command);
        public override void Stop(string reason) { Backend?.Stop(reason); }
        public override void Shutdown() { Stop("Offline controller stopped"); }
    }
}
