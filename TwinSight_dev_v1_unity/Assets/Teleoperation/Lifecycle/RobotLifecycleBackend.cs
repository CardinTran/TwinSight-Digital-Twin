using System;
using UnityEngine;

namespace TwinSight.Teleoperation
{
    // Authoritative offline ROBOT backend. Unity input only requests transitions.
    // Its hardware semantics mirror the robot-side lifecycle; it never controls GPIO.
    public sealed class RobotLifecycleBackend
    {
        readonly RobotConfiguration robot;
        readonly LifecycleConfiguration settings;
        readonly bool simulation;
        public SimulatedRobot Model {get;}
        public LifecycleSnapshot Status {get;}=new LifecycleSnapshot();
        public RobotFeedback Feedback {get;private set;}=new RobotFeedback();
        public bool initializationFailure,missingCalibration,missingFeedback,powerLoss,voltageDrop,overcurrent,insufficientHolding,controllerFault;
        public double simulatedHoldingLoadRatio;
        public Func<double[],bool> CollisionValidator;
        string configurationProblem;
        double now,entered,operationStarted,lastCommand=double.NegativeInfinity,trajectoryStarted,enableBoundary;
        long commandSequence;
        long lastTeleopSequence=-1;
        bool observedPowerLoss;
        LifecycleTrajectory trajectory;
        double[] requested,commanded;
        bool shutdownPending;

        public RobotLifecycleBackend(RobotConfiguration configuration,LifecycleConfiguration lifecycle,SimulatedRobot model=null,bool simulationOnly=true)
        {
            robot=configuration;robot.Validate();settings=lifecycle;simulation=simulationOnly;
            Model=model??new SimulatedRobot(robot);
            requested=new double[robot.names.Length];commanded=(double[])requested.Clone();
            Status.joint_names=(string[])robot.names.Clone();Status.simulated=simulation;
            Status.mode=simulation?"mock":"real";
            Status.capabilities=new LifecycleCapabilities {pwm_outputs=true,simulation=simulation};
            try {if(settings==null)throw new ArgumentException("Lifecycle JSON profile is missing");settings.Validate(robot,simulation);}
            catch(ArgumentException error){configurationProblem=error.Message;Status.fault_reason=configurationProblem;Status.fault=configurationProblem;}
            Refresh();
        }
        bool Moving => Status.state=="HOMING"||Status.state=="PARKING";
        bool Initializing => Status.state=="INITIALIZING"||Status.state=="PREFLIGHT_CHECK"||Status.state=="SERVO_ENABLING";
        bool Active => Moving||Initializing||Status.state=="READY"||Status.state=="TELEOPERATION";

        public bool Request(string action,bool confirmed=false)
        {
            action=LifecycleSnapshot.Canonical(action);
            if(!Status.Can(action))return false;
            switch(action)
            {
                case "confirm_parked":
                    if(!confirmed||Status.outputs_enabled||configurationProblem!=null||!Model.Feedback.connected||powerLoss)return false;
                    Model.ConfirmSupportedReference(settings.profiles.PARK);
                    requested=(double[])settings.profiles.PARK.Clone();commanded=(double[])requested.Clone();
                    Status.position_valid=true;Status.support_confirmed=true;Status.outputs_enabled=false;Status.outputs_known=true;
                    Status.command_complete=true;SetState("PARKED");break;
                case "initialize":
                    if(configurationProblem!=null||!Status.position_valid||!Status.support_confirmed||!Healthy())return false;
                    Begin("initialize","INITIALIZING");Model.Stop("Initializing with motion disabled");break;
                case "home":
                    if(!Status.position_valid||!Healthy())return false;
                    Model.Enable(true);if(!Model.Feedback.enabled)return false;
                    Begin("home","HOMING");StartTrajectory(settings.profiles.HOME);break;
                case "enable":
                    if(!Status.position_valid||!Status.outputs_enabled||!Healthy())return false;
                    Model.Enable(true);if(!Model.Feedback.enabled)return false;
                    lastTeleopSequence=-1;enableBoundary=now;lastCommand=now;Status.operation="teleoperation";Status.command_complete=true;SetState("TELEOPERATION");break;
                case "disable":Stop("Teleoperation disabled - explicit enable required");break;
                case "park":
                    if(!Status.position_valid||!Healthy())return false;
                    Begin("park","PARKING");Model.Stop("Base stopped for parking");Model.Enable(true);
                    StartTrajectory(settings.profiles.PARK);break;
                case "confirm_support":
                    if(!confirmed)return false;
                    if(Status.state=="FAULT"||Status.state=="UNKNOWN")
                    {
                        Model.Stop("Operator confirmed mechanical support; PWM released");
                        Status.support_confirmed=true;Status.outputs_enabled=false;Status.outputs_known=true;break;
                    }
                    if(Status.state!="PARKING"||!Status.command_complete||!Status.position_valid)return false;
                    Status.support_confirmed=true;SetState("PARKED");
                    if(shutdownPending)SetState("SHUTTING_DOWN");break;
                case "shutdown":
                    shutdownPending=true;
                    if(Status.state=="PARKED"&&Status.support_confirmed)Begin("shutdown","SHUTTING_DOWN");
                    else
                    {
                        if(!Status.position_valid||!Healthy()){shutdownPending=false;return false;}
                        Begin("shutdown","PARKING");Model.Stop("Base stopped for shutdown parking");Model.Enable(true);StartTrajectory(settings.profiles.PARK);
                    }
                    break;
                case "reset_fault":
                    if(!ResetEligible())return false;
                    ResetUnknown("Fault reset - reconfirm supported PARK");break;
                case "cancel":Fault("operation_cancelled","Operation cancelled; outputs held, configuration must be reconfirmed");break;
                default:return false;
            }
            Refresh();return true;
        }
        public void Stop(string reason)
        {
            if(Moving||Initializing){Fault("operation_interrupted",reason);return;}
            Model.Stop(reason);
            if(Status.state=="TELEOPERATION")SetState("READY");
            Status.fault_reason=reason;Status.fault=reason;Refresh();
        }
        public void Restart()
        {
            Model.SetConnection(false);Model.SetConnection(true);Status.outputs_known=false;
            ResetUnknown("Controller restart: physical position and prior support are unknown");
        }
        public bool Send(RobotCommand command)
        {
            if(Status.state!="TELEOPERATION"||!Status.position_valid||!Status.outputs_enabled)return false;
            if(command==null || command.sequence<=lastTeleopSequence || command.sentAt<enableBoundary || (command.joints!=null&&!robot.ValidJoints(command.joints)) || !robot.ValidBase(command.baseVelocity))
            {Fault("invalid_command","Invalid teleoperation command");return false;}
            if(command.joints!=null && CollisionValidator!=null && !CollisionValidator(command.joints))
            {Fault("collision_rejected","Candidate rejected by preliminary geometry validator");return false;}
            var motorCommand=command.Copy();motorCommand.sequence=++commandSequence;
            if(!Model.Send(motorCommand)){Fault("command_rejected","Motor command validation rejected input");return false;}
            lastTeleopSequence=command.sequence;
            lastCommand=now;
            if(command.joints!=null){requested=(double[])command.joints.Clone();commanded=(double[])command.joints.Clone();}
            Refresh();return true;
        }
        public void Tick(double time,float dt)
        {
            if(!RobotConfiguration.Finite(time)||!RobotConfiguration.Finite(dt)||dt<0||time<now)throw new ArgumentException("Invalid lifecycle clock");
            now=time;
            bool externallyStale=Model.staleFeedback;
            Model.staleFeedback=externallyStale||missingFeedback;
            Model.Tick(time,dt);
            Model.staleFeedback=externallyStale;
            if(powerLoss)
            {
                Model.Stop("Simulated supply loss");Status.position_valid=false;Status.support_confirmed=false;
                Status.outputs_enabled=false;Status.outputs_known=false;
                Status.servo_power_known=true;Status.servo_power_on=false;
                observedPowerLoss=true;
                Status.fault_code="power_loss";Status.fault_reason=Status.fault="SIMULATED power loss; software cannot supply holding torque";
                SetState("POWER_OFF");Refresh();return;
            }
            if(observedPowerLoss){Status.servo_power_known=true;Status.servo_power_on=true;observedPowerLoss=false;}
            if(Active)
            {
                if(!Model.Feedback.connected){Fault("communication_lost","Communication lost; blocking new motion and holding outputs");return;}
                if(missingFeedback||Model.staleFeedback||Model.FeedbackAgeSeconds>settings.feedback_timeout_sec)
                {Fault("feedback_stale","Feedback is stale; no automatic parking or restart");return;}
                if(voltageDrop||overcurrent||controllerFault||insufficientHolding||simulatedHoldingLoadRatio>1)
                {Fault(voltageDrop?"voltage_drop":overcurrent?"overcurrent":controllerFault?"controller_fault":"holding_insufficient",
                    "SIMULATED power/holding fault; holding capability is not guaranteed");return;}
            }
            if(Status.state=="INITIALIZING" && now-entered>=.05)
            {
                if(initializationFailure){Fault("servo_initialization_failed","Simulated servo interface initialization failed");return;}
                SetState("PREFLIGHT_CHECK");
            }
            else if(Status.state=="PREFLIGHT_CHECK" && now-entered>=.05)
            {
                if(!Preflight(out string reason)){Fault("preflight_failed",reason);return;}
                SetState("SERVO_ENABLING");
            }
            else if(Status.state=="SERVO_ENABLING")
            {
                if(!Model.Feedback.enabled)
                {
                    // Only a confirmed PARK reference is used, never arbitrary startup angles.
                    Model.Enable(true);
                    if(!Model.Feedback.enabled){Fault("servo_enable_failed","Fresh feedback unavailable for supported activation");return;}
                    Status.outputs_enabled=true;Status.outputs_known=true;
                    Issue(settings.profiles.PARK);
                }
                if(now-entered>=.05){SetState("HOMING");StartTrajectory(settings.profiles.HOME);}
            }
            else if(Moving)
            {
                if(trajectory==null)
                {
                    // PARKING command completion still waits for a human support confirmation.
                    if(Status.command_complete)Issue(commanded);
                }
                else
                {
                    double elapsed=now-trajectoryStarted;
                    if(elapsed>trajectory.Duration*settings.trajectory_timeout_scale+.1)
                    {Fault("trajectory_timeout","Trajectory command generation timed out");return;}
                    var point=trajectory.Sample(elapsed);
                    if(!Issue(point))return;
                    Status.progress=(float)Math.Min(1,elapsed/trajectory.Duration);
                    if(elapsed>=trajectory.Duration)
                    {
                        trajectory=null;Status.command_complete=true;Status.progress=1;
                        if(Status.state=="HOMING")SetState("READY");
                    }
                }
            }
            else if((Status.state=="READY" || (Status.state=="PARKED"&&Status.outputs_enabled)) && Model.Feedback.enabled)Issue(commanded);
            else if(Status.state=="TELEOPERATION" && now-lastCommand>=settings.command_timeout_sec)
            {Fault("command_timeout","Teleoperation command lease expired");return;}
            else if(Status.state=="SHUTTING_DOWN")
            {
                if(!Status.support_confirmed){Fault("support_required","Shutdown cannot release holding outputs without support confirmation");return;}
                Model.Stop("Supported shutdown - PWM outputs released");Status.outputs_enabled=false;Status.outputs_known=true;
                Status.command_complete=true;Status.progress=1;shutdownPending=false;
                // No supply switch exists: PARKED plus outputs off does NOT assert POWER_OFF.
                SetState("PARKED");
            }
            Refresh();
        }
        bool Preflight(out string reason)
        {
            reason=configurationProblem;
            if(reason!=null)return false;
            if(missingCalibration){reason="Required servo calibration is missing (simulated)";return false;}
            if(!Status.position_valid||!Status.support_confirmed){reason="A confirmed mechanically supported PARK reference is required";return false;}
            if(settings.power!=null&&(settings.power.require_voltage||settings.power.require_current))
            {reason="Required power monitoring capability is unavailable";return false;}
            return true;
        }
        bool Healthy() => !powerLoss&&!voltageDrop&&!overcurrent&&!controllerFault&&!insufficientHolding&&simulatedHoldingLoadRatio<=1 && Model.Feedback.connected&&!missingFeedback&&!Model.staleFeedback;
        bool ResetEligible()=>!Status.outputs_enabled&&Healthy()&&!initializationFailure&&!missingCalibration&&configurationProblem==null;
        void Begin(string operation,string state)
        {
            Status.operation_id++;Status.operation=operation;Status.progress=0;Status.command_complete=false;
            Status.physical_arrival_verified=false;Status.fault=Status.fault_code=Status.fault_reason="";
            operationStarted=now;SetState(state);
        }
        void StartTrajectory(double[] target)
        {
            if(!robot.ValidJoints(target)){Fault("invalid_profile","Named pose is invalid");return;}
            if(CollisionValidator!=null && !CollisionValidator(target)){Fault("collision_rejected","Named target rejected by preliminary geometry check");return;}
            Status.support_confirmed=false;requested=(double[])target.Clone();
            trajectory=new LifecycleTrajectory(commanded,target,settings.max_velocity_rad_s,settings.max_acceleration_rad_s2,settings.min_trajectory_duration_sec);
            trajectoryStarted=now;
        }
        bool Issue(double[] target)
        {
            if(!robot.ValidJoints(target)||(CollisionValidator!=null&&!CollisionValidator(target)))
            {Fault("trajectory_invalid","Trajectory point violates limits or preliminary collision proxy");return false;}
            if(!Model.Send(new RobotCommand {sentAt=now,utcStamp=RosCoordinates.UtcNow,sequence=++commandSequence,joints=(double[])target.Clone(),baseVelocity=Vector3.zero}))
            {Fault("trajectory_command_failed","Simulated servo command was rejected");return false;}
            commanded=(double[])target.Clone();return true;
        }
        void Fault(string code,string reason)
        {
            trajectory=null;shutdownPending=false;Model.Stop(reason);Status.support_confirmed=false;
            Status.fault_code=code;Status.fault_reason=Status.fault=reason;Status.command_complete=false;
            // Keep the last PWM/holding intent; do not claim that electrical holding is available.
            SetState("FAULT");Refresh();
        }
        void ResetUnknown(string reason)
        {
            trajectory=null;shutdownPending=false;Model.Stop(reason);
            Status.position_valid=false;Status.support_confirmed=false;
            // Resetting software does not remove PWM or establish supply power.
            Status.command_complete=false;Status.progress=0;Status.operation="";
            Status.fault_code="";Status.fault_reason=Status.fault=reason;SetState("UNKNOWN");Refresh();
        }
        void SetState(string state){if(Status.state!=state){Status.state=state;entered=now;}}
        void Refresh()
        {
            Status.motion_enabled=Status.state=="TELEOPERATION";Status.position_source=Status.position_valid?(simulation?"simulated_actual":"command_estimate"):"unknown";
            Status.requested=(double[])requested.Clone();Status.commanded=(double[])commanded.Clone();
            Status.estimated=Status.position_valid?(double[])Model.Feedback.joints.Clone():Array.Empty<double>();
            Status.measured=Array.Empty<double>();Status.measured_available=false;Status.physical_arrival_verified=false;
            Status.requested_valid=Status.commanded_valid=Status.estimated_valid=Status.position_valid;
            Status.stamp_sec=RosCoordinates.UtcNow;Status.age_sec=Model.FeedbackAgeSeconds;
            Status.estimated_valid=Status.position_valid&&!missingFeedback&&!Model.staleFeedback&&settings!=null&&Status.age_sec<=settings.feedback_timeout_sec;
            Status.torque_warnings=simulatedHoldingLoadRatio>.8?new[]{"SIMULATION: provisional holding load ratio "+simulatedHoldingLoadRatio.ToString("F2")}:Array.Empty<string>();
            Status.power.supply_known=Status.servo_power_known;Status.power.supply_enabled=Status.servo_power_on;
            Status.power.holding_possible=Status.outputs_enabled&&!powerLoss&&!voltageDrop&&!overcurrent&&!insufficientHolding&&simulatedHoldingLoadRatio<=1;
            switch(Status.state)
            {
                case "UNKNOWN":Status.allowed_actions=Status.outputs_enabled?new[]{"confirm_support"}:configurationProblem==null?new[]{"confirm_parked"}:Array.Empty<string>();break;
                case "PARKED":Status.allowed_actions=Status.outputs_enabled?new[]{"initialize","shutdown"}:new[]{"confirm_parked","initialize","shutdown"};break;
                case "READY":Status.allowed_actions=new[]{"home","enable","disable","park","shutdown"};break;
                case "TELEOPERATION":Status.allowed_actions=new[]{"disable","park","shutdown"};break;
                case "INITIALIZING":case "PREFLIGHT_CHECK":case "SERVO_ENABLING":case "HOMING":Status.allowed_actions=new[]{"cancel"};break;
                case "PARKING":Status.allowed_actions=Status.command_complete?new[]{"confirm_support","cancel"}:new[]{"cancel"};break;
                case "FAULT":Status.allowed_actions=Status.outputs_enabled?new[]{"confirm_support"}:ResetEligible()?new[]{"reset_fault"}:Array.Empty<string>();break;
                case "POWER_OFF":Status.allowed_actions=ResetEligible()?new[]{"reset_fault"}:Array.Empty<string>();break;
                default:Status.allowed_actions=Array.Empty<string>();break;
            }
            var source=Model.Feedback;
            Feedback=new RobotFeedback {joints=Status.position_valid?(double[])source.joints.Clone():Array.Empty<double>(),basePosition=source.basePosition,
                baseRotation=source.baseRotation,baseVelocity=Status.motion_enabled?source.baseVelocity:Vector3.zero,sourceUtc=source.sourceUtc,receivedAt=source.receivedAt,
                connectionEpoch=source.connectionEpoch,connected=source.connected,enabled=Status.motion_enabled,faulted=Status.state=="FAULT"||Status.state=="POWER_OFF",
                lifecycle=Status,status=Status.state+(Status.fault_reason.Length>0?" / "+Status.fault_reason:""),source="SIMULATED lifecycle / estimated joint state"};
        }
    }
}
