using System;
using NUnit.Framework;
using TwinSight.Teleoperation;
using UnityEngine;

public class LifecycleTests
{
    RobotConfiguration robot;
    LifecycleConfiguration config;
    RobotLifecycleBackend backend;
    double clock;
    [SetUp] public void Setup()
    {
        robot=new RobotConfiguration();
        config=new LifecycleConfiguration {
            model_id="TwinSightRoboticArm-CAD-v1",units="rad",simulation_only=true,
            joint_names=(string[])robot.names.Clone(),profiles=new LifecycleProfiles {
                PARK=new double[6],HOME=new[]{0,.1,-.1,.1,0,-.1},TEST=new double[6]},
            max_velocity_rad_s=new[]{.15,.15,.15,.15,.15,.15},
            max_acceleration_rad_s2=new[]{.3,.3,.3,.3,.3,.3}};
        backend=new RobotLifecycleBackend(robot,config);clock=0;backend.Tick(0,0);
    }
    void Advance(double duration)
    {
        int steps=(int)Math.Ceiling(duration/.01);
        for(int i=0;i<steps;i++){clock+=.01;backend.Tick(clock,.01f);}
    }
    void Ready()
    {
        Assert.IsTrue(backend.Request("confirm_parked",true));
        Assert.IsTrue(backend.Request("initialize"));Advance(3);
        Assert.AreEqual("READY",backend.Status.state,backend.Status.fault_reason);
    }
    RobotCommand Command(long sequence=1) => new RobotCommand {sequence=sequence,sentAt=clock,utcStamp=RosCoordinates.UtcNow,joints=new[]{.1,.1,-.1,0,0,.1}};
    [Test] public void UnknownRejectsMotionAndRequiresExplicitSupportedPark()
    {
        Assert.AreEqual("UNKNOWN",backend.Status.state);Assert.IsFalse(backend.Status.position_valid);
        Assert.IsFalse(backend.Request("initialize"));Assert.IsFalse(backend.Request("enable"));
        Assert.IsFalse(backend.Send(Command()));Assert.IsFalse(backend.Request("confirm_parked"));
        Assert.IsTrue(backend.Request("confirm_parked",true));Assert.AreEqual("PARKED",backend.Status.state);
    }
    [Test] public void StartupIsAsynchronousAndNeverClaimsMeasuredArrival()
    {
        backend.Request("confirm_parked",true);backend.Request("initialize");
        Assert.AreEqual("INITIALIZING",backend.Status.state);Assert.IsFalse(backend.Feedback.enabled);
        Advance(.06);Assert.AreEqual("PREFLIGHT_CHECK",backend.Status.state);
        Advance(.06);Assert.AreEqual("SERVO_ENABLING",backend.Status.state);
        Advance(3);Assert.AreEqual("READY",backend.Status.state);
        Assert.IsTrue(backend.Status.outputs_enabled);Assert.IsTrue(backend.Status.command_complete);
        Assert.IsFalse(backend.Status.physical_arrival_verified);Assert.IsFalse(backend.Status.measured_available);
        Assert.IsEmpty(backend.Status.measured);Assert.AreEqual("simulated_actual",backend.Status.position_source);
        Assert.IsFalse(backend.Feedback.enabled);Assert.IsFalse(backend.Send(Command()));
    }
    [Test] public void ExternalSequenceOneWorksAfterHundredsOfTrajectoryCommandsAndStopRequiresReenable()
    {
        Ready();Assert.IsTrue(backend.Request("enable"));Assert.IsTrue(backend.Send(Command()));
        backend.Stop("operator stop");Assert.AreEqual("READY",backend.Status.state);
        Assert.IsFalse(backend.Feedback.enabled);Assert.IsFalse(backend.Send(Command(2)));
        Advance(.1);Assert.AreEqual("READY",backend.Status.state);
        Assert.IsTrue(backend.Request("enable"));Assert.IsTrue(backend.Send(Command(1)));
    }
    [Test] public void ReplayAndInvalidCommandsFaultWithoutRemovingHoldingIntent()
    {
        Ready();backend.Request("enable");Assert.IsTrue(backend.Send(Command()));
        Assert.IsFalse(backend.Send(Command()));Assert.AreEqual("FAULT",backend.Status.state);
        Assert.IsTrue(backend.Status.outputs_enabled);Assert.IsFalse(backend.Request("reset_fault"));
        Assert.IsFalse(backend.Request("confirm_support"));Assert.IsTrue(backend.Request("confirm_support",true));
        Assert.IsFalse(backend.Status.outputs_enabled);Assert.IsTrue(backend.Request("reset_fault"));
        Assert.AreEqual("UNKNOWN",backend.Status.state);Assert.IsFalse(backend.Status.position_valid);
    }
    [Test] public void ParkNeedsSupportDeclarationAndShutdownDoesNotInventPowerSwitch()
    {
        Ready();Assert.IsTrue(backend.Request("park"));Advance(3);
        Assert.AreEqual("PARKING",backend.Status.state);Assert.IsTrue(backend.Status.command_complete);
        Assert.IsFalse(backend.Status.support_confirmed);Assert.IsFalse(backend.Request("shutdown"));
        Assert.IsTrue(backend.Request("confirm_support",true));Assert.IsTrue(backend.Status.support_confirmed);
        Assert.IsFalse(backend.Status.Can("confirm_parked"));Assert.IsFalse(backend.Request("confirm_parked",true));
        Assert.IsTrue(backend.Request("shutdown"));Advance(.02);
        Assert.AreEqual("PARKED",backend.Status.state);Assert.IsFalse(backend.Status.outputs_enabled);
        Assert.IsFalse(backend.Status.servo_power_known);Assert.IsFalse(backend.Status.capabilities.servo_power_switch);
    }
    [TestCase(true,false,"servo_initialization_failed")]
    [TestCase(false,true,"preflight_failed")]
    public void MissingCalibrationOrInitializationFailureRejectsStartup(bool initFailure,bool calibration,string code)
    {
        backend.initializationFailure=initFailure;backend.missingCalibration=calibration;
        backend.Request("confirm_parked",true);backend.Request("initialize");Advance(.5);
        Assert.AreEqual("FAULT",backend.Status.state);Assert.AreEqual(code,backend.Status.fault_code);
        Assert.IsFalse(backend.Status.outputs_enabled);
    }
    [Test] public void PhysicalModeRejectsIllustrativeSimulationProfiles()
    {
        Assert.Throws<ArgumentException>(()=>config.Validate(robot,false));
        var physical=new RobotLifecycleBackend(robot,config,simulationOnly:false);
        Assert.IsFalse(physical.Request("confirm_parked",true));Assert.IsFalse(physical.Request("initialize"));
    }
    [Test] public void PowerLossInvalidatesPoseAndRecoveryDoesNotResume()
    {
        backend.Request("confirm_parked",true);backend.Request("initialize");backend.powerLoss=true;Advance(.01);
        Assert.AreEqual("POWER_OFF",backend.Status.state);Assert.IsFalse(backend.Status.position_valid);
        Assert.IsFalse(backend.Request("reset_fault"));backend.powerLoss=false;Advance(.05);
        Assert.AreEqual("POWER_OFF",backend.Status.state);Assert.IsTrue(backend.Status.servo_power_known);Assert.IsTrue(backend.Status.servo_power_on);
        Assert.IsTrue(backend.Request("reset_fault"));
        Assert.AreEqual("UNKNOWN",backend.Status.state);Assert.IsFalse(backend.Request("enable"));
    }
    [TestCase("home")][TestCase("park")]
    public void DisconnectInterruptsTrajectoryWithoutAutomaticParkingOrRecovery(string action)
    {
        Ready();Assert.IsTrue(backend.Request(action));Advance(.1);backend.Model.SetConnection(false);Advance(.01);
        Assert.AreEqual("FAULT",backend.Status.state);Assert.AreEqual("communication_lost",backend.Status.fault_code);
        backend.Model.SetConnection(true);Advance(.1);Assert.AreEqual("FAULT",backend.Status.state);
        Assert.IsTrue(backend.Status.outputs_enabled);
    }
    [Test] public void CancelledHomingRequiresSupportedReleaseAndFreshInitialization()
    {
        Ready();backend.Request("home");Assert.IsTrue(backend.Request("cancel"));
        Assert.AreEqual("FAULT",backend.Status.state);Assert.IsFalse(backend.Request("enable"));
        Assert.IsTrue(backend.Request("confirm_support",true));Assert.IsTrue(backend.Request("reset_fault"));
        Assert.IsFalse(backend.Request("initialize"));Assert.IsTrue(backend.Request("confirm_parked",true));
    }
    [Test] public void StaleFeedbackAndTeleoperationLeaseFault()
    {
        Ready();backend.Request("enable");backend.Send(Command());Advance(.6);
        Assert.AreEqual("FAULT",backend.Status.state);Assert.AreEqual("command_timeout",backend.Status.fault_code);
    }
    [Test] public void RequestedCommandedAndEstimatedRemainSeparateWithLatency()
    {
        Ready();backend.Model.movementDelay=.2;backend.Request("enable");var command=Command();
        Assert.IsTrue(backend.Send(command));Assert.AreEqual(.1,backend.Status.requested[0]);
        Assert.AreNotEqual(backend.Status.requested[0],backend.Status.estimated[0]);
        command.joints[0]=.4;Assert.AreEqual(.1,backend.Status.commanded[0]);Assert.IsEmpty(backend.Status.measured);
    }
    [Test] public void RestartForgetsReferenceAndNeverAutomaticallyEnables()
    {
        Ready();backend.Restart();Assert.AreEqual("UNKNOWN",backend.Status.state);
        Assert.IsFalse(backend.Status.position_valid);Assert.IsFalse(backend.Status.outputs_known);
        Assert.IsFalse(backend.Feedback.enabled);Assert.IsFalse(backend.Request("enable"));
        Assert.IsFalse(backend.Request("confirm_parked",true));Assert.IsTrue(backend.Request("confirm_support",true));
        Assert.AreEqual("UNKNOWN",backend.Status.state);Assert.IsFalse(backend.Status.position_valid);
        Assert.IsTrue(backend.Request("confirm_parked",true));
    }
    [Test] public void QuinticTrajectoryRespectsAnalyticVelocityAccelerationAndEndpoints()
    {
        var trajectory=new LifecycleTrajectory(new[]{0d},new[]{1d},new[]{.2},new[]{.3},1);
        Assert.AreEqual(0,trajectory.Sample(0)[0]);Assert.AreEqual(1,trajectory.Sample(trajectory.Duration)[0]);
        double h=trajectory.Duration/10000;
        for(int i=1;i<9999;i+=10)
        {
            double t=i*h,a=trajectory.Sample(t-h)[0],b=trajectory.Sample(t)[0],c=trajectory.Sample(t+h)[0];
            Assert.LessOrEqual(Math.Abs((c-a)/(2*h)),.2+1e-6);
            Assert.LessOrEqual(Math.Abs((c-2*b+a)/(h*h)),.3+1e-5);
        }
    }
    [Test] public void ConfigurationRejectsWrongOrderOutOfRangeAndUnboundedTrajectory()
    {
        config.joint_names[0]="wrong";Assert.Throws<ArgumentException>(()=>config.Validate(robot,true));
        config.joint_names[0]=robot.names[0];config.profiles.HOME[0]=100;
        Assert.Throws<ArgumentException>(()=>config.Validate(robot,true));
        Assert.Throws<ArgumentException>(()=>new LifecycleTrajectory(new[]{0d},new[]{1d},new[]{double.NaN},new[]{1d},1));
    }
}
