using System;
using NUnit.Framework;
using TwinSight.Teleoperation;
using UnityEngine;

public class TransportTests
{
    RobotConfiguration config;
    SimulatedRobot robot;

    [SetUp]
    public void SetUp()
    {
        config = new RobotConfiguration();
        robot = new SimulatedRobot(config);
        robot.Tick(0, 0);
    }
    RobotCommand Command(double time, long sequence, double gripper = .2, Vector3 baseSpeed = default)
    {
        var joints = new double[6]; joints[0] = .2; joints[5] = gripper;
        return new RobotCommand { sentAt = time, utcStamp = RosCoordinates.UtcNow, sequence = sequence, joints = joints, baseVelocity = baseSpeed };
    }

    [Test]
    public void StartsDisabledAndRejectsCommandsUntilExplicitEnable()
    {
        Assert.That(robot.Feedback.enabled, Is.False);
        Assert.That(robot.Send(Command(0, 0)), Is.False);
        robot.Enable(true);
        Assert.That(robot.Send(Command(0, 0)), Is.True);
    }

    [Test]
    public void CommandedAndReportedJointsRemainSeparateWithMovementDelay()
    {
        robot.commandDelay = .1; robot.movementDelay = .1;
        robot.Enable(true); robot.Send(Command(0, 0));
        robot.Tick(.1, .1f);
        Assert.That(robot.Feedback.joints[0], Is.Zero);
        robot.Tick(.2, .1f);
        Assert.That(robot.CommandedJoints[0], Is.EqualTo(.2));
        Assert.That(robot.Feedback.joints[0], Is.GreaterThan(0).And.LessThan(.2));
        Assert.That(robot.Feedback.joints[5], Is.GreaterThan(0).And.LessThan(.2), "Gripper is a separately reported joint.");
    }

    [Test]
    public void MotionIsVelocityAndAccelerationBounded()
    {
        robot.Enable(true); robot.Send(Command(0, 0));
        robot.Tick(.1, .1f);
        double first = robot.Feedback.joints[0];
        Assert.That(first, Is.LessThanOrEqualTo(.5 * config.maxAcceleration[0] * .1 * .1 + .001));
        robot.Tick(.2, .1f);
        double secondStep = robot.Feedback.joints[0] - first;
        Assert.That(secondStep, Is.LessThanOrEqualTo(config.maxVelocity[0] * .1 + 1e-6));
    }

    [Test]
    public void WatchdogAndStopRequireExplicitReenable()
    {
        robot.Enable(true); robot.Send(Command(0, 0));
        robot.Tick(.6, .1f);
        Assert.That(robot.Feedback.enabled, Is.False);
        Assert.That(robot.Send(Command(.6, 1)), Is.False);
        robot.Enable(true);
        Assert.That(robot.Send(Command(.6, 1)), Is.True);
        robot.Stop("Operator stop");
        Assert.That(robot.Send(Command(.6, 2)), Is.False);
    }

    [Test]
    public void DisconnectClearsDelayedCommandsAndRequiresNewFeedbackAndEnable()
    {
        robot.commandDelay = .2;
        robot.Enable(true); robot.Send(Command(0, 0));
        long epoch = robot.Feedback.connectionEpoch;
        robot.SetConnection(false); robot.Tick(.1, .1f);
        robot.SetConnection(true); robot.Enable(true);
        Assert.That(robot.Feedback.enabled, Is.False, "Old feedback cannot enable a reconnected controller.");
        robot.Tick(.2, .1f); robot.Enable(true); robot.Tick(.25, .05f);
        Assert.That(robot.Feedback.connectionEpoch, Is.GreaterThan(epoch));
        Assert.That(robot.Feedback.joints[0], Is.Zero, "Pre-disconnect command must not survive reconnect.");
    }

    [Test]
    public void InvalidReplayAndJointLimitsLatchStop()
    {
        robot.Enable(true);
        var invalid = Command(0, 0); invalid.joints[1] = double.NaN;
        Assert.That(robot.Send(invalid), Is.False); Assert.That(robot.Feedback.enabled, Is.False);
        robot.Enable(true);
        invalid = Command(0, 1); invalid.joints[1] = config.maximumRad[1] + .01;
        Assert.That(robot.Send(invalid), Is.False);
        robot.Enable(true);
        Assert.That(robot.Send(Command(0, 2)), Is.True);
        Assert.That(robot.Send(Command(0, 2)), Is.False);
    }

    [Test]
    public void FaultAndStaleFeedbackNeverResumeAutomatically()
    {
        robot.Enable(true); robot.SetFault(true);
        Assert.That(robot.Feedback.faulted, Is.True);
        robot.SetFault(false); robot.Tick(.1, .1f);
        Assert.That(robot.Feedback.enabled, Is.False);
        robot.Enable(true); robot.staleFeedback = true; robot.Tick(.2, .1f);
        Assert.That(robot.Feedback.enabled, Is.False);
        double lastReport = robot.Feedback.receivedAt;
        robot.Tick(.3, .1f);
        Assert.That(robot.Feedback.receivedAt, Is.EqualTo(lastReport));
        robot.staleFeedback = false; robot.Tick(.4, .1f);
        Assert.That(robot.Feedback.enabled, Is.False);
    }

    [Test]
    public void FeedbackDelayPreservesSourceSampleAgeAndUtcConvention()
    {
        robot.feedbackDelay = .2;
        robot.Tick(.1, .1f); robot.Tick(.2, .1f); robot.Tick(.31, .11f);
        Assert.That(robot.Feedback.receivedAt, Is.EqualTo(.31).Within(1e-9));
        Assert.That(robot.Feedback.sourceUtc, Is.GreaterThan(1_000_000_000));
        Assert.That(robot.Feedback.sourceUtc, Is.LessThan(RosCoordinates.UtcNow + 1));
    }

    [Test]
    public void CoordinatesPreserveForwardLeftAndCounterclockwiseYaw()
    {
        Assert.That(RosCoordinates.Position(1, 0, 0), Is.EqualTo(Vector3.forward));
        Assert.That(RosCoordinates.Position(0, 1, 0), Is.EqualTo(Vector3.left));
        var rotation = RosCoordinates.Rotation(0, 0, Math.Sin(Math.PI / 4), Math.Cos(Math.PI / 4));
        Assert.That(Vector3.Distance(rotation * Vector3.forward, Vector3.left), Is.LessThan(1e-5));
    }

    [Test]
    public void SimulatedBaseSupportsLateralMotionAndStops()
    {
        robot.Enable(true); robot.Send(Command(0, 0, baseSpeed: new Vector3(0, .1f, 0)));
        robot.Tick(.1, .1f); robot.Tick(.2, .1f);
        Assert.That(robot.Feedback.basePosition.x, Is.LessThan(0));
        Assert.That(robot.Feedback.basePosition.z, Is.EqualTo(0).Within(1e-6));
        robot.Stop("stop");
        Assert.That(robot.Feedback.baseVelocity, Is.EqualTo(Vector3.zero));
    }

    [Test]
    public void InvalidConfigurationAndTimeAreRejected()
    {
        config.maxAcceleration[0] = 0;
        Assert.Throws<ArgumentException>(() => new SimulatedRobot(config));
        Assert.Throws<ArgumentException>(() => robot.Tick(double.NaN, .1f));
        Assert.Throws<ArgumentException>(() => robot.Tick(-1, .1f));
    }
}
