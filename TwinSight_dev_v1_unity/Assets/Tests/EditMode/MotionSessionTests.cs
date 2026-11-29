using NUnit.Framework;
using TwinSight.Teleoperation;

public class MotionSessionTests
{
    RobotFeedback Fresh(double time = 1) => new RobotFeedback {
        connected = true, receivedAt = time, connectionEpoch = 1, enabled = false
    };

    [Test] public void ExplicitEnableAndAcknowledgementRequired()
    {
        var session = new MotionSession(); var feedback = Fresh();
        session.Observe(1, feedback, true, true);
        Assert.IsFalse(session.CanCommand);
        Assert.IsTrue(session.TryEnable(1, feedback, true, true));
        Assert.IsFalse(session.CanCommand);
        feedback.enabled = true; session.Observe(1.1, feedback, true, true);
        Assert.IsTrue(session.CanCommand);
    }

    [Test] public void TrackingRecoveryNeverResumesWithoutNewEnable()
    {
        var session = new MotionSession(); var feedback = Fresh();
        session.TryEnable(1, feedback, true, true); feedback.enabled = true;
        session.Observe(1, feedback, true, true);
        session.Observe(1.1, feedback, true, false);
        Assert.IsTrue(session.StopRequired); Assert.IsFalse(session.CanCommand);
        session.Observe(1.2, feedback, true, true);
        Assert.IsFalse(session.CanCommand);
        Assert.IsTrue(session.TryEnable(1.2, feedback, true, true));
        session.Observe(1.2, feedback, true, true); Assert.IsTrue(session.CanCommand);
    }

    [Test] public void DisconnectAndEpochChangeInvalidateEnable()
    {
        var session = new MotionSession(); var feedback = Fresh();
        session.TryEnable(1, feedback, true, true); feedback.enabled = true;
        session.Observe(1, feedback, true, true);
        feedback.connected = false; session.Observe(1.1, feedback, true, true);
        feedback.connected = true; feedback.connectionEpoch++; feedback.receivedAt = 1.2;
        session.Observe(1.2, feedback, true, true); Assert.IsFalse(session.CanCommand);
    }

    [Test] public void StopModeSwitchAndStaleFeedbackLatch()
    {
        var session = new MotionSession(); var feedback = Fresh();
        session.TryEnable(1, feedback, true, true); feedback.enabled = true;
        session.Observe(1, feedback, true, true);
        session.SetMode(ControlMode.MobileBase); Assert.IsFalse(session.CanCommand);
        session.TryEnable(1, feedback, true, true); session.Observe(1, feedback, true, true);
        session.Observe(2, feedback, true, true); Assert.IsFalse(session.CanCommand);
        feedback.receivedAt = 2; session.Observe(2, feedback, true, true); Assert.IsFalse(session.CanCommand);
    }

    [Test] public void FaultAndInvalidTimeRejectEnable()
    {
        var session = new MotionSession(); var feedback = Fresh();
        feedback.faulted = true; Assert.IsFalse(session.TryEnable(1, feedback, true, true));
        feedback.faulted = false; Assert.IsFalse(session.TryEnable(double.NaN, feedback, true, true));
        feedback.receivedAt = double.NaN; Assert.IsFalse(session.TryEnable(1, feedback, true, true));
    }
}
