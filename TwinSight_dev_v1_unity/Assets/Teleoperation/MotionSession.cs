using System;

namespace TwinSight.Teleoperation
{
    public enum ControlMode { Arm, MobileBase }
    public enum MotionState { Disabled, AwaitingEnable, Enabled, Stopped, Faulted }

    // Input/connection recovery never enables motion. A new operator enable edge is required.
    public sealed class MotionSession
    {
        public ControlMode Mode { get; private set; } = ControlMode.Arm;
        public MotionState State { get; private set; } = MotionState.Disabled;
        public string Reason { get; private set; } = "Motion disabled";
        public bool CanCommand => State == MotionState.Enabled;
        public bool StopRequired { get; private set; }
        public double FeedbackTimeout = 0.5;
        public double EnableTimeout = 1.5;
        long epoch = -1;
        double enableRequested;

        public void SetMode(ControlMode mode)
        {
            if (Mode == mode) return;
            Mode = mode;
            Stop("Control mode changed - enable again");
        }

        public void Stop(string reason, bool fault = false)
        {
            State = fault ? MotionState.Faulted : MotionState.Stopped;
            Reason = reason;
            StopRequired = true;
        }

        public void AcknowledgeStop() { StopRequired = false; }

        public bool TryEnable(double now, RobotFeedback feedback, bool headTracked, bool inputTracked)
        {
            string problem = Problem(now, feedback, headTracked, inputTracked);
            if (problem != null) { Reason = problem; return false; }
            epoch = feedback.connectionEpoch;
            State = MotionState.AwaitingEnable;
            Reason = "Waiting for controller enable";
            StopRequired = false;
            enableRequested = now;
            return true;
        }

        public void Observe(double now, RobotFeedback feedback, bool headTracked, bool inputTracked)
        {
            if (feedback != null && feedback.connected)
            {
                if (epoch >= 0 && epoch != feedback.connectionEpoch)
                    Stop("Connection recovered - enable again");
                epoch = feedback.connectionEpoch;
            }
            string problem = Problem(now, feedback, headTracked, inputTracked);
            if (State != MotionState.Enabled && State != MotionState.AwaitingEnable)
            {
                if (problem != null) Reason = problem;
                return;
            }
            if (problem != null)
            {
                Stop(problem, feedback != null && feedback.faulted);
                return;
            }
            if (State == MotionState.AwaitingEnable)
            {
                if (feedback.enabled) { State = MotionState.Enabled; Reason = "Motion enabled"; }
                else if (now - enableRequested > EnableTimeout) Stop("Enable acknowledgement timed out");
            }
            else if (!feedback.enabled) Stop("Controller stopped - enable again");
        }

        string Problem(double now, RobotFeedback feedback, bool headTracked, bool inputTracked)
        {
            if (!headTracked || !inputTracked) return "Tracking unavailable - enable again when restored";
            if (feedback == null || !feedback.connected) return "Disconnected - enable again after reconnect";
            if (feedback.faulted) return "Controller fault: " + feedback.status;
            if (double.IsNaN(now) || double.IsInfinity(now) ||
                double.IsNaN(feedback.receivedAt) || double.IsInfinity(feedback.receivedAt) ||
                now - feedback.receivedAt > FeedbackTimeout || feedback.receivedAt - now > 0.05)
                return "Feedback stale - enable again after recovery";
            return null;
        }
    }
}
