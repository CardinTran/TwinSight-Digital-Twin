using System;
using UnityEngine;

// Deterministic checks run by the project's batch validation entry point. All
// fixtures are temporary GameObjects; no saved scene or physical robot is used.
public static class ArmKinematicsChecks
{
    static int assertions;

    public static void Run()
    {
        assertions = 0;
        AnalyticForwardAndCadBind();
        ReachableAndUnreachable();
        ConstrainedDirection();
        MotionAndGripperLimits();
        ValidationIsAtomic();
        using(var fixture=new Fixture(1))
        {
            fixture.arm.gripperJointIndex=-1;
            fixture.arm.joints[0].maximumRad=.35f;
            Assert(fixture.arm.SetAngles(new[]{.35}),"Double feedback at a float-serialized limit accepts rounding");
            Assert(fixture.arm.joints[0].angleRad<=fixture.arm.joints[0].maximumRad,"Rounded feedback is clamped to exact configured bound");
            Assert(!fixture.arm.SetAngles(new[]{.3501}),"True out-of-limit feedback remains rejected");
        }
        CollisionChecks();
        Debug.Log("ARM_KINEMATICS_CHECKS_PASSED " + assertions + " assertions: FK/CAD bind, IK, orientation, rate limits, gripper, validation, collisions");
    }

    static void AnalyticForwardAndCadBind()
    {
        using (var fixture = new Fixture(1))
        {
            var arm = fixture.arm;
            arm.gripperJointIndex = -1;
            arm.joints[0].axis = Vector3.forward;
            arm.joints[0].restRotation = Quaternion.Euler(0, 90, 0);
            arm.toolTip.localPosition = Vector3.up;
            arm.ApplyAngles();
            var before = arm.toolTip.position;
            Pose result = arm.ForwardPose(new[] { Math.PI / 2 });
            Assert(Vector3.Distance(result.position, Vector3.forward) < 0.00001f, "FK uses CAD rest rotation and local joint axis");
            Assert(Vector3.Distance(arm.toolTip.position, before) < 0.000001f, "Hypothetical FK does not mutate live transforms");
            Assert(Math.Abs(arm.joints[0].angleRad) < 0.000001, "Hypothetical FK preserves command angles");
            Assert(arm.SetAngles(new[] { Math.PI / 2 }), "Valid snapshot accepted");
            Assert(Vector3.Distance(arm.toolTip.position, result.position) < 0.00001f, "FK agrees with Unity transform hierarchy");
            fixture.root.transform.localScale = Vector3.one * 0.001f;
            arm.toolTip.localPosition = Vector3.up * 1000;
            Assert(Vector3.Distance(arm.ForwardPose(new[] { Math.PI / 2 }).position, Vector3.forward) < 0.00001f,
                "Uniform millimetre-to-metre root scale is preserved");
        }
    }

    static void ReachableAndUnreachable()
    {
        using (var fixture = new Fixture(6))
        {
            var arm = fixture.arm;
            double[] targetAngles = { 0.2, 0.3, -0.15, 0.1, 0.05, 0 };
            Pose desired = arm.ForwardPose(targetAngles);
            arm.target.SetPositionAndRotation(desired.position, desired.rotation);
            Assert(arm.Solve(), "Position IK accepts a known reachable target from zero");
            Assert(arm.Reached, "Immediate preview arrives within position tolerance");
            var before = arm.Angles();
            Vector3 tipBefore = arm.toolTip.position;
            Assert(!arm.SolvePose(desired.position + Vector3.up * 5, desired.rotation, false, 0.02f), "Unreachable target rejected");
            Assert(Equal(before, arm.Angles()), "Unreachable target does not mutate command angles");
            Assert(Vector3.Distance(tipBefore, arm.toolTip.position) < 1e-7f, "Unreachable target does not move transforms");
            foreach (var joint in arm.joints)
                Assert(joint.angleRad >= joint.minimumRad && joint.angleRad <= joint.maximumRad, "IK enforces joint bounds");
            Assert(arm.SetAngles(new double[6]), "Can reset to a straight seed");
            Pose inward = arm.ForwardPose(new[] { 0.0, -0.3, 0.6, -0.3, 0.0, 0.0 });
            Assert(arm.SolvePose(inward.position, inward.rotation, false, 0.02f),
                "Straight-chain inward target escapes the zero-gradient singularity: " + arm.LastStatus + "; error=" + arm.CandidatePositionErrorMetres);
        }
    }

    static void ConstrainedDirection()
    {
        using (var fixture = new Fixture(6))
        {
            var arm = fixture.arm;
            arm.directionToleranceDegrees = 3;
            arm.toleranceMetres = 0.003f;
            Pose target = arm.ForwardPose(new[] { 0.15, 0.2, -0.15, 0.15, 0.1, 0.0 });
            Assert(arm.SolvePose(target.position, target.rotation, true, 0.02f), "Constrained tool direction has a solution");
            Assert(arm.CandidatePositionErrorMetres <= arm.toleranceMetres, "Orientation IK also satisfies position tolerance");
            Assert(arm.CandidateDirectionErrorDegrees <= 3, "Orientation IK satisfies tool-direction tolerance");
            Assert(arm.PositionErrorMetres > 0.003f, "Accepted target does not bypass runtime velocity limits");
        }
    }

    static void MotionAndGripperLimits()
    {
        using (var fixture = new Fixture(6))
        {
            var arm = fixture.arm;
            const float dt = 0.02f;
            float previousVelocity = 0;
            double previousAngle = 0;
            for (int tick = 0; tick < 250; tick++)
            {
                Assert(arm.SetGripper(0.6f, dt), "Valid gripper command accepted");
                float velocity = arm.JointVelocities()[5];
                double angle = arm.Angles()[5];
                Assert(Math.Abs(velocity) <= 0.25001f, "Joint velocity capped");
                Assert(Math.Abs(velocity - previousVelocity) <= 0.01002f, "Joint acceleration capped");
                Assert(Math.Abs(angle - previousAngle) <= 0.005001, "Per-frame position bounded by maximum speed");
                previousVelocity = velocity; previousAngle = angle;
            }
            Assert(Math.Abs(previousAngle - 0.6) < 0.002, "Gripper settles at requested opening angle");
            Assert(arm.SetAngles(new double[6]),"Reset before combined motion shaping");
            float gripVelocity=0,rollVelocity=0;
            Pose heldPose=arm.ForwardPose(arm.Angles());
            for(int tick=0;tick<30;tick++)
            {
                Assert(arm.SolvePose(heldPose.position,heldPose.rotation,false,dt,.6f,.1f),"Combined IK/roll/gripper accepted");
                var rates=arm.JointVelocities();
                Assert(Math.Abs(rates[5]-gripVelocity)<=.01002f,"Combined gripper applies acceleration once per frame");
                Assert(Math.Abs(rates[4]-rollVelocity)<=.01002f,"Combined wrist roll applies acceleration once per frame");
                gripVelocity=rates[5];rollVelocity=rates[4];
            }
            var before = arm.Angles();
            Assert(!arm.SetGripper(99, dt), "Out-of-limit gripper command rejected");
            Assert(Equal(before, arm.Angles()), "Rejected gripper target does not move any joint");
            Assert(!arm.SetGripper(float.NaN, dt), "Nonfinite gripper rejected");
            Assert(!arm.SolvePose(arm.toolTip.position, arm.toolTip.rotation, false, 0), "Runtime solver rejects zero timestep");
            arm.toolTip.SetParent(arm.joints[4].pivot, false);
            arm.toolTip.localPosition = Vector3.up * 0.08f;
            Pose toolBeforeJaw = arm.ForwardPose(arm.Angles());
            var openJaw = arm.Angles(); openJaw[5] = -0.4;
            Pose toolAfterJaw = arm.ForwardPose(openJaw);
            Assert(Vector3.Distance(toolBeforeJaw.position, toolAfterJaw.position) < 1e-7f &&
                Quaternion.Angle(toolBeforeJaw.rotation, toolAfterJaw.rotation) < 0.001f,
                "Auxiliary gripper sibling does not displace the tool frame");
        }
    }

    static void ValidationIsAtomic()
    {
        using (var fixture = new Fixture(6))
        {
            var arm = fixture.arm;
            var before = arm.Angles();
            var invalid = (double[])before.Clone(); invalid[3] = double.NaN;
            Assert(!arm.SetAngles(invalid), "Nonfinite reported snapshot rejected");
            Assert(Equal(before, arm.Angles()), "Snapshot rejection is atomic");
            Assert(!arm.SolvePose(new Vector3(float.NaN, 0, 0), Quaternion.identity, false, 0.02f), "Nonfinite position target rejected");
            Assert(!arm.SolvePose(arm.toolTip.position, new Quaternion(), true, 0.02f), "Zero quaternion rejected");
            arm.joints[1].axis = Vector3.zero;
            Assert(!arm.Solve(), "Zero joint axis rejected");
            Assert(Equal(before, arm.Angles()), "Invalid configuration does not mutate state");
            arm.joints[1].axis = Vector3.right;
            arm.joints[1].rosName = arm.joints[0].rosName;
            Assert(!arm.SetAngles(before), "Duplicate ROS joint names rejected");
            arm.joints[1].rosName = "joint_1";
            arm.joints[1].pivot.SetParent(fixture.root.transform, true);
            Assert(!arm.Solve(), "Disconnected hierarchy rejected");
        }
    }

    static void CollisionChecks()
    {
        Assert(ArmKinematicsMath.SegmentDistanceSquared(Vector3.left, Vector3.right, Vector3.back, Vector3.forward) < 1e-7f,
            "Crossing capsule centrelines intersect");
        Assert(Math.Abs(ArmKinematicsMath.SegmentDistanceSquared(Vector3.zero, Vector3.up, Vector3.right, Vector3.right + Vector3.up) - 1) < 1e-6f,
            "Parallel capsule separation computed");
        Assert(ArmKinematicsMath.SegmentIntersectsBounds(Vector3.left * 2, Vector3.right * 2, new Bounds(Vector3.zero, Vector3.one)),
            "Segment/base intersection detected");
        using (var fixture = new Fixture(6))
        {
            var arm = fixture.arm;
            var before = arm.Angles();
            arm.checkBaseCollision = true;
            Assert(!arm.Solve(), "Missing enabled collision geometry blocks commands");
            Assert(arm.LastStatus.Contains("unavailable"), "Unavailable collision configuration explained");
            arm.baseCollisionFrame = fixture.root.transform;
            arm.baseBoundsLocal = new Bounds(Vector3.up * 0.3f, Vector3.one * 2);
            Assert(!arm.Solve(), "Arm-to-base intersection rejected");
            Assert(Equal(before, arm.Angles()), "Collision rejection leaves command unchanged");
            arm.checkBaseCollision = false;
            arm.checkSelfCollision = true;
            arm.capsuleRadiusMetres = 0.2f;
            Assert(!arm.Solve(), "Overlapping non-adjacent capsules rejected");
            Assert(arm.LastStatus.Contains("self-collision"), "Self-collision reason exposed");
        }
    }

    static bool Equal(double[] a, double[] b)
    { if (a.Length != b.Length) return false; for (int i = 0; i < a.Length; i++) if (Math.Abs(a[i] - b[i]) > 1e-8) return false; return true; }
    static void Assert(bool condition, string message)
    { assertions++; if (!condition) throw new InvalidOperationException("Kinematics check failed: " + message); }

    sealed class Fixture : IDisposable
    {
        public readonly GameObject root;
        public readonly ArmPreviewIK arm;
        public Fixture(int count)
        {
            root = new GameObject("Temporary kinematics fixture") { hideFlags = HideFlags.DontSave };
            arm = root.AddComponent<ArmPreviewIK>();
            arm.joints = new ArmPreviewIK.Joint[count];
            Transform parent = root.transform;
            for (int i = 0; i < count; i++)
            {
                var pivot = new GameObject("joint_" + i).transform;
                pivot.SetParent(parent, false);
                if (i > 0) pivot.localPosition = Vector3.up * 0.1f;
                arm.joints[i] = new ArmPreviewIK.Joint { rosName = "joint_" + i, pivot = pivot,
                    axis = i == 0 || i >= 4 ? Vector3.up : Vector3.right, minimumRad = -2.5f, maximumRad = 2.5f };
                parent = pivot;
            }
            arm.toolTip = new GameObject("tip").transform;
            arm.toolTip.SetParent(parent, false);
            arm.toolTip.localPosition = Vector3.up * 0.1f;
            arm.target = new GameObject("target").transform;
            arm.target.SetParent(root.transform, false);
            arm.ApplyAngles();
            arm.target.SetPositionAndRotation(arm.toolTip.position, arm.toolTip.rotation);
        }
        public void Dispose() => UnityEngine.Object.DestroyImmediate(root);
    }
}
