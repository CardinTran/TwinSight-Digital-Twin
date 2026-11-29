using System;
using UnityEngine;

// Development kinematics. The configuration must be measured before hardware use.
public class ArmPreviewIK : MonoBehaviour
{
    [Serializable]
    public class Joint
    {
        public string rosName;
        public Transform pivot;
        public Vector3 axis = Vector3.right;
        public Quaternion restRotation = Quaternion.identity;
        public float minimumRad, maximumRad, angleRad;
        public bool participatesInIk = true;
        public float maxVelocityRadS = 0.25f;
        public float maxAccelerationRadS2 = 0.5f;
    }

    public Joint[] joints;
    public Transform toolTip, target;
    public int gripperJointIndex = 5;
    public int wristRollJointIndex = 4;
    public float toleranceMetres = 0.008f;
    public bool solveInPlayModeWithoutGrip;
    [Tooltip("Align this tool direction, leaving rotation around it unconstrained (five positioning DOFs).")]
    public Vector3 toolDirectionLocal = Vector3.up;
    public float directionToleranceDegrees = 8f;
    public float orientationWeightMetres = 0.12f;
    [Range(8, 160)] public int maxIterations = 80;
    public float damping = 0.01f;
    public float maximumSolverStepRad = 0.15f;

    [Header("Preliminary collision approximations - configure from geometry")]
    public bool checkSelfCollision, checkBaseCollision;
    public float capsuleRadiusMetres = 0.012f;
    public Vector2Int[] ignoredSelfCollisionPairs = Array.Empty<Vector2Int>();
    public Transform baseCollisionFrame;
    public Bounds baseBoundsLocal;
    public int baseCollisionFirstSegment = 1;
    public float collisionSampleStepRad = 0.04f;

    public bool LastSolveAccepted { get; private set; }
    public float PositionErrorMetres { get; private set; } = float.PositiveInfinity;
    public float DirectionErrorDegrees { get; private set; } = float.PositiveInfinity;
    public float CandidatePositionErrorMetres { get; private set; } = float.PositiveInfinity;
    public float CandidateDirectionErrorDegrees { get; private set; } = float.PositiveInfinity;
    public string LastStatus { get; private set; } = "No target evaluated";
    public bool IsAtTarget => LastSolveAccepted && PositionErrorMetres <= toleranceMetres &&
        (!lastConstrained || DirectionErrorDegrees <= directionToleranceDegrees);
    public bool Reached => toolTip && target && Vector3.Distance(toolTip.position, target.position) <= toleranceMetres;
    public bool CollisionChecksConfigured => ValidateConfiguration(out _) && ValidateCollisions(out _);
    float[] velocities;
    bool lastConstrained;

    public void ApplyAngles()
    {
        if (!ValidateConfiguration(out string problem)) { Reject(problem); return; }
        Commit(Angles());
        ResetMotion();
    }

    public void ResetMotion() => velocities = new float[joints == null ? 0 : joints.Length];
    public float[] JointVelocities() { EnsureVelocities(); return (float[])velocities.Clone(); }

    public bool SetAngles(double[] values, bool resetVelocity = true)
    {
        if (!ValidateConfiguration(out string problem, false)) return Reject(problem);
        if (values == null || values.Length != joints.Length) return Reject("Expected one angle per joint");
        for (int i = 0; i < values.Length; i++)
            if (double.IsNaN(values[i]) || double.IsInfinity(values[i]) ||
                values[i] < joints[i].minimumRad-1e-6 || values[i] > joints[i].maximumRad+1e-6)
                return Reject("Invalid or out-of-limit joint snapshot");
        var bounded=(double[])values.Clone();
        for(int i=0;i<bounded.Length;i++) bounded[i]=Clamp(bounded[i],joints[i].minimumRad,joints[i].maximumRad);
        Commit(bounded);
        if (resetVelocity) ResetMotion();
        return true;
    }

    // Legacy immediate editor preview. Operator input must use SolvePose with dt > 0.
    public bool Solve() => target ? SolveInternal(target.position, target.rotation, false, 0, true) : Reject("No target assigned");

    // Acceptance means a complete target is reachable and collision-free. Motion toward
    // the accepted solution is rate-limited; IsAtTarget separately indicates arrival.
    public bool SolvePose(Vector3 position, Quaternion rotation, bool constrainedOrientation, float dt,
        float? gripperAngle = null, float? wristRollAngle = null) =>
        SolveInternal(position, rotation, constrainedOrientation, dt, false, gripperAngle, wristRollAngle);

    bool SolveInternal(Vector3 position, Quaternion rotation, bool constrained, float dt, bool immediate,
        float? gripperAngle = null, float? wristRollAngle = null)
    {
        LastSolveAccepted = false;
        if (!ValidateConfiguration(out string problem)) return Reject(problem);
        if (!Finite(position) || !Finite(rotation) || !Finite(Quaternion.Dot(rotation, rotation)) || Quaternion.Dot(rotation, rotation) < 1e-8f ||
            (!immediate && (!Finite(dt) || dt <= 0))) return Reject("Invalid target pose or timestep");
        if (!ValidateCollisions(out problem)) return Reject(problem);
        rotation = rotation.normalized;
        lastConstrained = constrained;
        var current = Angles();
        var candidate = (double[])current.Clone();
        if (!AssignAuxiliaryTarget(candidate, gripperJointIndex, gripperAngle, out problem) ||
            !AssignAuxiliaryTarget(candidate, wristRollJointIndex, wristRollAngle, out problem)) return Reject(problem);
        bool SolvableJoint(int index) => IsIkJoint(index) && (!wristRollAngle.HasValue || index != wristRollJointIndex);
        var links = ParentOffsets();
        var frames = new Matrix4x4[joints.Length];
        Matrix4x4 tipOffset = joints[ToolParentIndex].pivot.worldToLocalMatrix * toolTip.localToWorldMatrix;
        Vector3 desiredDirection = rotation * toolDirectionLocal.normalized;
        int n = joints.Length;
        var jacobian = new double[6, n];
        var normal = new double[n, n];
        var rhs = new double[n];
        var step = new double[n];
        var trial = new double[n];
        Pose pose = Evaluate(candidate, frames, links, tipOffset);
        double cost = Cost(pose, position, desiredDirection, constrained);
        bool triedBendSeed = false;
        for (int iteration = 0; iteration < maxIterations && !Matches(pose, position, desiredDirection, constrained); iteration++)
        {
            Vector3 error = position - pose.position;
            Vector3 direction = pose.rotation * toolDirectionLocal.normalized;
            Vector3 directionError = constrained ? (desiredDirection - direction) * orientationWeightMetres : Vector3.zero;
            Array.Clear(jacobian, 0, jacobian.Length);
            Array.Clear(normal, 0, normal.Length);
            Array.Clear(rhs, 0, rhs.Length);
            for (int i = 0; i < n; i++)
            {
                if (!SolvableJoint(i)) continue;
                Vector3 axis = frames[i].MultiplyVector(joints[i].axis.normalized).normalized;
                Vector3 derivative = Vector3.Cross(axis, pose.position - (Vector3)frames[i].GetColumn(3));
                Vector3 directionDerivative = constrained ? Vector3.Cross(axis, direction) * orientationWeightMetres : Vector3.zero;
                jacobian[0, i] = derivative.x; jacobian[1, i] = derivative.y; jacobian[2, i] = derivative.z;
                jacobian[3, i] = directionDerivative.x; jacobian[4, i] = directionDerivative.y; jacobian[5, i] = directionDerivative.z;
                rhs[i] = Vector3.Dot(derivative, error) + Vector3.Dot(directionDerivative, directionError);
            }
            for (int i = 0; i < n; i++)
                for (int j = 0; j <= i; j++)
                {
                    double value = i == j ? damping * damping : 0;
                    for (int k = 0; k < 6; k++) value += jacobian[k, i] * jacobian[k, j];
                    normal[i, j] = normal[j, i] = value;
                }
            if (!ArmKinematicsMath.SolveLinear(normal, rhs, step)) break;
            double largestStep = 0;
            for (int i=0;i<n;i++) largestStep = Math.Max(largestStep,Math.Abs(step[i]));
            // Scale the whole DLS direction. Per-joint clipping destroys its
            // coupled descent direction near a straight-chain singularity.
            double solverScale = largestStep > maximumSolverStepRad ? maximumSolverStepRad / largestStep : 1;
            bool improved = false;
            for (int search = 0; search < 6; search++)
            {
                double scale = Math.Pow(0.5, search);
                for (int i = 0; i < n; i++) trial[i] = SolvableJoint(i) ? Clamp(candidate[i] +
                    step[i] * solverScale * scale,
                    joints[i].minimumRad, joints[i].maximumRad) : candidate[i];
                Pose nextPose = Evaluate(trial, frames, links, tipOffset);
                double nextCost = Cost(nextPose, position, desiredDirection, constrained);
                if (nextCost < cost - 1e-12)
                {
                    Array.Copy(trial, candidate, n); pose = nextPose; cost = nextCost; improved = true; break;
                }
            }
            if (!improved)
            {
                // A perfectly straight chain has zero first-order gradient for an
                // inward target. Try one small, deterministic bend in candidate
                // space only; it is never committed unless the full pose solves.
                if (triedBendSeed) break;
                triedBendSeed = true;
                for (int i = 1; i < n; i++)
                    if (SolvableJoint(i)) candidate[i] = Clamp(current[i] + (i % 2 == 0 ? 0.16 : -0.08),
                        joints[i].minimumRad, joints[i].maximumRad);
                pose = Evaluate(candidate, frames, links, tipOffset);
                cost = Cost(pose, position, desiredDirection, constrained);
            }
        }
        pose = Evaluate(candidate, frames, links, tipOffset);
        CandidatePositionErrorMetres = Vector3.Distance(pose.position, position);
        CandidateDirectionErrorDegrees = Vector3.Angle(pose.rotation * toolDirectionLocal.normalized, desiredDirection);
        if (!Matches(pose, position, desiredDirection, constrained)) return Reject("Target unreachable within configured limits or orientation constraint");
        if (!PathClear(current, candidate, links, tipOffset, out problem)) return Reject(problem);
        EnsureVelocities();
        var command = (double[])current.Clone();
        var nextVelocity = (float[])velocities.Clone();
        for (int i = 0; i < n; i++)
        {
            if (!IsIkJoint(i) && !(gripperAngle.HasValue && i == gripperJointIndex) &&
                !(wristRollAngle.HasValue && i == wristRollJointIndex)) continue;
            command[i] = immediate ? candidate[i] : LimitedStep(i, current[i], candidate[i], Mathf.Min(dt, 0.05f), out nextVelocity[i]);
        }
        if (!PathClear(current, command, links, tipOffset, out problem)) return Reject(problem);
        Commit(command);
        velocities = immediate ? new float[n] : nextVelocity;
        Pose applied = Evaluate(command, frames, links, tipOffset);
        PositionErrorMetres = Vector3.Distance(applied.position, position);
        DirectionErrorDegrees = Vector3.Angle(applied.rotation * toolDirectionLocal.normalized, desiredDirection);
        LastSolveAccepted = true;
        LastStatus = (IsAtTarget ? "Target reached" : "Moving toward valid target") +
            (!checkSelfCollision && !checkBaseCollision ? "; collision checks off" : "; preliminary collision checks active");
        return true;
    }

    bool AssignAuxiliaryTarget(double[] candidate, int index, float? targetAngle, out string problem)
    {
        problem = null;
        if (!targetAngle.HasValue) return true;
        if (index < 0 || index >= joints.Length || !Finite(targetAngle.Value) ||
            targetAngle.Value < joints[index].minimumRad || targetAngle.Value > joints[index].maximumRad)
        { problem = "Auxiliary joint target outside configured limits or nonfinite"; return false; }
        candidate[index] = targetAngle.Value;
        return true;
    }

    public bool SetGripper(float radians, float dt) => SetJointTarget(gripperJointIndex, radians, dt);
    public bool SetJointTarget(int index, float radians, float dt)
    {
        if (!ValidateConfiguration(out string problem)) return Reject(problem);
        if (index < 0 || index >= joints.Length || !Finite(radians) || !Finite(dt) || dt <= 0) return Reject("Invalid joint target or timestep");
        if (radians < joints[index].minimumRad || radians > joints[index].maximumRad) return Reject("Joint target outside configured limits");
        if (!ValidateCollisions(out problem)) return Reject(problem);
        EnsureVelocities();
        var current = Angles();
        var desired = (double[])current.Clone(); desired[index] = radians;
        var links = ParentOffsets();
        var offset = joints[ToolParentIndex].pivot.worldToLocalMatrix * toolTip.localToWorldMatrix;
        if (!PathClear(current, desired, links, offset, out problem)) return Reject(problem);
        var command = (double[])current.Clone();
        command[index] = LimitedStep(index, current[index], radians, Mathf.Min(dt, 0.05f), out float velocity);
        if (!PathClear(current, command, links, offset, out problem)) return Reject(problem);
        Commit(command); velocities[index] = velocity;
        return true;
    }

    // Evaluates FK using matrices, leaving live transforms and current angles untouched.
    public Pose ForwardPose(double[] radians)
    {
        if (!ValidateConfiguration(out string problem, false)) throw new ArgumentException(problem);
        if (radians == null || radians.Length != joints.Length) throw new ArgumentException("Expected one angle per joint");
        for (int i = 0; i < radians.Length; i++)
            if (double.IsNaN(radians[i]) || double.IsInfinity(radians[i]) || radians[i] < joints[i].minimumRad || radians[i] > joints[i].maximumRad)
                throw new ArgumentException("FK angles must be finite and within limits");
        return Evaluate(radians, new Matrix4x4[joints.Length], ParentOffsets(),
            joints[ToolParentIndex].pivot.worldToLocalMatrix * toolTip.localToWorldMatrix);
    }

    public double[] Angles()
    {
        var result = new double[joints == null ? 0 : joints.Length];
        for (int i = 0; i < result.Length; i++) result[i] = joints[i] == null ? double.NaN : joints[i].angleRad;
        return result;
    }

    // Read-only sample validation for the workspace display. This checks a
    // static proxy pose, not the existence of a collision-free path to it.
    public bool IsConfigurationCollisionFree(double[] values)
    {
        if(!ValidateConfiguration(out _) || !ValidateCollisions(out _)) return false;
        try
        {
            ForwardPose(values);
            return PathClear(values,values,ParentOffsets(),
                joints[ToolParentIndex].pivot.worldToLocalMatrix*toolTip.localToWorldMatrix,out _);
        }
        catch(ArgumentException) {return false;}
    }

    bool IsIkJoint(int i) => i != gripperJointIndex && joints[i].participatesInIk;
    // A physical jaw may be a sibling of the TCP, rather than an artificial
    // serial tool joint. Keep its ROS command slot without moving the tool frame.
    int ToolParentIndex
    {
        get
        {
            int last = joints.Length - 1;
            return last > 0 && gripperJointIndex == last && toolTip != joints[last].pivot &&
                !toolTip.IsChildOf(joints[last].pivot) ? last - 1 : last;
        }
    }
    bool ValidateConfiguration(out string problem, bool validateCurrentAngles = true)
    {
        problem = null;
        if (joints == null || joints.Length == 0 || !toolTip || !Finite(toolTip.position)) problem = "Finite joint chain and tool tip are required";
        else if (!Finite(toleranceMetres) || toleranceMetres <= 0 || !Finite(directionToleranceDegrees) || directionToleranceDegrees <= 0 ||
            directionToleranceDegrees > 180 || !Finite(toolDirectionLocal) || toolDirectionLocal.sqrMagnitude < 1e-8f ||
            !Finite(orientationWeightMetres) || orientationWeightMetres <= 0 || !Finite(damping) || damping <= 0 ||
            !Finite(maximumSolverStepRad) || maximumSolverStepRad <= 0 || maxIterations < 1 || maxIterations > 500) problem = "Invalid solver settings";
        else for (int i = 0; i < joints.Length && problem == null; i++)
        {
            Joint joint = joints[i];
            if (joint == null || !joint.pivot || string.IsNullOrWhiteSpace(joint.rosName)) problem = "Each joint requires a unique name and pivot";
            else if (!Finite(joint.axis) || !Finite(joint.axis.sqrMagnitude) || joint.axis.sqrMagnitude < 1e-8f ||
                !Finite(joint.restRotation) || !Finite(Quaternion.Dot(joint.restRotation, joint.restRotation)) || Quaternion.Dot(joint.restRotation, joint.restRotation) < 1e-8f ||
                !Finite(joint.minimumRad) || !Finite(joint.maximumRad) || joint.minimumRad >= joint.maximumRad ||
                (validateCurrentAngles && (!Finite(joint.angleRad) || joint.angleRad < joint.minimumRad || joint.angleRad > joint.maximumRad)) ||
                !Finite(joint.maxVelocityRadS) || joint.maxVelocityRadS <= 0 || !Finite(joint.maxAccelerationRadS2) || joint.maxAccelerationRadS2 <= 0)
                problem = "Invalid axis, bind rotation, angle, joint limit, or motion limit for " + joint.rosName;
            else if (!(i == gripperJointIndex && i == joints.Length - 1) &&
                !toolTip.IsChildOf(joint.pivot) && toolTip != joint.pivot) problem = "Each positioning joint must be an ancestor of the tool tip";
            else if (i > 0 && (!joint.pivot.IsChildOf(joints[i - 1].pivot) || joint.pivot == joints[i - 1].pivot)) problem = "Joints must be ordered from base to tool";
            else if (!Finite(joint.pivot.position) || !UniformPositiveScale(joint.pivot.lossyScale)) problem = "Joint transforms require finite positions and uniform positive scale";
            for (int j = 0; j < i && problem == null; j++)
                if (joints[j].rosName == joint.rosName || joints[j].pivot == joint.pivot) problem = "Duplicate joint name or pivot";
        }
        return problem == null;
    }

    bool ValidateCollisions(out string problem)
    {
        problem = null;
        if (!checkSelfCollision && !checkBaseCollision) return true;
        if (!Finite(capsuleRadiusMetres) || capsuleRadiusMetres <= 0 || !Finite(collisionSampleStepRad) || collisionSampleStepRad <= 0)
            problem = "Collision checks unavailable: configure capsule radius and swept-path interval";
        else if (checkBaseCollision && (!baseCollisionFrame || !Finite(baseBoundsLocal.center) || !Finite(baseBoundsLocal.size) ||
            baseBoundsLocal.size.x <= 0 || baseBoundsLocal.size.y <= 0 || baseBoundsLocal.size.z <= 0 ||
                !UniformPositiveScale(baseCollisionFrame.lossyScale) || baseCollisionFirstSegment < 0 ||
                joints == null || baseCollisionFirstSegment > ToolParentIndex))
            problem = "Base collision check unavailable: configure frame, bounds and first free segment";
        return problem == null;
    }

    Matrix4x4[] ParentOffsets()
    {
        var offsets = new Matrix4x4[joints.Length];
        offsets[0] = joints[0].pivot.parent ? joints[0].pivot.parent.localToWorldMatrix : Matrix4x4.identity;
        for (int i = 1; i < joints.Length; i++) offsets[i] = joints[i - 1].pivot.worldToLocalMatrix * joints[i].pivot.parent.localToWorldMatrix;
        return offsets;
    }
    Pose Evaluate(double[] angles, Matrix4x4[] frames, Matrix4x4[] links, Matrix4x4 tipOffset)
    {
        for (int i = 0; i < joints.Length; i++)
        {
            Joint joint = joints[i];
            Matrix4x4 parent = i == 0 ? links[0] : frames[i - 1] * links[i];
            frames[i] = parent * Matrix4x4.TRS(joint.pivot.localPosition, joint.restRotation.normalized *
                Quaternion.AngleAxis((float)angles[i] * Mathf.Rad2Deg, joint.axis.normalized), joint.pivot.localScale);
        }
        Matrix4x4 tip = frames[ToolParentIndex] * tipOffset;
        return new Pose(tip.GetColumn(3), tip.rotation);
    }

    bool PathClear(double[] from, double[] to, Matrix4x4[] links, Matrix4x4 tipOffset, out string problem)
    {
        problem = null;
        if (!checkSelfCollision && !checkBaseCollision) return true;
        double maximum = 0;
        for (int i = 0; i < from.Length; i++) maximum = Math.Max(maximum, Math.Abs(to[i] - from[i]));
        int samples = Math.Max(1, (int)Math.Ceiling(maximum / collisionSampleStepRad));
        if (samples > 1024) { problem = "Collision sweep exceeds configured sampling budget"; return false; }
        var angles = new double[from.Length];
        var frames = new Matrix4x4[from.Length];
        var points = new Vector3[ToolParentIndex + 2];
        for (int sample = 0; sample <= samples; sample++)
        {
            double t = (double)sample / samples;
            for (int i = 0; i < angles.Length; i++) angles[i] = from[i] + (to[i] - from[i]) * t;
            Pose pose = Evaluate(angles, frames, links, tipOffset);
            for (int i = 0; i < points.Length - 1; i++) points[i] = frames[i].GetColumn(3);
            points[points.Length - 1] = pose.position;
            if (checkSelfCollision)
                for (int i = 0; i < points.Length - 1; i++)
                    for (int j = i + 2; j < points.Length - 1; j++)
                        if (!IgnorePair(i, j) && ArmKinematicsMath.SegmentDistanceSquared(points[i], points[i + 1], points[j], points[j + 1]) <
                            4 * capsuleRadiusMetres * capsuleRadiusMetres)
                        { problem = "Preliminary self-collision: links " + i + " and " + j; return false; }
            if (checkBaseCollision)
            {
                var bounds = baseBoundsLocal; bounds.Expand(2 * capsuleRadiusMetres / baseCollisionFrame.lossyScale.x);
                for (int i = baseCollisionFirstSegment; i < points.Length - 1; i++)
                    if (ArmKinematicsMath.SegmentIntersectsBounds(baseCollisionFrame.InverseTransformPoint(points[i]),
                        baseCollisionFrame.InverseTransformPoint(points[i + 1]), bounds))
                    { problem = "Preliminary arm-to-base collision: link " + i; return false; }
            }
        }
        return true;
    }
    bool IgnorePair(int a, int b)
    {
        if (ignoredSelfCollisionPairs != null)
            foreach (var pair in ignoredSelfCollisionPairs)
                if ((pair.x == a && pair.y == b) || (pair.x == b && pair.y == a)) return true;
        return false;
    }

    double LimitedStep(int index, double current, double desired, float dt, out float velocity)
    {
        Joint joint = joints[index];
        double error = desired - current;
        float oldVelocity = velocities[index];
        double sign = Math.Sign(error), acceleration = joint.maxAccelerationRadS2;
        // Reserve room for both this trapezoidal step and the following braking
        // distance. A target reversal decelerates before changing direction.
        double discriminant = acceleration * acceleration * dt * dt -
            4 * acceleration * dt * oldVelocity * sign + 8 * acceleration * Math.Abs(error);
        double stoppingVelocity = Math.Max(0, (-acceleration * dt + Math.Sqrt(Math.Max(0, discriminant))) * 0.5);
        float desiredVelocity = (float)(sign * Math.Min(joint.maxVelocityRadS, stoppingVelocity));
        velocity = Mathf.MoveTowards(oldVelocity, desiredVelocity, joint.maxAccelerationRadS2 * dt);
        double next = current + (oldVelocity + velocity) * 0.5 * dt;
        if (Math.Abs(desired - next) < 1e-7 && Math.Abs(oldVelocity) <= joint.maxAccelerationRadS2 * dt)
        { next = desired; velocity = 0; }
        double clamped = Clamp(next, joint.minimumRad, joint.maximumRad);
        // Hard bounds take priority over a development acceleration profile.
        if (clamped != next) velocity = 0;
        return clamped;
    }
    void Commit(double[] angles)
    {
        for (int i = 0; i < joints.Length; i++)
        {
            joints[i].angleRad = (float)angles[i];
            joints[i].pivot.localRotation = joints[i].restRotation.normalized *
                Quaternion.AngleAxis((float)angles[i] * Mathf.Rad2Deg, joints[i].axis.normalized);
        }
    }
    void EnsureVelocities() { if (velocities == null || joints == null || velocities.Length != joints.Length) ResetMotion(); }
    bool Reject(string message) { LastSolveAccepted = false; LastStatus = message; ResetMotion(); return false; }
    bool Matches(Pose pose, Vector3 position, Vector3 direction, bool constrained) => Vector3.Distance(pose.position, position) <= toleranceMetres &&
        (!constrained || Vector3.Angle(pose.rotation * toolDirectionLocal.normalized, direction) <= directionToleranceDegrees);
    double Cost(Pose pose, Vector3 position, Vector3 direction, bool constrained) => (pose.position - position).sqrMagnitude +
        (constrained ? (pose.rotation * toolDirectionLocal.normalized - direction).sqrMagnitude * orientationWeightMetres * orientationWeightMetres : 0);
    static double Clamp(double value, double low, double high) => Math.Max(low, Math.Min(high, value));
    static bool Finite(float value) => !float.IsNaN(value) && !float.IsInfinity(value);
    static bool Finite(Vector3 value) => Finite(value.x) && Finite(value.y) && Finite(value.z);
    static bool Finite(Quaternion value) => Finite(value.x) && Finite(value.y) && Finite(value.z) && Finite(value.w);
    static bool UniformPositiveScale(Vector3 scale) => Finite(scale) && scale.x > 0 &&
        Mathf.Abs(scale.y / scale.x - 1) < 0.001f && Mathf.Abs(scale.z / scale.x - 1) < 0.001f;
}
