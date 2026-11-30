using System;
using System.Collections.Generic;
using UnityEngine;

namespace TwinSight.Teleoperation
{
    // Static load estimate only. It never sends actuator torque or changes a robot command.
    // Candidate restrictions based on this model belong to simulation, not physical safety.
    public sealed class GravityLoadModel
    {
        [Serializable] public class Group
        {
            public string name;
            public int parent, joint_index;
            public float coupling_ratio;
            public float[] rest_position_m, rest_rotation;
        }
        [Serializable] public class Body
        {
            public string name, kind, mass_source, com_source;
            public int group;
            public bool mass_known, mass_verified, com_verified;
            public float mass_kg;
            public float[] com_local_m;
        }
        [Serializable] public class Joint
        {
            public string name, servo_model, warning_budget_source;
            public bool warning_budget_known;
            public float warning_budget_nm, gear_ratio, transmission_efficiency;
        }
        [Serializable] public class Payload
        {
            public int group;
            public float[] com_local_m;
        }
        [Serializable] public class Data
        {
            public int schema_version;
            public string model_id, coordinates;
            public bool simulation_only, geometry_verified;
            public float design_margin;
            public float[] gravity_m_s2;
            public Group[] groups;
            public Body[] bodies;
            public Joint[] joints;
            public Payload payload;
        }
        public sealed class Evaluation
        {
            public bool valid, disabled, simulationOnly = true;
            public string sourceLabel;
            public string[] warnings = Array.Empty<string>();
            public float[] jointTorquesNm = new float[6], jointTorquesKgfCm = new float[6];
            public float[] holdingTorquesNm = new float[6], warningRatios = new float[6];
            public bool[] jointEstimateValid = new bool[6];
            public float maxRatio;
            public Vector3 knownMassComCadMetres;
            public float knownMassKg;
        }

        public const float KgfCmToNm = 0.0980665f;
        public bool enabled;
        public Data Configuration { get; }
        public GravityLoadModel(string json)
        {
            Configuration = JsonUtility.FromJson<Data>(json);
            Validate(Configuration);
        }
        public static GravityLoadModel FromJson(string json) => new GravityLoadModel(json);

        public Evaluation Evaluate(double[] radians, float payloadKg)
        {
            var result = new Evaluation { sourceLabel = Configuration.model_id };
            if (!enabled)
            {
                result.disabled = true; result.warnings = new[] { "Gravity estimate disabled (simulation-only feature)" };
                return result;
            }
            var warnings = new List<string>();
            try
            {
                Validate(Configuration);
                if (radians == null || radians.Length != 6 || !Finite(payloadKg) || payloadKg < 0)
                    throw new ArgumentException("Expected six finite radians and nonnegative payload kilograms");
                foreach (double angle in radians) if (double.IsNaN(angle) || double.IsInfinity(angle)) throw new ArgumentException("Nonfinite gravity configuration");
                int count = Configuration.groups.Length;
                var frames = new Matrix4x4[count];
                var origins = new Vector3[count];
                var axes = new Vector3[count];
                for (int index = 0; index < count; index++)
                {
                    var group = Configuration.groups[index];
                    Matrix4x4 rest = Rest(group);
                    Matrix4x4 parent = group.parent >= 0 ? frames[group.parent] : Matrix4x4.identity;
                    Matrix4x4 atAxis = parent * rest;
                    origins[index] = atAxis.GetColumn(3);
                    axes[index] = atAxis.MultiplyVector(Vector3.forward).normalized;
                    float q = group.joint_index < 0 ? 0 : (float)radians[group.joint_index] * group.coupling_ratio;
                    frames[index] = atAxis * Matrix4x4.Rotate(Quaternion.AngleAxis(q * Mathf.Rad2Deg, Vector3.forward));
                }
                for (int i = 0; i < 6; i++) result.jointEstimateValid[i] = true;
                Vector3 gravity = Vec(Configuration.gravity_m_s2), weighted = Vector3.zero;
                foreach (var body in Configuration.bodies)
                {
                    if (!body.mass_known)
                    {
                        bool affectsJoint = false;
                        for (int group = body.group; group >= 0; group = Configuration.groups[group].parent)
                        {
                            int joint = Configuration.groups[group].joint_index;
                            if (joint >= 0) { result.jointEstimateValid[joint] = false; affectsJoint = true; }
                        }
                        if (affectsJoint) warnings.Add(body.name + ": mass unknown");
                        continue;
                    }
                    Vector3 com = frames[body.group].MultiplyPoint3x4(Vec(body.com_local_m));
                    AddLoad(body.group, body.mass_kg, com, gravity, origins, axes, result.jointTorquesNm);
                    weighted += body.mass_kg * com; result.knownMassKg += body.mass_kg;
                }
                Vector3 payloadCom = frames[Configuration.payload.group].MultiplyPoint3x4(Vec(Configuration.payload.com_local_m));
                AddLoad(Configuration.payload.group, payloadKg, payloadCom, gravity, origins, axes, result.jointTorquesNm);
                weighted += payloadKg * payloadCom; result.knownMassKg += payloadKg;
                result.valid = true;
                for (int i = 0; i < 6; i++)
                {
                    if (!result.jointEstimateValid[i])
                    {
                        result.valid = false;
                        result.jointTorquesNm[i] = result.holdingTorquesNm[i] = result.jointTorquesKgfCm[i] = float.NaN;
                        result.warningRatios[i] = float.NaN;
                        continue;
                    }
                    result.holdingTorquesNm[i] = -result.jointTorquesNm[i];
                    result.jointTorquesKgfCm[i] = result.jointTorquesNm[i] / KgfCmToNm;
                    var joint = Configuration.joints[i];
                    if (joint.warning_budget_known)
                    {
                        float budget = joint.warning_budget_nm * joint.gear_ratio * joint.transmission_efficiency;
                        float ratio = Mathf.Abs(result.jointTorquesNm[i]) * Configuration.design_margin / budget;
                        result.warningRatios[i] = ratio; result.maxRatio = Mathf.Max(result.maxRatio, ratio);
                        if (ratio > 1) warnings.Add(joint.name + ": exceeds provisional simulation warning budget");
                    }
                    else result.warningRatios[i] = float.NaN;
                }
                if (result.knownMassKg > 0) result.knownMassComCadMetres = weighted / result.knownMassKg;
                warnings.Add("SIMULATION ESTIMATE: masses/COM/torque budgets and physical calibration are unverified");
                warnings.Add("Stall torque is not continuous holding capacity; gripper contact and robot stability are not evaluated");
            }
            catch (ArgumentException exception)
            {
                result.valid = false; warnings.Add("Gravity model rejected: " + exception.Message);
            }
            result.warnings = warnings.ToArray();
            return result;
        }

        void AddLoad(int group, float mass, Vector3 com, Vector3 gravity, Vector3[] origins, Vector3[] axes, float[] torque)
        {
            for (int index = group; index >= 0; index = Configuration.groups[index].parent)
            {
                var frame = Configuration.groups[index];
                if (frame.joint_index >= 0)
                    torque[frame.joint_index] += Vector3.Dot(axes[index], Vector3.Cross(com - origins[index], mass * gravity)) * frame.coupling_ratio;
            }
        }
        static Matrix4x4 Rest(Group group)
        {
            Matrix4x4 result = Matrix4x4.identity;
            for (int row = 0; row < 3; row++) for (int column = 0; column < 3; column++) result[row, column] = group.rest_rotation[row * 3 + column];
            result.SetColumn(3, new Vector4(group.rest_position_m[0], group.rest_position_m[1], group.rest_position_m[2], 1));
            return result;
        }
        static void Validate(Data data)
        {
            if (data == null || data.schema_version != 1 || data.groups == null || data.groups.Length == 0 ||
                data.joints == null || data.joints.Length != 6 || data.bodies == null || data.payload == null ||
                !Vector(data.gravity_m_s2) || !Finite(data.design_margin) || data.design_margin < 1)
                throw new ArgumentException("Invalid gravity model schema or margin");
            for (int index = 0; index < data.groups.Length; index++)
            {
                var group = data.groups[index];
                if (group == null || group.parent < -1 || group.parent >= index || group.joint_index < -1 || group.joint_index >= 6 ||
                    !Finite(group.coupling_ratio) || !Vector(group.rest_position_m) || group.rest_rotation == null || group.rest_rotation.Length != 9)
                    throw new ArgumentException("Invalid gravity group hierarchy or frame");
                foreach (float value in group.rest_rotation) if (!Finite(value)) throw new ArgumentException("Nonfinite gravity rest frame");
                Matrix4x4 rest = Rest(group);
                Vector3 x = rest.GetColumn(0), y = rest.GetColumn(1), z = rest.GetColumn(2);
                if (Mathf.Abs(x.sqrMagnitude - 1) > .0001f || Mathf.Abs(y.sqrMagnitude - 1) > .0001f || Mathf.Abs(z.sqrMagnitude - 1) > .0001f ||
                    Mathf.Abs(Vector3.Dot(x, y)) > .0001f || Mathf.Abs(Vector3.Dot(y, z)) > .0001f || Mathf.Abs(Vector3.Dot(z, x)) > .0001f || Vector3.Dot(x, Vector3.Cross(y, z)) < .9999f)
                    throw new ArgumentException("Gravity rest rotation must be right-handed and orthonormal");
            }
            foreach (var body in data.bodies)
                if (body == null || body.group < 0 || body.group >= data.groups.Length || !Vector(body.com_local_m) ||
                    !Finite(body.mass_kg) || body.mass_kg < 0) throw new ArgumentException("Invalid gravity body");
            if (data.payload.group < 0 || data.payload.group >= data.groups.Length || !Vector(data.payload.com_local_m)) throw new ArgumentException("Invalid payload frame");
            foreach (var joint in data.joints)
                if (joint == null || !Finite(joint.gear_ratio) || joint.gear_ratio <= 0 || !Finite(joint.transmission_efficiency) ||
                    joint.transmission_efficiency <= 0 || joint.transmission_efficiency > 1 ||
                    (joint.warning_budget_known && (!Finite(joint.warning_budget_nm) || joint.warning_budget_nm <= 0)))
                    throw new ArgumentException("Invalid simulation warning budget or transmission assumption");
        }
        static Vector3 Vec(float[] values) => new Vector3(values[0], values[1], values[2]);
        static bool Vector(float[] values) => values != null && values.Length == 3 && Finite(values[0]) && Finite(values[1]) && Finite(values[2]);
        static bool Finite(float value) => !float.IsNaN(value) && !float.IsInfinity(value);
    }
}
