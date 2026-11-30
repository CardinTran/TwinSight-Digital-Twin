using System;
using System.IO;
using TwinSight.Teleoperation;
using UnityEngine;

// No hardware or saved scene required. The project validation runner may call Run().
public static class GravityChecks
{
    public static void Run()
    {
        var data = new GravityLoadModel.Data {
            schema_version = 1, model_id = "analytic-one-kilogram-one-metre",
            simulation_only = true, design_margin = 2,
            gravity_m_s2 = new[] { 0f, -9.80665f, 0f },
            groups = new[] {
                Group(-1, -1), Group(0, 0)
            },
            bodies = new[] { new GravityLoadModel.Body {
                name = "analytic load", group = 1, mass_known = true,
                mass_kg = 1, com_local_m = new[] { 1f, 0f, 0f }
            } },
            joints = new GravityLoadModel.Joint[6],
            payload = new GravityLoadModel.Payload { group = 1, com_local_m = new[] { 2f, 0f, 0f } }
        };
        for (int i = 0; i < 6; i++) data.joints[i] = new GravityLoadModel.Joint {
            name = "joint" + i, gear_ratio = 1, transmission_efficiency = 1,
            warning_budget_known = true, warning_budget_nm = 20
        };
        var model = GravityLoadModel.FromJson(JsonUtility.ToJson(data));
        Check(model.Evaluate(new double[6], 0).disabled, "Estimates must default disabled");
        model.enabled = true;
        var result = model.Evaluate(new double[6], 0);
        Check(result.valid && result.simulationOnly, "Analytic fixture is an explicitly simulated estimate");
        Near(result.jointTorquesNm[0], -9.80665f, "m g L");
        Near(result.holdingTorquesNm[0], 9.80665f, "Holding sign");
        Near(result.jointTorquesKgfCm[0], -100, "kgf cm conversion");
        Near(result.maxRatio, .980665f, "Design margin warning ratio");
        Near(model.Evaluate(new double[6], .1f).jointTorquesNm[0], -11.76798f, "Payload contribution");
        var rotated = new double[6]; rotated[0] = Math.PI / 2;
        Near(model.Evaluate(rotated, 0).jointTorquesNm[0], 0, "Vertical lever arm");
        Check(!model.Evaluate(new[] { double.NaN, 0, 0, 0, 0, 0 }, 0).valid, "Reject invalid input");
        data.bodies[0].mass_known = false;
        model = GravityLoadModel.FromJson(JsonUtility.ToJson(data)); model.enabled = true;
        result = model.Evaluate(new double[6], 0);
        Check(!result.valid && float.IsNaN(result.jointTorquesNm[0]), "Unknown mass cannot be zero load");
        foreach (string name in new[] { "arm_load_model", "demo_load_model" })
        {
            string path = Path.Combine(Application.dataPath, "Teleoperation/Gravity/" + name + ".runtime.json");
            var actual = GravityLoadModel.FromJson(File.ReadAllText(path)); actual.enabled = true;
            var value = actual.Evaluate(new double[6], 0);
            Check(name == "arm_load_model" ? !value.valid : value.valid, "Unknown/default and demo validity remain distinct");
            if (name == "demo_load_model") {
                Near(value.jointTorquesNm[1], -.5065156f, "CAD/native-frame Python shoulder parity", .0002f);
                Near(value.jointTorquesNm[2], -.3209336f, "CAD/native-frame Python elbow parity", .0002f);
            }
        }
        Debug.Log("GravityChecks passed: analytic, unknown-mass, input validation and CAD/Python parity checks");
    }
    static GravityLoadModel.Group Group(int parent, int joint) => new GravityLoadModel.Group {
        name = "frame", parent = parent, joint_index = joint, coupling_ratio = 1,
        rest_position_m = new float[3], rest_rotation = new[] { 1f, 0, 0, 0, 1, 0, 0, 0, 1 }
    };
    static void Near(float value, float expected, string label, float tolerance = .0001f) {
        Check(!float.IsNaN(value) && Mathf.Abs(value - expected) <= tolerance, label + ": " + value + " expected " + expected);
    }
    static void Check(bool condition, string label) { if (!condition) throw new Exception("GravityChecks: " + label); }
}
