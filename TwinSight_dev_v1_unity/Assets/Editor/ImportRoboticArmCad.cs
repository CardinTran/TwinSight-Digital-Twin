using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using UnityEditor;
using UnityEngine;

// No CAD kernel or runtime importer. Meshes come from the supplied STLs, placements from STEP.
public static class ImportRoboticArmCad
{
    public const string PrefabPath = "Assets/RoboticArmCAD/TwinSightRoboticArm.prefab";
    const string Folder = "Assets/RoboticArmCAD";

    [Serializable] class AssemblyData
    {
        public string sourceStepLengthUnit;
        public string sourceStlLengthUnit;
        public Group[] groups;
        public Part[] parts;
        public Vector3 toolCandidateWorld;
        public Vector3 jointAxisLocal;
    }
    [Serializable] class Group
    {
        public string name;
        public Vector3 position;
        public Quaternion rotation;
        public Occurrence[] parts;
    }
    [Serializable] class Occurrence
    {
        public string name;
        public Vector3 position;
        public Quaternion rotation;
    }
    [Serializable] class Part
    {
        public string name;
        public string meshAsset;
        public float[] dimensionsMm;
        public int triangles;
    }

    [MenuItem("TwinSight/Build CAD arm prefab")]
    public static void BuildMenu() { BuildPrefab(); }

    public static GameObject BuildPrefab()
    {
        var existing = AssetDatabase.LoadAssetAtPath<GameObject>(PrefabPath);
        if (existing) return existing;
        var data = JsonUtility.FromJson<AssemblyData>(File.ReadAllText(Folder + "/assembly.json"));
        if (data.groups.Length != 8 || data.parts.Length != 11 || data.sourceStepLengthUnit != "centimetres" ||
            data.sourceStlLengthUnit != "millimetres")
            throw new Exception("Unexpected CAD manifest. Validate the source conversion first.");
        var material = NewMaterial("PrintedArm", new Color(0.12f, 0.55f, 0.72f));
        var fixedMaterial = NewMaterial("StationaryArm", new Color(0.18f, 0.23f, 0.28f));
        var jawMaterial = NewMaterial("GripperJaw", new Color(0.75f, 0.78f, 0.8f));
        var meshes = data.parts.ToDictionary(part => part.name, MakeMesh);
        var root = new GameObject("TwinSight Robotic Arm - CAD rest pose");
        try
        {
            var transforms = new Transform[8];
            for (int i = 0; i < transforms.Length; i++)
            {
                var group = data.groups[i];
                var pivot = new GameObject(group.name).transform;
                pivot.SetPositionAndRotation(group.position, group.rotation);
                // STEP contains sibling groups. Re-parent preserving the exact exported world pose.
                pivot.SetParent(i == 0 ? root.transform : i == 7 ? transforms[5] : i == 1 ? root.transform : transforms[i - 1], true);
                transforms[i] = pivot;
                foreach (var part in group.parts)
                {
                    var visual = new GameObject(part.name, typeof(MeshFilter), typeof(MeshRenderer));
                    visual.transform.SetParent(pivot, false);
                    visual.transform.SetLocalPositionAndRotation(part.position, part.rotation);
                    visual.GetComponent<MeshFilter>().sharedMesh = meshes[part.name];
                    visual.GetComponent<MeshRenderer>().sharedMaterial = i == 0 ? fixedMaterial : i >= 6 ? jawMaterial : material;
                }
            }
            var arm = root.AddComponent<ArmPreviewIK>();
            arm.toolDirectionLocal = Vector3.forward;
            string[] names = { "base_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint", "wrist_roll_joint", "gripper_joint" };
            // Deliberately provisional example limits, relative to CAD rest; never servo calibration.
            float[] lows = { -0.5f, -0.35f, -0.4f, -0.35f, -0.5f, -0.15f };
            float[] highs = { 0.5f, 0.35f, 0.4f, 0.35f, 0.5f, 0.3f };
            arm.joints = new ArmPreviewIK.Joint[6];
            for (int i = 0; i < arm.joints.Length; i++)
                arm.joints[i] = new ArmPreviewIK.Joint {
                    rosName = names[i], pivot = transforms[i + 1], axis = data.jointAxisLocal,
                    restRotation = transforms[i + 1].localRotation,
                    minimumRad = lows[i], maximumRad = highs[i], angleRad = 0
                };
            var tool = new GameObject("Tool centre - CAD candidate unverified").transform;
            tool.position = data.toolCandidateWorld;
            tool.rotation = Quaternion.LookRotation(transforms[5].TransformDirection(Vector3.up),
                transforms[5].TransformDirection(Vector3.forward));
            tool.SetParent(transforms[5], true);
            arm.toolTip = tool;
            var target = new GameObject("Tool target").transform;
            target.SetParent(root.transform, false);
            target.position = tool.position;
            target.rotation = tool.rotation;
            arm.target = target;
            var follower = root.AddComponent<CadGripperFollower>();
            follower.arm = arm;
            follower.follower = transforms[7];
            follower.followerRestRotation = transforms[7].localRotation;
            follower.axis = data.jointAxisLocal;
            arm.ApplyAngles();
            follower.Apply();
            var prefab = PrefabUtility.SaveAsPrefabAsset(root, PrefabPath);
            AssetDatabase.SaveAssets();
            Debug.Log("ARM_CAD_PREFAB_CREATED " + PrefabPath + " 11 STL meshes, 8 CAD groups, CAD-rest zero (unverified servo mapping)");
            return prefab;
        }
        finally { UnityEngine.Object.DestroyImmediate(root); }
    }

    static Material NewMaterial(string name, Color color)
    {
        string path = Folder + "/" + name + ".mat";
        var existing = AssetDatabase.LoadAssetAtPath<Material>(path);
        if (existing) return existing;
        var material = new Material(Shader.Find("Universal Render Pipeline/Lit"));
        material.color = color;
        material.SetFloat("_Smoothness", 0.25f);
        AssetDatabase.CreateAsset(material, path);
        return material;
    }

    static Mesh MakeMesh(Part part)
    {
        string assetPath = Folder + "/Meshes/" + part.name + ".asset";
        var existing = AssetDatabase.LoadAssetAtPath<Mesh>(assetPath);
        if (existing) return existing;
        var vertices = new List<Vector3>();
        var normals = new List<Vector3>();
        var triangles = new List<int>();
        var faceNormals = new List<Vector3>();
        foreach (string line in File.ReadLines(part.meshAsset))
        {
            var fields = line.Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries);
            if (fields.Length == 0) continue;
            if (fields[0] == "v") vertices.Add(ReadVector(fields));
            else if (fields[0] == "vn") faceNormals.Add(ReadVector(fields));
            else if (fields[0] == "f")
                for (int i = 1; i <= 3; i++)
                {
                    string[] indices = fields[i].Split('/');
                    int index = int.Parse(indices[0], CultureInfo.InvariantCulture) - 1;
                    triangles.Add(index);
                    while (normals.Count <= index) normals.Add(Vector3.zero);
                    normals[index] = faceNormals[int.Parse(indices[2], CultureInfo.InvariantCulture) - 1];
                }
        }
        var mesh = new Mesh { name = part.name };
        mesh.SetVertices(vertices);
        mesh.SetTriangles(triangles, 0);
        mesh.SetNormals(normals);
        mesh.RecalculateBounds();
        var expected = new Vector3(part.dimensionsMm[1], part.dimensionsMm[2], part.dimensionsMm[0]) * 0.001f;
        if ((mesh.bounds.size - expected).magnitude > 0.00001f || triangles.Count / 3 != part.triangles)
            throw new Exception("CAD mesh scale/count validation failed: " + part.name);
        AssetDatabase.CreateAsset(mesh, assetPath);
        return mesh;
    }

    static Vector3 ReadVector(string[] values)
    {
        return new Vector3(float.Parse(values[1], CultureInfo.InvariantCulture),
            float.Parse(values[2], CultureInfo.InvariantCulture), float.Parse(values[3], CultureInfo.InvariantCulture));
    }
}
