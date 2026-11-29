using System;
using UnityEngine;

// Small deterministic helpers shared by FK/IK and development collision checks.
public static class ArmKinematicsMath
{
    // Gaussian elimination with partial pivoting. Inputs are scratch arrays.
    public static bool SolveLinear(double[,] matrix, double[] values, double[] result)
    {
        int n = values.Length;
        for (int column = 0; column < n; column++)
        {
            int pivot = column;
            for (int row = column + 1; row < n; row++)
                if (Math.Abs(matrix[row, column]) > Math.Abs(matrix[pivot, column])) pivot = row;
            if (Math.Abs(matrix[pivot, column]) < 1e-14) return false;
            if (pivot != column)
            {
                for (int j = column; j < n; j++)
                { double saved = matrix[column, j]; matrix[column, j] = matrix[pivot, j]; matrix[pivot, j] = saved; }
                double savedValue = values[column]; values[column] = values[pivot]; values[pivot] = savedValue;
            }
            for (int row = column + 1; row < n; row++)
            {
                double factor = matrix[row, column] / matrix[column, column];
                for (int j = column; j < n; j++) matrix[row, j] -= factor * matrix[column, j];
                values[row] -= factor * values[column];
            }
        }
        for (int row = n - 1; row >= 0; row--)
        {
            double value = values[row];
            for (int j = row + 1; j < n; j++) value -= matrix[row, j] * result[j];
            result[row] = value / matrix[row, row];
            if (double.IsNaN(result[row]) || double.IsInfinity(result[row])) return false;
        }
        return true;
    }

    public static float SegmentDistanceSquared(Vector3 a, Vector3 b, Vector3 c, Vector3 d)
    {
        Vector3 u = b - a, v = d - c, w = a - c;
        float uu = Vector3.Dot(u, u), vv = Vector3.Dot(v, v), uv = Vector3.Dot(u, v);
        float uw = Vector3.Dot(u, w), vw = Vector3.Dot(v, w);
        float s, t;
        const float tiny = 1e-10f;
        if (uu <= tiny && vv <= tiny) return w.sqrMagnitude;
        if (uu <= tiny) { s = 0; t = Mathf.Clamp01(vw / vv); }
        else if (vv <= tiny) { t = 0; s = Mathf.Clamp01(-uw / uu); }
        else
        {
            float denominator = uu * vv - uv * uv;
            s = denominator > tiny ? Mathf.Clamp01((uv * vw - uw * vv) / denominator) : 0;
            t = (uv * s + vw) / vv;
            if (t < 0) { t = 0; s = Mathf.Clamp01(-uw / uu); }
            else if (t > 1) { t = 1; s = Mathf.Clamp01((uv - uw) / uu); }
        }
        return (a + s * u - c - t * v).sqrMagnitude;
    }

    // Capsule/base checking expands the base AABB by radius first. This is a
    // conservative approximation near corners, not a mesh collision certificate.
    public static bool SegmentIntersectsBounds(Vector3 a, Vector3 b, Bounds bounds)
    {
        float enter = 0, exit = 1;
        Vector3 direction = b - a;
        for (int axis = 0; axis < 3; axis++)
        {
            if (Mathf.Abs(direction[axis]) < 1e-10f)
            { if (a[axis] < bounds.min[axis] || a[axis] > bounds.max[axis]) return false; }
            else
            {
                float low = (bounds.min[axis] - a[axis]) / direction[axis];
                float high = (bounds.max[axis] - a[axis]) / direction[axis];
                if (low > high) { float temporary = low; low = high; high = temporary; }
                enter = Mathf.Max(enter, low); exit = Mathf.Min(exit, high);
                if (enter > exit) return false;
            }
        }
        return true;
    }
}
