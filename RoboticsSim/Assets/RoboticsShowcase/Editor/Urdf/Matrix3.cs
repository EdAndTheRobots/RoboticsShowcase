using UnityEngine;

namespace RoboticsShowcase.Editor.Urdf
{
    /// <summary>
    /// Just enough 3x3 maths to combine inertia tensors: rotate them, shift them
    /// (parallel axis theorem) and split them back into principal moments plus a
    /// rotation, which is the form ArticulationBody wants.
    /// </summary>
    public struct Matrix3
    {
        public float[,] M;

        public Matrix3(float a00, float a01, float a02, float a10, float a11, float a12, float a20, float a21, float a22)
        {
            M = new[,] { { a00, a01, a02 }, { a10, a11, a12 }, { a20, a21, a22 } };
        }

        public static Matrix3 Zero => new(0, 0, 0, 0, 0, 0, 0, 0, 0);

        public static Matrix3 Rotation(Quaternion q)
        {
            var r = Matrix4x4.Rotate(q);
            return new Matrix3(r.m00, r.m01, r.m02, r.m10, r.m11, r.m12, r.m20, r.m21, r.m22);
        }

        /// Re-expresses a tensor written in ROS axes in Unity axes (see RosFrames).
        public static Matrix3 RosToUnity(Matrix3 ros)
        {
            var p = new Matrix3(0, -1, 0, 0, 0, 1, 1, 0, 0);
            return p * ros * p.Transposed;
        }

        /// The extra inertia of a point mass m at offset d from the reference point.
        public static Matrix3 ParallelAxis(float m, Vector3 d)
        {
            float dd = Vector3.Dot(d, d);
            return new Matrix3(
                m * (dd - d.x * d.x), -m * d.x * d.y, -m * d.x * d.z,
                -m * d.y * d.x, m * (dd - d.y * d.y), -m * d.y * d.z,
                -m * d.z * d.x, -m * d.z * d.y, m * (dd - d.z * d.z));
        }

        public Matrix3 Transposed => new(
            M[0, 0], M[1, 0], M[2, 0],
            M[0, 1], M[1, 1], M[2, 1],
            M[0, 2], M[1, 2], M[2, 2]);

        public static Matrix3 operator +(Matrix3 a, Matrix3 b)
        {
            var r = Zero;
            for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                r.M[i, j] = a.M[i, j] + b.M[i, j];
            return r;
        }

        public static Matrix3 operator *(Matrix3 a, Matrix3 b)
        {
            var r = Zero;
            for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
            for (int k = 0; k < 3; k++)
                r.M[i, j] += a.M[i, k] * b.M[k, j];
            return r;
        }

        /// Jacobi eigenvalue iteration for a symmetric matrix: returns the principal
        /// moments and the rotation whose columns are the principal axes.
        public void EigenDecompose(out Vector3 moments, out Quaternion rotation)
        {
            var a = (double[,])new double[3, 3];
            var v = new double[3, 3];
            for (int i = 0; i < 3; i++)
            {
                v[i, i] = 1;
                for (int j = 0; j < 3; j++) a[i, j] = M[i, j];
            }

            for (int sweep = 0; sweep < 50; sweep++)
            {
                double off = a[0, 1] * a[0, 1] + a[0, 2] * a[0, 2] + a[1, 2] * a[1, 2];
                if (off < 1e-24) break;
                for (int p = 0; p < 2; p++)
                for (int q = p + 1; q < 3; q++)
                {
                    if (System.Math.Abs(a[p, q]) < 1e-30) continue;
                    double theta = (a[q, q] - a[p, p]) / (2 * a[p, q]);
                    double t = System.Math.Sign(theta) / (System.Math.Abs(theta) + System.Math.Sqrt(theta * theta + 1));
                    if (theta == 0) t = 1;
                    double c = 1 / System.Math.Sqrt(t * t + 1), s = t * c;
                    for (int k = 0; k < 3; k++)
                    {
                        double akp = a[k, p], akq = a[k, q];
                        a[k, p] = c * akp - s * akq;
                        a[k, q] = s * akp + c * akq;
                    }
                    for (int k = 0; k < 3; k++)
                    {
                        double apk = a[p, k], aqk = a[q, k];
                        a[p, k] = c * apk - s * aqk;
                        a[q, k] = s * apk + c * aqk;
                    }
                    for (int k = 0; k < 3; k++)
                    {
                        double vkp = v[k, p], vkq = v[k, q];
                        v[k, p] = c * vkp - s * vkq;
                        v[k, q] = s * vkp + c * vkq;
                    }
                }
            }

            moments = new Vector3((float)a[0, 0], (float)a[1, 1], (float)a[2, 2]);
            var x = new Vector3((float)v[0, 0], (float)v[1, 0], (float)v[2, 0]);
            var y = new Vector3((float)v[0, 1], (float)v[1, 1], (float)v[2, 1]);
            var z = new Vector3((float)v[0, 2], (float)v[1, 2], (float)v[2, 2]);
            if (Vector3.Dot(Vector3.Cross(x, y), z) < 0) z = -z;   // keep it a proper rotation
            rotation = Quaternion.LookRotation(z, y);
        }
    }
}
