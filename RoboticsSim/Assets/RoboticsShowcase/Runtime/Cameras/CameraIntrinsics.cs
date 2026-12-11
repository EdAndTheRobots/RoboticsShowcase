using System;
using UnityEngine;

namespace RoboticsShowcase.Cameras
{
    public enum LensModel
    {
        Equidistant,          // OpenCV fisheye: k1..k4
        RationalPolynomial,   // OpenCV pinhole: k1 k2 p1 p2 k3 k4 k5 k6
    }

    /// <summary>
    /// A calibrated camera, in exactly the terms ROS uses (sensor_msgs/CameraInfo and OpenCV):
    /// pixel (0,0) is the centre of the top-left pixel, x runs right, y runs down.
    /// The renderer and the published CameraInfo both read this, so they can't disagree.
    /// </summary>
    [Serializable]
    public class CameraIntrinsics
    {
        public int width = 960;
        public int height = 720;
        public double fx = 480, fy = 480, cx = 479.5, cy = 359.5;
        public LensModel model;
        public double[] d = new double[4];
        [Tooltip("Fisheye only: how far off-axis the lens still passes light, in degrees. Beyond it the image is black.")]
        public double imageCircleDeg = 92;

        public string RosDistortionModel => model == LensModel.Equidistant ? "equidistant" : "rational_polynomial";

        /// Which way does the light reaching pixel (u, v) come from? Optical axes: x right,
        /// y down, z forward. False if no light gets there (outside a fisheye's image circle).
        public bool PixelToRay(double u, double v, out Vector3 ray)
        {
            double xd = (u - cx) / fx, yd = (v - cy) / fy;
            return model == LensModel.Equidistant ? UnprojectFisheye(xd, yd, out ray) : UnprojectPinhole(xd, yd, out ray);
        }

        /// The forward model: where does a point in front of the camera land?
        public Vector2 Project(Vector3 p)
        {
            if (model == LensModel.Equidistant)
            {
                double r = Math.Sqrt((double)p.x * p.x + (double)p.y * p.y);
                double s = r < 1e-9 ? 0 : Distort(Math.Atan2(r, p.z)) / r;
                return new Vector2((float)(fx * p.x * s + cx), (float)(fy * p.y * s + cy));
            }
            DistortPinhole(p.x / (double)p.z, p.y / (double)p.z, out var xd, out var yd);
            return new Vector2((float)(fx * xd + cx), (float)(fy * yd + cy));
        }

        bool UnprojectFisheye(double xd, double yd, out Vector3 ray)
        {
            ray = Vector3.forward;
            double rd = Math.Sqrt(xd * xd + yd * yd);
            double lo = 0, hi = imageCircleDeg * Math.PI / 180;
            if (rd > Distort(hi)) return false;
            for (int i = 0; i < 50; i++)   // bisection: slow, certain, and only done once
            {
                double mid = (lo + hi) / 2;
                if (Distort(mid) < rd) lo = mid; else hi = mid;
            }
            double s = rd < 1e-9 ? 0 : Math.Sin(lo) / rd;
            ray = new Vector3((float)(xd * s), (float)(yd * s), (float)Math.Cos(lo));
            return true;
        }

        double Distort(double t)
        {
            double t2 = t * t;
            return t * (1 + t2 * (d[0] + t2 * (d[1] + t2 * (d[2] + t2 * d[3]))));
        }

        bool UnprojectPinhole(double xd, double yd, out Vector3 ray)
        {
            double x = xd, y = yd;
            for (int i = 0; i < 30; i++)   // fixed-point iteration, as cv::undistortPoints does
            {
                DistortPinhole(x, y, out var px, out var py);
                x += xd - px;
                y += yd - py;
            }
            ray = new Vector3((float)x, (float)y, 1f).normalized;
            return true;
        }

        void DistortPinhole(double x, double y, out double xd, out double yd)
        {
            double r2 = x * x + y * y, r4 = r2 * r2, r6 = r4 * r2;
            double radial = (1 + d[0] * r2 + d[1] * r4 + d[4] * r6) / (1 + d[5] * r2 + d[6] * r4 + d[7] * r6);
            xd = x * radial + 2 * d[2] * x * y + d[3] * (r2 + 2 * x * x);
            yd = y * radial + d[2] * (r2 + 2 * y * y) + 2 * d[3] * x * y;
        }
    }
}
