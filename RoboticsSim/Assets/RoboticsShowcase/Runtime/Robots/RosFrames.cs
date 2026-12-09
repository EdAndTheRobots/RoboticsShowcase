using UnityEngine;

namespace RoboticsShowcase.Robots
{
    /// <summary>
    /// Converts between ROS (x forward, y left, z up, right-handed) and Unity
    /// (x right, y up, z forward, left-handed). Lengths stay in metres.
    /// </summary>
    public static class RosFrames
    {
        public static Vector3 ToUnity(Vector3 ros) => new Vector3(-ros.y, ros.z, ros.x);
        public static Vector3 ToRos(Vector3 unity) => new Vector3(unity.z, -unity.x, unity.y);

        /// A rotation in ROS axes, re-expressed in Unity axes. The handedness flip
        /// shows up as the negated w.
        public static Quaternion ToUnity(Quaternion ros) => new Quaternion(-ros.y, ros.z, ros.x, -ros.w);

        /// URDF roll-pitch-yaw (fixed axes X, then Y, then Z) as a ROS quaternion.
        public static Quaternion RosFromRpy(Vector3 rpy)
        {
            float cr = Mathf.Cos(rpy.x / 2), sr = Mathf.Sin(rpy.x / 2);
            float cp = Mathf.Cos(rpy.y / 2), sp = Mathf.Sin(rpy.y / 2);
            float cy = Mathf.Cos(rpy.z / 2), sy = Mathf.Sin(rpy.z / 2);
            return new Quaternion(
                sr * cp * cy - cr * sp * sy,
                cr * sp * cy + sr * cp * sy,
                cr * cp * sy - sr * sp * cy,
                cr * cp * cy + sr * sp * sy);
        }
    }
}
