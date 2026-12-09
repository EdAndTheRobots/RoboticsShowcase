using UnityEngine;

namespace RoboticsShowcase.Robots
{
    /// <summary>
    /// Remembers which URDF joint an ArticulationBody came from, so controllers
    /// (and, from Tutorial 3, ROS 2) can address joints by their URDF names.
    /// Positions are in URDF units: radians for revolute joints, metres for prismatic.
    /// </summary>
    [RequireComponent(typeof(ArticulationBody))]
    public class RobotJoint : MonoBehaviour
    {
        public string jointName;
        public string urdfType;

        [Tooltip("Non-empty when the URDF marks this joint as mimicking another one.")]
        public string mimicJoint;
        public float mimicMultiplier = 1f;
        public float mimicOffset;

        ArticulationBody body;
        public ArticulationBody Body => body ? body : body = GetComponent<ArticulationBody>();

        bool IsRevolute => Body.jointType == ArticulationJointType.RevoluteJoint;

        /// Current position in URDF units.
        public float Position => Body.dofCount > 0 ? Body.jointPosition[0] : 0f;

        /// Drive target in URDF units (Unity drives revolute joints in degrees).
        public float Target
        {
            get => IsRevolute ? Body.xDrive.target * Mathf.Deg2Rad : Body.xDrive.target;
            set
            {
                var d = Body.xDrive;
                d.target = IsRevolute ? value * Mathf.Rad2Deg : value;
                Body.xDrive = d;
            }
        }
    }
}
