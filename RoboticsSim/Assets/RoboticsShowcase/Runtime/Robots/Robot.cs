using System.Collections.Generic;
using UnityEngine;

namespace RoboticsShowcase.Robots
{
    /// <summary>
    /// Sits on the root of an imported robot. Looks up joints by URDF name and keeps
    /// mimic joints following their leaders.
    /// </summary>
    [DisallowMultipleComponent]
    public class Robot : MonoBehaviour
    {
        readonly Dictionary<string, RobotJoint> joints = new();
        readonly List<RobotJoint> mimics = new();

        public IReadOnlyDictionary<string, RobotJoint> Joints => joints;

        void Awake()
        {
            foreach (var j in GetComponentsInChildren<RobotJoint>())
            {
                joints[j.jointName] = j;
                if (!string.IsNullOrEmpty(j.mimicJoint)) mimics.Add(j);
            }
        }

        public RobotJoint Joint(string name) => joints.TryGetValue(name, out var j) ? j : null;

        void FixedUpdate()
        {
            // Articulations can't express "this joint copies that one", so mimic
            // joints get their own drive whose target tracks the leader's.
            foreach (var m in mimics)
                if (joints.TryGetValue(m.mimicJoint, out var leader))
                    m.Target = leader.Target * m.mimicMultiplier + m.mimicOffset;
        }
    }
}
