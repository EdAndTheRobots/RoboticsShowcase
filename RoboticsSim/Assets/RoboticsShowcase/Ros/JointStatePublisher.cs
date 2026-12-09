using System.Linq;
using RoboticsShowcase.Robots;
using RosMessageTypes.Sensor;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

namespace RoboticsShowcase.Ros
{
    /// <summary>
    /// Publishes where every driven joint actually is, so ROS 2 tools
    /// (ros2 topic echo, RViz, a future controller) can see the simulated robot.
    /// </summary>
    public class JointStatePublisher : MonoBehaviour
    {
        public string topic = "/reachy/joint_states";
        public float rate = 20f;
        public Robot robot;

        ROSConnection ros;
        RobotJoint[] joints;
        float nextSend;

        void Start()
        {
            if (robot == null) robot = FindAnyObjectByType<Robot>();
            // Mimic joints just follow their leaders, so they aren't reported.
            joints = robot.Joints.Values.Where(j => string.IsNullOrEmpty(j.mimicJoint)).OrderBy(j => j.jointName).ToArray();
            ros = ROSConnection.GetOrCreateInstance();
            ros.RegisterPublisher<JointStateMsg>(topic);
        }

        void FixedUpdate()
        {
            if (Time.time < nextSend) return;
            nextSend = Time.time + 1f / rate;

            ros.Publish(topic, new JointStateMsg
            {
                header = RosTime.Header(),
                name = joints.Select(j => j.jointName).ToArray(),
                position = joints.Select(j => (double)j.Position).ToArray(),
                velocity = joints.Select(j => (double)(j.Body.dofCount > 0 ? j.Body.jointVelocity[0] : 0f)).ToArray(),
                effort = new double[0],
            });
        }
    }
}
