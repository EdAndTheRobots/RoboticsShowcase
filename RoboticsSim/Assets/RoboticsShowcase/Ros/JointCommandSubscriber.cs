using RoboticsShowcase.Cameras;
using RoboticsShowcase.Robots;
using RosMessageTypes.Sensor;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

namespace RoboticsShowcase.Ros
{
    /// <summary>
    /// Feeds sensor_msgs/JointState position targets from ROS 2 into the robot's
    /// joint drives. Names and units are URDF's, so no conversion is needed.
    /// </summary>
    public class JointCommandSubscriber : MonoBehaviour
    {
        public string topic = "/reachy/joint_commands";
        public Robot robot;

        void Start()
        {
            // Commands land whenever the network feels like it, so no two runs would match.
            var rig = FindAnyObjectByType<CameraRig>();
            if (rig != null && rig.lockstep) return;

            if (robot == null) robot = FindAnyObjectByType<Robot>();
            ROSConnection.GetOrCreateInstance().Subscribe<JointStateMsg>(topic, OnCommand);
        }

        void OnCommand(JointStateMsg msg)
        {
            for (int i = 0; i < msg.name.Length && i < msg.position.Length; i++)
            {
                var joint = robot.Joint(msg.name[i]);
                if (joint != null) joint.Target = (float)msg.position[i];
            }
        }
    }
}
