using RoboticsShowcase.Cameras;
using RosMessageTypes.Rosgraph;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

namespace RoboticsShowcase.Ros
{
    /// Publishes simulated time on /clock, for nodes run with use_sim_time.
    public class ClockPublisher : MonoBehaviour
    {
        ROSConnection ros;

        void Start()
        {
            ros = ROSConnection.GetOrCreateInstance();
            ros.RegisterPublisher<ClockMsg>("/clock");
        }

        void LateUpdate() => ros.Publish("/clock", new ClockMsg(RosTime.Stamp(SimClock.NowNs)));
    }
}
