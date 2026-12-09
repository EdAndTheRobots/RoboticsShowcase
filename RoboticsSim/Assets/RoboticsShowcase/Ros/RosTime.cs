using System;
using RosMessageTypes.BuiltinInterfaces;
using RosMessageTypes.Std;

namespace RoboticsShowcase.Ros
{
    /// Stamps outgoing messages with wall-clock time, the same clock ROS 2 nodes use by default.
    public static class RosTime
    {
        public static HeaderMsg Header(string frameId = "")
        {
            var t = DateTimeOffset.UtcNow;
            long ms = t.ToUnixTimeMilliseconds();
            return new HeaderMsg { frame_id = frameId, stamp = new TimeMsg((int)(ms / 1000), (uint)(ms % 1000) * 1_000_000u) };
        }
    }
}
