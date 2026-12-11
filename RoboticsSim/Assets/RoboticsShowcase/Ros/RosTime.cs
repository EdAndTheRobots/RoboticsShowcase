using RoboticsShowcase.Cameras;
using RosMessageTypes.BuiltinInterfaces;
using RosMessageTypes.Std;

namespace RoboticsShowcase.Ros
{
    /// Stamps outgoing messages. Everything uses SimClock, so images and joint readings line up.
    public static class RosTime
    {
        public static HeaderMsg Header(string frameId = "") => Header(SimClock.NowNs, frameId);

        public static HeaderMsg Header(long stampNs, string frameId) => new() { frame_id = frameId, stamp = Stamp(stampNs) };

        public static TimeMsg Stamp(long ns) => new((int)(ns / 1_000_000_000), (uint)(ns % 1_000_000_000));
    }
}
