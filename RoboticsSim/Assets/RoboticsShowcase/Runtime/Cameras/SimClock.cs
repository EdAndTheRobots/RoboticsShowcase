using System;
using UnityEngine;

namespace RoboticsShowcase.Cameras
{
    /// <summary>
    /// The one clock every outgoing message is stamped with. It counts physics time, so a
    /// camera frame and a joint reading with the same stamp describe the same instant, however
    /// slowly Unity happened to be running.
    ///
    /// Live, it starts at the wall-clock time Play was pressed, like a real robot's clock.
    /// In lockstep (see CameraRig) physics starts at zero, so two runs produce identical stamps.
    /// </summary>
    public static class SimClock
    {
        static long epochNs;
        static double origin;
        static bool started;

        /// Physics time of the state currently in the scene. FixedUpdate runs before its
        /// physics step, so anything that looks later in the frame sees one step further on.
        public static double StateTime =>
            Time.inFixedTimeStep ? Time.fixedTimeAsDouble : Time.fixedTimeAsDouble + Time.fixedDeltaTime;

        public static long NowNs
        {
            get
            {
                if (!started) StartAt((DateTime.UtcNow - DateTime.UnixEpoch).Ticks * 100);
                return epochNs + ToNs(Elapsed);
            }
        }

        /// Simulated seconds since the clock started.
        public static double Elapsed => StateTime - origin;

        /// From here on, this instant is `ns`.
        public static void StartAt(long ns)
        {
            origin = StateTime;
            epochNs = ns;
            started = true;
        }

        static long ToNs(double seconds) => (long)Math.Round(seconds * 1e6) * 1000;

        // Domain reload is off in this project, so statics survive between Play sessions.
        [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.SubsystemRegistration)]
        static void Reset() => started = false;
    }
}
