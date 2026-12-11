using System;
using UnityEngine;

namespace RoboticsShowcase.Cameras
{
    /// <summary>
    /// Fires all of a robot's cameras at once, at a steady rate in simulated time. Every image
    /// from one firing carries the same timestamp, so ROS 2 nodes can match them exactly.
    ///
    /// Lockstep mode ties Unity's clock to the cameras instead of the wall: each rendered frame
    /// is exactly one camera period later and no frame is ever skipped. Physics is held until
    /// every listener is ready, then starts at time zero, so it can't matter how long loading
    /// took. Slower than live, but the same run twice gives the same pictures twice.
    ///
    /// Live, a network that can't keep up costs whole firings: all cameras or none. Half a
    /// stereo pair is no use to anyone.
    /// </summary>
    [DefaultExecutionOrder(1000)]   // after everything that moves
    public class CameraRig : MonoBehaviour
    {
        [Tooltip("Frames per second, in simulated time.")]
        public int fps = 30;
        [Tooltip("Reproducible runs: one camera period per Unity frame, stamps from zero.")]
        public bool lockstep;
        [Tooltip("Seconds to let the sky and lighting settle before the first frame.")]
        public float warmUp = 1f;
        public SensorCamera[] cameras;

        public int FramesFired { get; private set; }
        /// Firings skipped because something downstream was still busy. Always zero in lockstep.
        public int FramesSkipped { get; private set; }
        public event Action<long> Fired;
        public event Func<bool> Busy;
        /// Lockstep won't start until everyone here says yes.
        public event Func<bool> Ready;

        const int SettleFrames = 10;
        long tick = -1;
        bool holding;
        int framesSinceStart, warmUpFrames;
        float normalFixedDelta;
        SimulationMode normalMode;

        void Awake()
        {
            if (cameras == null || cameras.Length == 0) cameras = FindObjectsByType<SensorCamera>();
            if (Array.IndexOf(Environment.GetCommandLineArgs(), "-lockstep") >= 0) lockstep = true;
            // Faster than this only burns power the cameras and the network could use.
            Application.targetFrameRate = lockstep ? fps : fps * 2;
            if (!lockstep) return;
            Time.captureDeltaTime = 1f / fps;
            QualitySettings.vSyncCount = 0;
            // A whole number of physics steps per picture, or some would cover more time than others.
            normalFixedDelta = Time.fixedDeltaTime;
            Time.fixedDeltaTime = 1f / (fps * Mathf.Max(1, Mathf.RoundToInt(1f / (fps * normalFixedDelta))));
            normalMode = Physics.simulationMode;
            Physics.simulationMode = SimulationMode.Script;   // which nobody calls: the world waits
            warmUpFrames = Mathf.CeilToInt(warmUp * fps);
            holding = true;
        }

        void OnDestroy()
        {
            if (!lockstep) return;
            Time.captureDeltaTime = 0;
            Time.fixedDeltaTime = normalFixedDelta;
            Physics.simulationMode = normalMode;
        }

        void LateUpdate()
        {
            if (lockstep) { Step(); return; }
            if (SimClock.StateTime < warmUp) return;
            // Which 1/fps slot of simulated time are we in? Fire once per slot.
            long now = (long)Math.Floor(SimClock.StateTime * fps + 1e-6);
            if (now == tick) return;
            tick = now;

            if (Busy != null)
                foreach (Func<bool> busy in Busy.GetInvocationList())
                    if (busy()) { FramesSkipped++; return; }
            Fire();
        }

        void Step()
        {
            if (holding)
            {
                framesSinceStart++;
                if (framesSinceStart < SettleFrames) return;
                if (Ready != null)
                    foreach (Func<bool> ready in Ready.GetInvocationList())
                        if (!ready()) return;
                holding = false;
                framesSinceStart = 0;
                Physics.simulationMode = normalMode;
                SimClock.StartAt(0);
                return;
            }
            if (++framesSinceStart >= warmUpFrames) Fire();
        }

        void Fire()
        {
            long stamp = SimClock.NowNs;
            foreach (var cam in cameras)
                if (cam != null && cam.isActiveAndEnabled) cam.Capture(stamp, FramesFired, lockstep);
            FramesFired++;
            Fired?.Invoke(stamp);
        }
    }
}
