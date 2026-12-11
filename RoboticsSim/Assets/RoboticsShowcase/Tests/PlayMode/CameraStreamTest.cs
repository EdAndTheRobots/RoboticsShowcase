using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using NUnit.Framework;
using RoboticsShowcase.Cameras;
using RoboticsShowcase.Robots;
using RoboticsShowcase.Ros;
using RosMessageTypes.Sensor;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;
using UnityEngine.SceneManagement;
using UnityEngine.TestTools;

namespace RoboticsShowcase.Tests
{
    /// <summary>
    /// Runs the cameras against ROS 2 and has ROS send some of the images straight back: what
    /// comes home must be, byte for byte, what left. Needs the container up.
    /// Add -streamSeconds 30 for a longer run to record, -lockstep for a reproducible one.
    /// </summary>
    public class CameraStreamTest
    {
        [UnityTest, Timeout(300000)]
        public IEnumerator ImagesSurviveTheTripThroughRos2()
        {
            SceneManager.LoadScene("SimArena");
            yield return null;
            yield return null;

            var torso = UnityEngine.Object.FindObjectsByType<SensorCamera>().First(c => c.depth);
            var rig = UnityEngine.Object.FindAnyObjectByType<CameraRig>();
            var sent = new Dictionary<long, ulong>();
            int returned = 0, wrong = 0;
            torso.FrameReady += (_, stream, stamp, bytes) =>
            {
                if (stream == SensorCamera.Stream.Depth) sent[stamp] = Hash(bytes.AsReadOnlySpan());
            };
            bool echo = !Environment.GetCommandLineArgs().Contains("-noEcho");
            if (echo) ROSConnection.GetOrCreateInstance().Subscribe<ImageMsg>("/camera/depth/image_raw", msg =>
            {
                long stamp = msg.header.stamp.sec * 1_000_000_000L + msg.header.stamp.nanosec;
                if (!sent.TryGetValue(stamp, out var hash)) return;   // from before we started listening
                returned++;
                if (hash != Hash(msg.data) || msg.encoding != "16UC1") wrong++;
            });

            float seconds = float.Parse(Arg("-streamSeconds") ?? "6");
            if (rig.lockstep)
            {
                // Something to watch: both arms up and down every four seconds.
                var robot = UnityEngine.Object.FindAnyObjectByType<Robot>();
                rig.Fired += _ =>
                {
                    float swing = -0.9f * (1 - Mathf.Cos(rig.FramesFired * 2 * Mathf.PI / (4 * rig.fps)));
                    foreach (var side in new[] { "r", "l" }) robot.Joint(side + "_shoulder_pitch").Target = swing;
                };
            }
            while (rig.FramesFired == 0) yield return null;
            int firstFrame = Time.frameCount, firstFired = rig.FramesFired;
            float t0 = Time.realtimeSinceStartup, sim0 = Time.time;
            if (rig.lockstep) while (rig.FramesFired < seconds * rig.fps) yield return null;
            else while (Time.time - sim0 < seconds) yield return null;
            float wall = Time.realtimeSinceStartup - t0;
            int fired = rig.FramesFired - firstFired;
            Debug.Log($"[RoboticsShowcase] {fired} camera frames in {wall:F1} s wall, {Time.time - sim0:F1} s simulated: " +
                      $"{fired / wall:F1} fps wall, {fired / (Time.time - sim0):F1} fps simulated; Unity ran at {(Time.frameCount - firstFrame) / wall:F0} fps; {rig.FramesSkipped} firings skipped; " +
                      $"{returned} depth images came back, {wrong} of them altered");
            rig.enabled = false;
            var links = UnityEngine.Object.FindObjectsByType<CameraPublisher>();
            float giveUp = Time.realtimeSinceStartup + 10;
            while (links.Sum(l => l.Waiting) > 0 && Time.realtimeSinceStartup < giveUp) yield return null;
            // Last bytes: out of the socket, through ROS 2, onto the disk.
            float settle = Time.realtimeSinceStartup + 3;
            while (Time.realtimeSinceStartup < settle) yield return null;
            Debug.Log($"[RoboticsShowcase] links: {links.Sum(l => l.Dropped)} messages dropped, echo now {returned}/{sent.Count}");
            if (!echo) yield break;
            Assert.Greater(returned, fired / 2, "most depth images should come back. Is the container up? docker compose -f ros2/compose.yaml up -d");
            Assert.AreEqual(0, wrong, "ROS 2 must not change a single byte");
        }

        static ulong Hash(ReadOnlySpan<byte> data)   // FNV-1a over 8 bytes at a time
        {
            ulong h = 14695981039346656037;
            foreach (var x in System.Runtime.InteropServices.MemoryMarshal.Cast<byte, ulong>(data)) h = (h ^ x) * 1099511628211;
            return h;
        }

        static string Arg(string name)
        {
            var args = Environment.GetCommandLineArgs();
            int i = Array.IndexOf(args, name);
            return i >= 0 && i + 1 < args.Length ? args[i + 1] : null;
        }
    }
}
