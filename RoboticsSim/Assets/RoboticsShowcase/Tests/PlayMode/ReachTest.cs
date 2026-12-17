using System;
using System.Collections;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text.RegularExpressions;
using NUnit.Framework;
using RoboticsShowcase.Robots;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.SceneManagement;
using UnityEngine.TestTools;

namespace RoboticsShowcase.Tests
{
    /// <summary>
    /// Tutorial 6, start to finish: the torso camera finds the red cube, Python works out where
    /// it is and how to bend the arm, and Reachy 2's hand ends up around the cube without
    /// knocking it over. Unity knows where everything really is, so it marks the homework.
    /// Needs the container up and the reach nodes running in it:
    ///
    ///   docker exec -it ros2 /entrypoint.sh ros2 launch reachy_arm reach.launch.py
    ///   Unity -batchmode -projectPath RoboticsSim -runTests -testPlatform PlayMode \
    ///     -testFilter ReachTest -captureDir /path/to/screens
    /// </summary>
    public class ReachTest
    {
        string status = "";

        [UnityTest, Timeout(180000)]
        public IEnumerator HandReachesTheCubeTheCameraFound()
        {
            SceneManager.LoadScene("SimArena");
            yield return null;
            yield return null;

            var robot = UnityEngine.Object.FindAnyObjectByType<Robot>();
            var links = robot.GetComponentsInChildren<Transform>();
            var tip = links.First(t => t.name == "r_arm_tip");
            var baseLink = links.First(t => t.name == "base_link");
            var cube = GameObject.Find("Red cube").transform;
            ROSConnection.GetOrCreateInstance().Subscribe<StringMsg>("/reach/status", msg =>
            {
                status = msg.data;
                Debug.Log($"[RoboticsShowcase] reach: {msg.data}");
            });

            // Let the cube settle on the table, and the cameras start, before anything moves.
            yield return new WaitForSeconds(1f);
            var cubeAtStart = cube.position;
            Capture("t6_01_before", Side);

            yield return WaitFor(() => status.StartsWith("red cube at"), 30f,
                "The reach node never saw the cube. Is it running? " +
                "docker exec -it ros2 /entrypoint.sh ros2 launch reachy_arm reach.launch.py");
            // What Python thinks, against what Unity knows, both in the robot's own frame.
            var seen = Numbers(status);
            var truth = RosFrames.ToRos(baseLink.InverseTransformPoint(cube.position));
            float cameraError = (seen - truth).magnitude;
            Debug.Log($"[RoboticsShowcase] cube seen at {seen:F3}, really at {truth:F3}: {cameraError * 1000:F0} mm out");

            yield return WaitFor(() => status.StartsWith("planned") || status.StartsWith("cannot"), 15f, "no plan");
            Assert.That(status, Does.StartWith("planned"), status);

            // Lined up, 12 cm out: the first moment the hand is that close.
            yield return WaitFor(() => (tip.position - cube.position).magnitude < 0.125f, 20f, "the hand never got near");
            yield return new WaitForSeconds(0.3f);
            Capture("t6_02_lined_up", Side);

            yield return WaitFor(() => status.StartsWith("reached") || status.StartsWith("cannot"), 30f, "never arrived");
            // Where the cube is in the hand's own frame (r_arm_tip, ROS axes): the fingers close
            // along y, and z points back towards the palm.
            var inHand = RosFrames.ToRos(tip.InverseTransformPoint(cube.position));
            float knocked = (cube.position - cubeAtStart).magnitude;
            Debug.Log($"[RoboticsShowcase] cube in the hand: {inHand.y * 1000:F0} mm off-centre between the fingers, " +
                      $"{inHand.x * 1000:F0} mm off-centre across them, {-inHand.z * 1000:F0} mm beyond the tip; " +
                      $"cube moved {knocked * 1000:F1} mm");
            Capture("t6_03_reached", Side);
            Capture("t6_04_reached_close", Close);

            Assert.Less(cameraError, 0.02f, "the camera should place the cube within 2 cm");
            // 12 cm between open fingers, 5 cm of cube: up to 3.5 cm either way still fits.
            Assert.Less(Mathf.Abs(inHand.y), 0.03f, "the cube should be between the fingers");
            Assert.Less(Mathf.Abs(inHand.x), 0.02f, "and level with them");
            Assert.Less(Mathf.Abs(inHand.z), 0.03f, "and as deep in the hand as the tip");
            Assert.Less(knocked, 0.005f, "and not knock it");
        }

        static Vector3 Numbers(string text)
        {
            var m = Regex.Matches(text, @"[xyz]=([+-]?\d+\.\d+)");
            float F(int i) => float.Parse(m[i].Groups[1].Value, CultureInfo.InvariantCulture);
            return new Vector3(F(0), F(1), F(2));
        }

        static IEnumerator WaitFor(Func<bool> done, float timeout, string failure)
        {
            float end = Time.realtimeSinceStartup + timeout;
            while (!done())
            {
                if (Time.realtimeSinceStartup > end) Assert.Fail(failure);
                yield return null;
            }
        }

        // Views: from the robot's right, and close in over the table.
        static readonly (Vector3 from, Vector3 at, float fov) Side = (new Vector3(1.7f, 1.3f, 1.2f), new Vector3(0.05f, 0.75f, 0.3f), 40f);
        static readonly (Vector3 from, Vector3 at, float fov) Close = (new Vector3(0.75f, 1.0f, 0.95f), new Vector3(0.18f, 0.72f, 0.45f), 35f);

        /// Renders the main camera to captureDir/name.png.
        static void Capture(string name, (Vector3 from, Vector3 at, float fov) view)
        {
            var args = Environment.GetCommandLineArgs();
            int i = Array.IndexOf(args, "-captureDir");
            if (i < 0 || i == args.Length - 1) return;
            string dir = args[i + 1];
            Directory.CreateDirectory(dir);

            var cam = Camera.main;
            cam.transform.position = view.from;
            cam.transform.LookAt(view.at);
            cam.fieldOfView = view.fov;

            var rt = new RenderTexture(1920, 1080, 24, RenderTextureFormat.ARGB32, RenderTextureReadWrite.sRGB);
            var request = new RenderPipeline.StandardRequest { destination = rt };
            for (int n = 0; n < 16; n++)   // HDRP needs a few frames for exposure to settle
                RenderPipeline.SubmitRenderRequest(cam, request);
            var prev = RenderTexture.active;
            RenderTexture.active = rt;
            var tex = new Texture2D(rt.width, rt.height, TextureFormat.RGB24, false);
            tex.ReadPixels(new Rect(0, 0, rt.width, rt.height), 0, 0);
            RenderTexture.active = prev;
            File.WriteAllBytes(Path.Combine(dir, name + ".png"), tex.EncodeToPNG());
            UnityEngine.Object.Destroy(tex);
            rt.Release();
        }
    }
}
