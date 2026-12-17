using System;
using System.Collections;
using System.IO;
using NUnit.Framework;
using RoboticsShowcase.Robots;
using RosMessageTypes.Sensor;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;
using UnityEngine.InputSystem;
using UnityEngine.InputSystem.LowLevel;
using UnityEngine.Rendering;
using UnityEngine.SceneManagement;
using UnityEngine.TestTools;

namespace RoboticsShowcase.Tests
{
    /// <summary>
    /// The whole loop, headless: a virtual Up arrow goes to ROS 2 as /joy, the arm_lift
    /// node in Docker answers on /reachy/joint_commands, and Reachy 2's shoulders move.
    /// Needs the ROS 2 container running:  docker compose -f ros2/compose.yaml up -d
    ///
    ///   Unity -batchmode -projectPath RoboticsSim -runTests -testPlatform PlayMode \
    ///     -captureDir /path/to/screens
    /// </summary>
    public class ArmTeleopRoundTripTest
    {
        Keyboard keyboard;
        int commandsReceived;
        float firstMovingCommandAt = -1f;

        [UnityTest]
        public IEnumerator ArrowKeysMoveBothArmsThroughRos2()
        {
            // Batch mode never has focus; let the fake keyboard through anyway.
            InputSystem.settings.backgroundBehavior = InputSettings.BackgroundBehavior.IgnoreFocus;
#if UNITY_EDITOR
            InputSystem.settings.editorInputBehaviorInPlayMode = InputSettings.EditorInputBehaviorInPlayMode.AllDeviceInputAlwaysGoesToGameView;
#endif
            keyboard = InputSystem.AddDevice<Keyboard>();

            SceneManager.LoadScene("SimArena");
            yield return null;
            yield return null;

            var robot = UnityEngine.Object.FindAnyObjectByType<Robot>();
            var right = robot.Joint("r_shoulder_pitch");
            var left = robot.Joint("l_shoulder_pitch");
            ROSConnection.GetOrCreateInstance().Subscribe<JointStateMsg>("/reachy/joint_commands", msg =>
            {
                commandsReceived++;
                if (firstMovingCommandAt < 0f && msg.position.Length > 0 && msg.position[0] < -0.001)
                    firstMovingCommandAt = Time.realtimeSinceStartup;
            });

            // arm_lift only speaks while a key is held, so silence now is expected.
            yield return WaitUntil(() => ROSConnection.GetOrCreateInstance().HasConnectionThread, 15f, "no ROS connection");
            yield return new WaitForSeconds(2f);
            Capture("t3_01_arms_down");
            float start = right.Position;

            Hold(Key.UpArrow);
            float pressedAt = Time.realtimeSinceStartup;
            yield return WaitUntil(() => commandsReceived > 0, 15f,
                "No /reachy/joint_commands from ROS 2. Is the container up? docker compose -f ros2/compose.yaml up -d");
            yield return new WaitForSeconds(1.0f);
            Debug.Log($"[RoboticsShowcase] key to first ROS 2 command: {(firstMovingCommandAt - pressedAt) * 1000f:F0} ms, {commandsReceived} commands so far");
            Capture("t3_02_raising");
            yield return new WaitForSeconds(1.5f);
            Hold(null);
            yield return new WaitForSeconds(0.8f);
            Capture("t3_03_arms_up");
            Debug.Log($"[RoboticsShowcase] after Up: right {right.Position:F2} rad, left {left.Position:F2} rad (started {start:F2})");

            Assert.Less(right.Position, start - 1.0f, "right arm should swing forward and up");
            Assert.Less(left.Position, start - 1.0f, "left arm should swing forward and up");
            Assert.AreEqual(right.Position, left.Position, 0.05f, "both arms should move together");

            float raised = right.Position;
            yield return new WaitForSeconds(1f);
            Assert.AreEqual(raised, right.Position, 0.05f, "arms should hold when no key is pressed");

            Hold(Key.DownArrow);
            yield return new WaitForSeconds(3f);
            Hold(null);
            yield return new WaitForSeconds(1f);
            Capture("t3_04_lowered");
            Debug.Log($"[RoboticsShowcase] after Down: right {right.Position:F2} rad, left {left.Position:F2} rad");
            Assert.AreEqual(start, right.Position, 0.1f, "Down should bring the arms back");
        }

        [TearDown]
        public void TearDown()
        {
            if (keyboard != null) InputSystem.RemoveDevice(keyboard);
        }

        void Hold(Key? key)
        {
            var state = key.HasValue ? new KeyboardState(key.Value) : new KeyboardState();
            InputSystem.QueueStateEvent(keyboard, state);
        }

        static IEnumerator WaitUntil(Func<bool> done, float timeout, string failure)
        {
            float end = Time.realtimeSinceStartup + timeout;
            while (!done())
            {
                if (Time.realtimeSinceStartup > end) Assert.Fail(failure);
                yield return null;
            }
        }

        /// Renders the main camera, framed on the robot, to captureDir/name.png.
        static void Capture(string name)
        {
            string dir = null;
            var args = Environment.GetCommandLineArgs();
            for (int i = 0; i < args.Length - 1; i++)
                if (args[i] == "-captureDir") dir = args[i + 1];
            if (dir == null) return;
            Directory.CreateDirectory(dir);

            var cam = Camera.main;
            cam.transform.position = new Vector3(1.9f, 1.35f, 1.7f);
            cam.transform.LookAt(new Vector3(0f, 1.0f, 0f));
            cam.fieldOfView = 42f;

            var rt = new RenderTexture(1920, 1080, 24, RenderTextureFormat.ARGB32, RenderTextureReadWrite.sRGB);
            var request = new RenderPipeline.StandardRequest { destination = rt };
            for (int i = 0; i < 16; i++)   // HDRP needs a few frames for exposure to settle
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
