using System.Linq;
using RoboticsShowcase.Robots;
using RoboticsShowcase.Ros;
using Unity.Robotics.ROSTCPConnector;
using UnityEditor;
using UnityEditor.Build;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace RoboticsShowcase.Editor
{
    /// <summary>
    /// Adds a "ROS 2 Bridge" object to the arena: the TCP connection to the endpoint
    /// running in Docker, plus the three components that talk to Reachy 2.
    ///
    ///   Unity -batchmode -projectPath RoboticsSim \
    ///     -executeMethod RoboticsShowcase.Editor.RosBridgeSetup.AddToArena -quit
    /// </summary>
    public static class RosBridgeSetup
    {
        const string ScenePath = "Assets/RoboticsShowcase/Scenes/SimArena.unity";

        [MenuItem("Robotics Showcase/Add ROS 2 Bridge")]
        public static void AddToArena()
        {
            UseRos2Protocol();
            var scene = EditorSceneManager.OpenScene(ScenePath, OpenSceneMode.Single);
            var old = GameObject.Find("ROS 2 Bridge");
            if (old != null) Object.DestroyImmediate(old);

            var bridge = new GameObject("ROS 2 Bridge");
            var ros = bridge.AddComponent<ROSConnection>();
            ros.RosIPAddress = "127.0.0.1";   // Docker publishes the endpoint's port on localhost
            ros.RosPort = 10000;
            ros.ConnectOnStart = true;
            ros.ShowHud = true;

            var robot = Object.FindAnyObjectByType<Robot>();
            bridge.AddComponent<ArrowKeysJoyPublisher>();
            bridge.AddComponent<JointCommandSubscriber>().robot = robot;
            bridge.AddComponent<JointStatePublisher>().robot = robot;

            EditorSceneManager.MarkSceneDirty(scene);
            EditorSceneManager.SaveScene(scene);
            Debug.Log($"[RoboticsShowcase] ROS 2 bridge added, driving {(robot ? robot.name : "no robot!")}");
        }

        /// The connector speaks ROS 1 unless the ROS2 symbol is defined: ROS 2 headers
        /// have no seq field, so the two wire formats differ.
        static void UseRos2Protocol()
        {
            var target = NamedBuildTarget.Standalone;
            PlayerSettings.GetScriptingDefineSymbols(target, out var defines);
            if (System.Array.IndexOf(defines, "ROS2") >= 0) return;
            PlayerSettings.SetScriptingDefineSymbols(target, defines.Append("ROS2").ToArray());
        }
    }
}
