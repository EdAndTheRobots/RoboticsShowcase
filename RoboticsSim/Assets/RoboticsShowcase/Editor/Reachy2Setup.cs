using System.Linq;
using RoboticsShowcase.Editor.Urdf;
using RoboticsShowcase.Robots;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace RoboticsShowcase.Editor
{
    /// <summary>
    /// Everything Reachy 2-specific about the import lives here; the URDF builder
    /// itself knows nothing about any particular robot.
    ///
    /// Headless, with screenshots:
    ///   Unity -batchmode -projectPath RoboticsSim \
    ///     -executeMethod RoboticsShowcase.Editor.Reachy2Setup.ImportFromCommandLine \
    ///     -captureDir /path/to/screens -quit
    /// </summary>
    public static class Reachy2Setup
    {
        const string RobotDir = "Assets/RoboticsShowcase/Robots/Reachy2";
        const string UrdfPath = RobotDir + "/reachy2.urdf";
        const string PrefabPath = RobotDir + "/Reachy2.prefab";
        const string ScenePath = "Assets/RoboticsShowcase/Scenes/SimArena.unity";

        public static UrdfImportOptions Options => new()
        {
            Stiffness = 5000f,
            Damping = 200f,
            ImmovableBase = false,   // it stands on its own three wheels
            SelfCollision = false,
            // The torso sits on a tripod: one telescopic back bar plus two side struts
            // that close a loop back to the base. An articulation is a tree, so the
            // struts only follow along as mimic joints, and their colliders, which
            // can't stay exactly on the base anchors, are left out.
            NoCollisionLinks = new() { "left_bar_inner", "left_bar_base", "right_bar_inner", "right_bar_base" },
        };

        [MenuItem("Robotics Showcase/Import Reachy 2")]
        public static void ImportFromMenu() => Import(null);

        public static void ImportFromCommandLine()
        {
            var args = System.Environment.GetCommandLineArgs();
            string captureDir = null;
            for (int i = 0; i < args.Length - 1; i++)
                if (args[i] == "-captureDir") captureDir = args[i + 1];
            Import(captureDir);
        }

        static void Import(string captureDir)
        {
            // 1. URDF -> prefab
            var built = UrdfArticulationBuilder.Build(UrdfPath, Options, out var report);
            built.name = "Reachy2";
            var prefab = PrefabUtility.SaveAsPrefabAsset(built, PrefabPath);
            Object.DestroyImmediate(built);
            Debug.Log($"[RoboticsShowcase] Reachy 2: {report}");

            // 2. Prefab -> arena, standing on the RobotSpawn marker
            var scene = EditorSceneManager.OpenScene(ScenePath, OpenSceneMode.Single);
            foreach (var old in Object.FindObjectsByType<Robot>())
                Object.DestroyImmediate(old.gameObject);
            var spawn = GameObject.Find("RobotSpawn");
            var robot = (GameObject)PrefabUtility.InstantiatePrefab(prefab, scene);
            if (spawn != null)
                robot.transform.SetPositionAndRotation(spawn.transform.position, spawn.transform.rotation);
            EditorSceneManager.SaveScene(scene);

            if (captureDir == null) return;

            // 3. Screenshots, then a settle test: does it stand still under gravity?
            var cam = Object.FindAnyObjectByType<Camera>();
            Shoot(cam, captureDir, "01_hero", new Vector3(1.55f, 1.35f, 1.9f), new Vector3(0f, 0.85f, 0f), 40f);
            Shoot(cam, captureDir, "02_side", new Vector3(2.4f, 1.1f, 0f), new Vector3(0f, 0.8f, 0f), 45f);
            Shoot(cam, captureDir, "03_in_arena", new Vector3(-4.2f, 1.6f, -4.2f), new Vector3(0f, 0.8f, 0f), 50f);
            ShowColliders(robot, true);
            Shoot(cam, captureDir, "04_colliders", new Vector3(1.55f, 1.35f, 1.9f), new Vector3(0f, 0.85f, 0f), 40f);
            ShowColliders(robot, false);

            SettleTest(robot, captureDir, cam);

            // Leave the saved scene untouched by the test.
            EditorSceneManager.OpenScene(ScenePath, OpenSceneMode.Single);
        }

        static void Shoot(Camera cam, string dir, string name, Vector3 from, Vector3 at, float fov)
        {
            cam.transform.position = from;
            cam.transform.LookAt(at);
            cam.fieldOfView = fov;
            SimArenaBuilder.Capture(cam, dir, name);
        }

        /// Swaps the visuals for translucent copies of the collision shapes, for one picture.
        static void ShowColliders(GameObject robot, bool show)
        {
            foreach (var t in robot.GetComponentsInChildren<Transform>(true).Where(t => t.name == "Visuals"))
                t.gameObject.SetActive(!show);
            if (!show)
            {
                foreach (var t in robot.GetComponentsInChildren<Transform>(true).Where(t => t.name == "ColliderPreview").ToList())
                    Object.DestroyImmediate(t.gameObject);
                return;
            }
            var mat = new Material(Shader.Find("HDRP/Lit"));
            mat.SetColor("_BaseColor", new Color(0.2f, 0.75f, 0.45f));
            foreach (var c in robot.GetComponentsInChildren<Collider>())
            {
                var preview = new GameObject("ColliderPreview");
                preview.transform.SetParent(c.transform, false);
                var mf = preview.AddComponent<MeshFilter>();
                switch (c)
                {
                    case BoxCollider b:
                        mf.sharedMesh = Resources.GetBuiltinResource<Mesh>("Cube.fbx");
                        preview.transform.localPosition = b.center;
                        preview.transform.localScale = b.size;
                        break;
                    case SphereCollider s:
                        mf.sharedMesh = Resources.GetBuiltinResource<Mesh>("Sphere.fbx");
                        preview.transform.localScale = Vector3.one * s.radius * 2f;
                        break;
                    case MeshCollider m:
                        mf.sharedMesh = m.sharedMesh;
                        break;
                }
                preview.AddComponent<MeshRenderer>().sharedMaterial = mat;
            }
        }

        /// Steps physics for three seconds and reports how far key links drifted.
        static void SettleTest(GameObject robot, string captureDir, Camera cam)
        {
            var links = new[] { "base_link", "torso", "head", "r_wrist_link", "l_wrist_link" }
                .Select(n => robot.GetComponentsInChildren<Transform>().FirstOrDefault(t => t.name == n))
                .Where(t => t != null).ToArray();
            var start = links.Select(t => t.position).ToArray();

            var previous = Physics.simulationMode;
            Physics.simulationMode = SimulationMode.Script;
            const float dt = 0.005f;
            for (int step = 1; step <= 600; step++)
            {
                Physics.Simulate(dt);
                if (step % 200 == 0)
                    Debug.Log($"[RoboticsShowcase] settle t={step * dt:F1}s " + string.Join(", ",
                        links.Select((t, i) => $"{t.name} {(t.position - start[i]).magnitude * 1000f:F1} mm")));
            }
            Shoot(cam, captureDir, "05_after_3s", new Vector3(1.55f, 1.35f, 1.9f), new Vector3(0f, 0.85f, 0f), 40f);

            // Sign check: a negative elbow pitch should fold both forearms forward,
            // the way the real robot moves. A wrong axis would fold them backwards.
            var joints = robot.GetComponentsInChildren<RobotJoint>().ToDictionary(j => j.jointName);
            joints["r_elbow_pitch"].Target = -1.4f;
            joints["l_elbow_pitch"].Target = -1.4f;
            joints["r_shoulder_pitch"].Target = -0.4f;
            joints["l_shoulder_pitch"].Target = -0.4f;
            for (int step = 0; step < 400; step++) Physics.Simulate(dt);
            Debug.Log($"[RoboticsShowcase] elbows at {joints["r_elbow_pitch"].Position:F2} / {joints["l_elbow_pitch"].Position:F2} rad, " +
                      $"right wrist now {links.First(t => t.name == "r_wrist_link").position}");
            Physics.simulationMode = previous;
            Shoot(cam, captureDir, "06_elbows_bent", new Vector3(1.9f, 1.2f, 1.4f), new Vector3(0f, 0.9f, 0f), 40f);
        }
    }
}
