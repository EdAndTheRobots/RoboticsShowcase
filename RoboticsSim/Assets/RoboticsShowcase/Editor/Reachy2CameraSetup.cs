using System.Linq;
using RoboticsShowcase.Cameras;
using RoboticsShowcase.Editor.Urdf;
using RoboticsShowcase.Robots;
using RoboticsShowcase.Ros;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.Rendering;

namespace RoboticsShowcase.Editor
{
    /// <summary>
    /// Gives Reachy 2 its eyes: the stereo fisheye pair in the head and the RGB-D camera in
    /// the torso, with the real robot's calibration, topics and frames, plus a table of things
    /// to look at.
    ///
    ///   Unity -batchmode -projectPath RoboticsSim \
    ///     -executeMethod RoboticsShowcase.Editor.Reachy2CameraSetup.AddToArena -quit
    /// </summary>
    public static class Reachy2CameraSetup
    {
        const string Root = "Assets/RoboticsShowcase";
        const string ScenePath = Root + "/Scenes/SimArena.unity";
        const string Shaders = Root + "/Runtime/Cameras/Shaders/";

        // Head: 2x Sony IMX296 behind fisheye lenses, 1440x1080 scaled by 2/3 to the 960x720 the
        // robot streams. Numbers are from a head calibration Pollen publishes with their vision
        // library (pollen-vision, tests/data/calibration_unit_tests.json), scaled the same way.
        static CameraIntrinsics HeadLens(double fx, double fy, double cx, double cy, params double[] d) => new()
        {
            width = 960, height = 720, model = LensModel.Equidistant, d = d,
            fx = fx * 2 / 3, fy = fy * 2 / 3, cx = (cx + 0.5) * 2 / 3 - 0.5, cy = (cy + 0.5) * 2 / 3 - 0.5,
        };

        static CameraIntrinsics LeftLens => HeadLens(537.2498168945312, 536.2261962890625, 745.3109130859375, 548.589111328125,
            -0.009918003343045712, 0.0047682300209999084, -0.005763576831668615, 0.0009421759750694036);

        static CameraIntrinsics RightLens => HeadLens(536.1190185546875, 533.9508056640625, 786.606201171875, 549.7108154296875,
            -0.011165359057486057, 0.005260963924229145, -0.005701752379536629, 0.0008445386774837971);

        // Torso: Orbbec Gemini 336. Calibration printed in Pollen's SDK documentation.
        static CameraIntrinsics TorsoLens => new()
        {
            width = 1280, height = 720, model = LensModel.RationalPolynomial,
            fx = 692.074646, fy = 691.86395264, cx = 637.12384033, cy = 358.03106689,
            d = new[] { 6.69530872e-03, -5.04049882e-02, 3.94786854e-04, 6.92563481e-05, 3.36577334e-02, 0, 0, 0 },
        };

        // The rectified view the head images can be flattened to: 91 degrees wide, as in Pollen's
        // own Gazebo model, with the two eyes 65 mm apart.
        const double RectF = 472.2, EyeSpacing = 0.065;

        [MenuItem("Robotics Showcase/Add Reachy 2 Cameras")]
        public static void AddToArena()
        {
            var scene = EditorSceneManager.OpenScene(ScenePath, OpenSceneMode.Single);
            var robot = Object.FindAnyObjectByType<Robot>();
            var bridge = GameObject.Find("ROS 2 Bridge");
            if (robot == null || bridge == null)
            {
                Debug.LogError("[RoboticsShowcase] Import Reachy 2 and add the ROS 2 bridge first");
                return;
            }
            foreach (var old in Object.FindObjectsByType<SensorCamera>()) Object.DestroyImmediate(old.gameObject);
            foreach (var old in bridge.GetComponents<CameraRig>()) Object.DestroyImmediate(old);
            foreach (var old in bridge.GetComponents<ClockPublisher>()) Object.DestroyImmediate(old);

            var left = Add(robot, "left_camera_optical", "Head Camera Left", LeftLens, 11,
                RectifiedP(0), "/teleop_camera/left_image/image_raw", "/teleop_camera/left_image/image_raw/camera_info");
            var right = Add(robot, "right_camera_optical", "Head Camera Right", RightLens, 12,
                RectifiedP(-RectF * EyeSpacing), "/teleop_camera/right_image/image_raw", "/teleop_camera/right_image/image_raw/camera_info");

            // URDF puts both optical frames inside the head's shell, so the head's own cameras
            // must look through it.
            left.blindTo = right.blindTo = 1 << HideHousing(robot, "head");

            var t = TorsoLens;
            var torso = Add(robot, "depth_cam_rgb_optical_frame", "Torso Camera", t, 13,
                new[] { t.fx, 0, t.cx, 0, 0, t.fy, t.cy, 0, 0, 0, 1, 0 }, "/camera/color/image_raw", "/camera/color/camera_info");
            torso.depth = true;
            torso.vignette = 0.1f;
            torso.depthShader = AssetDatabase.LoadAssetAtPath<Shader>(Shaders + "DepthGrab.shader");
            torso.depthFocalTimesBaseline = 640f * 0.05f;   // 1280 px across 90 degrees, imagers 50 mm apart
            var pub = torso.GetComponent<CameraPublisher>();
            pub.depthTopic = "/camera/depth/image_raw";
            pub.depthInfoTopic = "/camera/depth/camera_info";

            bridge.AddComponent<CameraRig>().cameras = new[] { left, right, torso };
            bridge.AddComponent<ClockPublisher>();

            BuildTargets();
            EditorSceneManager.MarkSceneDirty(scene);
            EditorSceneManager.SaveScene(scene);
            Debug.Log("[RoboticsShowcase] Reachy 2 can see: 2 head cameras, 1 torso RGB-D camera");
        }

        /// Moves a link's looks to a layer that cameras can ignore. A camera that ignores an object
        /// loses its shadow too, so invisible stand-ins stay behind to cast it.
        static int HideHousing(Robot robot, string link)
        {
            const string standIn = " (shadow)";
            int layer = RobotLayer.Find("Camera housing");
            var visuals = robot.GetComponentsInChildren<Transform>(true).First(x => x.name == link).Find("Visuals");
            foreach (var old in visuals.GetComponentsInChildren<Transform>().Where(t => t.name.EndsWith(standIn)).ToArray())
                Object.DestroyImmediate(old.gameObject);
            foreach (var part in visuals.GetComponentsInChildren<MeshRenderer>())
            {
                var shadow = new GameObject(part.name + standIn);
                shadow.transform.SetParent(part.transform, false);
                shadow.AddComponent<MeshFilter>().sharedMesh = part.GetComponent<MeshFilter>().sharedMesh;
                var r = shadow.AddComponent<MeshRenderer>();
                r.sharedMaterials = part.sharedMaterials;
                r.shadowCastingMode = ShadowCastingMode.ShadowsOnly;
                part.gameObject.layer = layer;
                part.shadowCastingMode = ShadowCastingMode.Off;
            }
            return layer;
        }

        static double[] RectifiedP(double tx) => new[] { RectF, 0, 479.5, tx, 0, RectF, 359.5, 0, 0, 0, 1, 0 };

        static SensorCamera Add(Robot robot, string frame, string name, CameraIntrinsics lens, int seed, double[] p, string image, string info)
        {
            var link = robot.GetComponentsInChildren<Transform>(true).First(x => x.name == frame);
            var go = new GameObject(name);
            go.transform.SetParent(link, false);
            var cam = go.AddComponent<SensorCamera>();
            cam.cameraName = name;
            cam.frameId = frame;
            cam.intrinsics = lens;
            cam.rectifiedP = p;
            cam.seed = seed;
            cam.compute = AssetDatabase.LoadAssetAtPath<ComputeShader>(Shaders + "SensorCamera.compute");
            var pub = go.AddComponent<CameraPublisher>();
            pub.imageTopic = image;
            pub.infoTopic = info;
            return cam;
        }

        // ------------------------------------------------------------------ something to look at

        [MenuItem("Robotics Showcase/Rebuild Vision Targets")]
        public static void RebuildTargets()
        {
            var scene = EditorSceneManager.OpenScene(ScenePath, OpenSceneMode.Single);
            BuildTargets();
            EditorSceneManager.MarkSceneDirty(scene);
            EditorSceneManager.SaveScene(scene);
        }

        static void BuildTargets()
        {
            var old = GameObject.Find("Vision Targets");
            if (old != null) Object.DestroyImmediate(old);
            var root = new GameObject("Vision Targets").transform;

            // Unity's +z is the way Reachy faces. The table is low so that the torso camera,
            // which looks steeply down, sees the cubes too, and so the arms can't reach it.
            Box(root, "Table", new Vector3(0, 0.225f, 1.05f), new Vector3(1.2f, 0.45f, 0.6f), new Color(0.45f, 0.32f, 0.2f));
            Box(root, "Green cube", new Vector3(0f, 0.525f, 0.95f), Vector3.one * 0.15f, new Color(0.06f, 0.5f, 0.12f));
            Box(root, "Blue cube", new Vector3(0.32f, 0.55f, 1.0f), Vector3.one * 0.2f, new Color(0.05f, 0.15f, 0.7f));
            Box(root, "Far post", new Vector3(-1.6f, 0.75f, 3f), new Vector3(0.2f, 1.5f, 0.2f), new Color(0.85f, 0.6f, 0.05f));
            Box(root, "Near post", new Vector3(1.5f, 0.75f, 2f), new Vector3(0.2f, 1.5f, 0.2f), new Color(0.6f, 0.1f, 0.55f));

            // Tutorial 6: the red cube moves within the right hand's reach, onto a side table.
            // Its near edge is 45 cm out: a forearm swinging up from hanging sweeps a circle about
            // 43 cm across from the elbow, and must clear it. The cube is hand-sized (5 cm) and
            // loose, so a clumsy hand would knock it over, and Tutorial 7 can pick it up.
            Box(root, "Side table", new Vector3(0.2f, 0.3375f, 0.6f), new Vector3(0.3f, 0.675f, 0.3f), new Color(0.45f, 0.32f, 0.2f));
            var cube = Box(root, "Red cube", new Vector3(0.2f, 0.7f, 0.48f), Vector3.one * 0.05f, new Color(0.75f, 0.07f, 0.05f));
            var body = cube.AddComponent<Rigidbody>();
            body.mass = 0.1f;   // a 5 cm cube of wood
        }

        static GameObject Box(Transform parent, string name, Vector3 centre, Vector3 size, Color color)
        {
            string path = $"{Root}/Materials/Target_{name.Replace(' ', '_')}.mat";
            var mat = AssetDatabase.LoadAssetAtPath<Material>(path);
            if (mat == null)
            {
                mat = new Material(Shader.Find("HDRP/Lit"));
                AssetDatabase.CreateAsset(mat, path);
            }
            mat.SetColor("_BaseColor", color);
            mat.SetFloat("_Smoothness", 0.25f);
            EditorUtility.SetDirty(mat);

            var box = GameObject.CreatePrimitive(PrimitiveType.Cube);
            box.name = name;
            box.transform.SetParent(parent);
            box.transform.position = centre;
            box.transform.localScale = size;
            box.GetComponent<MeshRenderer>().sharedMaterial = mat;
            return box;
        }
    }
}
