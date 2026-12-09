using System.IO;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.Rendering.HighDefinition;

namespace RoboticsShowcase.Editor
{
    /// <summary>
    /// Builds the SimArena scene: a 10 m x 10 m walled room with a 1 m grid floor,
    /// a physically based sky and a sun. Everything is generated from code so the
    /// scene can be rebuilt at any time and diffs stay readable.
    ///
    /// Headless, with a screenshot after each stage:
    ///   Unity -batchmode -projectPath RoboticsSim \
    ///     -executeMethod RoboticsShowcase.Editor.SimArenaBuilder.BuildFromCommandLine \
    ///     -captureDir /path/to/screens -quit
    /// </summary>
    public static class SimArenaBuilder
    {
        const string Root = "Assets/RoboticsShowcase";
        const string ScenePath = Root + "/Scenes/SimArena.unity";
        const string MaterialsDir = Root + "/Materials";
        const string TexturesDir = Root + "/Textures";
        const string SettingsDir = Root + "/Settings";

        // Room dimensions in metres (Unity units are metres, same as URDF/ROS).
        const float RoomSize = 10f;
        const float WallHeight = 2.5f;
        const float WallThickness = 0.2f;

        [MenuItem("Robotics Showcase/Build Sim Arena")]
        public static void BuildFromMenu() => Build(null);

        public static void BuildFromCommandLine()
        {
            string captureDir = null;
            var args = System.Environment.GetCommandLineArgs();
            for (int i = 0; i < args.Length - 1; i++)
                if (args[i] == "-captureDir") captureDir = args[i + 1];
            Build(captureDir);
        }

        static void Build(string captureDir)
        {
            EnsureFolders();
            var scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);

            // Stage 1: camera, sun and sky. An HDRP scene with nothing in it.
            var cam = CreateCamera();
            CreateSun();
            CreateSkyAndExposure();
            cam.transform.SetPositionAndRotation(new Vector3(0f, 1.6f, -4f), Quaternion.Euler(-8f, 20f, 0f));
            Capture(cam, captureDir, "01_sky_only");
            SetOverviewPose(cam);

            // Stage 2: the floor.
            var arena = new GameObject("Arena");
            CreateGround(arena.transform);
            CreateFloor(arena.transform);
            Capture(cam, captureDir, "02_floor");

            // Stage 3: four walls.
            CreateWalls(arena.transform);
            Capture(cam, captureDir, "03_walls");

            // Stage 4: a marker where robots will spawn in Tutorial 2.
            var spawn = new GameObject("RobotSpawn");
            spawn.transform.position = Vector3.zero;

            EditorSceneManager.SaveScene(scene, ScenePath);
            EditorBuildSettings.scenes = new[] { new EditorBuildSettingsScene(ScenePath, true) };
            AssetDatabase.SaveAssets();

            // A second, eye-level view from a corner.
            cam.transform.position = new Vector3(-4.2f, 1.6f, -4.2f);
            cam.transform.LookAt(new Vector3(1.5f, 0.8f, 1.5f));
            Capture(cam, captureDir, "04_eye_level");
            SetOverviewPose(cam);
            EditorSceneManager.SaveScene(scene, ScenePath);

            Debug.Log($"[RoboticsShowcase] Built {ScenePath}");
        }

        // ------------------------------------------------------------------ scene parts

        static Camera CreateCamera()
        {
            var go = new GameObject("Main Camera") { tag = "MainCamera" };
            var cam = go.AddComponent<Camera>();
            go.AddComponent<HDAdditionalCameraData>();
            cam.fieldOfView = 60f;
            cam.nearClipPlane = 0.05f;
            SetOverviewPose(cam);
            return cam;
        }

        // Looking slightly down into the room with the horizon (and sky) in frame.
        static void SetOverviewPose(Camera cam)
        {
            cam.transform.position = new Vector3(-9f, 6.5f, -9f);
            cam.transform.LookAt(new Vector3(0.5f, 0f, 0.5f));
        }

        static void CreateSun()
        {
            var go = new GameObject("Sun");
            var light = go.AddComponent<Light>();
            light.type = LightType.Directional;
            go.AddComponent<HDAdditionalLightData>();
            light.lightUnit = LightUnit.Lux;
            light.intensity = 100000f;           // bright midday sun
            light.colorTemperature = 5500f;
            light.useColorTemperature = true;
            light.shadows = LightShadows.Soft;
            go.transform.rotation = Quaternion.Euler(50f, -35f, 0f);
        }

        static void CreateSkyAndExposure()
        {
            var profile = ScriptableObject.CreateInstance<VolumeProfile>();

            var env = profile.Add<VisualEnvironment>(true);
            env.skyType.Override((int)SkyType.PhysicallyBased);
            env.skyAmbientMode.Override(SkyAmbientMode.Dynamic);

            profile.Add<PhysicallyBasedSky>(true);

            // Fixed exposure keeps renders identical from run to run, which matters
            // later when camera images feed perception code.
            var exposure = profile.Add<Exposure>(true);
            exposure.mode.Override(ExposureMode.Fixed);
            exposure.fixedExposure.Override(13f);

            var fog = profile.Add<Fog>(true);
            fog.enabled.Override(true);
            fog.meanFreePath.Override(400f);

            string path = SettingsDir + "/SimArenaVolumeProfile.asset";
            AssetDatabase.DeleteAsset(path);
            AssetDatabase.CreateAsset(profile, path);
            foreach (var c in profile.components)
            {
                c.name = c.GetType().Name;
                AssetDatabase.AddObjectToAsset(c, profile);
            }
            AssetDatabase.SaveAssets();

            var go = new GameObject("Sky and Fog Volume");
            var volume = go.AddComponent<Volume>();
            volume.isGlobal = true;
            volume.sharedProfile = profile;
        }

        static void CreateFloor(Transform parent)
        {
            var tex = CreateGridTexture();
            var mat = CreateLitMaterial("Floor_Grid", new Color(0.55f, 0.56f, 0.58f), 0.35f);
            mat.SetTexture("_BaseColorMap", tex);
            float extent = RoomSize + WallThickness * 2f;
            mat.SetTextureScale("_BaseColorMap", new Vector2(extent, extent)); // one tile per metre
            EditorUtility.SetDirty(mat);

            var floor = GameObject.CreatePrimitive(PrimitiveType.Cube);
            floor.name = "Floor";
            floor.transform.SetParent(parent);
            // Top face sits exactly at y = 0 so robot feet and wheels start on the ground.
            floor.transform.localScale = new Vector3(extent, 0.2f, extent);
            floor.transform.position = new Vector3(0f, -0.1f, 0f);
            floor.GetComponent<MeshRenderer>().sharedMaterial = mat;
            floor.isStatic = true;
            // Cube UVs span 0..1 per face, so the tiling above gives 1 m squares.
        }

        /// A large plain apron around the room so the horizon isn't the bare planet surface.
        static void CreateGround(Transform parent)
        {
            var mat = CreateLitMaterial("Ground_Concrete", new Color(0.42f, 0.42f, 0.4f), 0.15f);
            var ground = GameObject.CreatePrimitive(PrimitiveType.Plane); // 10 m x 10 m at scale 1
            ground.name = "Ground";
            ground.transform.SetParent(parent);
            ground.transform.position = new Vector3(0f, -0.01f, 0f);
            ground.transform.localScale = new Vector3(20f, 1f, 20f);   // 200 m x 200 m
            ground.GetComponent<MeshRenderer>().sharedMaterial = mat;
            ground.isStatic = true;
        }

        static void CreateWalls(Transform parent)
        {
            var mat = CreateLitMaterial("Wall", new Color(0.82f, 0.8f, 0.76f), 0.2f);
            var walls = new GameObject("Walls").transform;
            walls.SetParent(parent);

            float half = RoomSize / 2f + WallThickness / 2f;
            float length = RoomSize + WallThickness * 2f;
            MakeWall(walls, mat, "Wall_North", new Vector3(0f, WallHeight / 2f, half), new Vector3(length, WallHeight, WallThickness));
            MakeWall(walls, mat, "Wall_South", new Vector3(0f, WallHeight / 2f, -half), new Vector3(length, WallHeight, WallThickness));
            MakeWall(walls, mat, "Wall_East", new Vector3(half, WallHeight / 2f, 0f), new Vector3(WallThickness, WallHeight, RoomSize));
            MakeWall(walls, mat, "Wall_West", new Vector3(-half, WallHeight / 2f, 0f), new Vector3(WallThickness, WallHeight, RoomSize));
        }

        static void MakeWall(Transform parent, Material mat, string name, Vector3 pos, Vector3 size)
        {
            var wall = GameObject.CreatePrimitive(PrimitiveType.Cube);
            wall.name = name;
            wall.transform.SetParent(parent);
            wall.transform.position = pos;
            wall.transform.localScale = size;
            wall.GetComponent<MeshRenderer>().sharedMaterial = mat;
            wall.isStatic = true;
        }

        // ------------------------------------------------------------------ assets

        static Material CreateLitMaterial(string name, Color color, float smoothness)
        {
            string path = $"{MaterialsDir}/{name}.mat";
            AssetDatabase.DeleteAsset(path);
            var mat = new Material(Shader.Find("HDRP/Lit"));
            mat.SetColor("_BaseColor", color);
            mat.SetFloat("_Smoothness", smoothness);
            mat.SetFloat("_Metallic", 0f);
            AssetDatabase.CreateAsset(mat, path);
            return mat;
        }

        /// A 1 m floor tile: light fill, thin lines on each edge and a slightly
        /// heavier line every tile so distances can be read off screenshots.
        static Texture2D CreateGridTexture()
        {
            const int size = 512;
            const int line = 3;
            var tex = new Texture2D(size, size, TextureFormat.RGBA32, true);
            var fill = new Color(0.92f, 0.92f, 0.92f);
            var ink = new Color(0.25f, 0.27f, 0.3f);
            var faint = new Color(0.78f, 0.79f, 0.8f);
            for (int y = 0; y < size; y++)
            for (int x = 0; x < size; x++)
            {
                bool edge = x < line || y < line || x >= size - line || y >= size - line;
                bool tenth = (x % (size / 10) == 0) || (y % (size / 10) == 0); // 10 cm sub-grid
                tex.SetPixel(x, y, edge ? ink : tenth ? faint : fill);
            }
            tex.Apply();

            string path = TexturesDir + "/FloorGrid_1m.png";
            File.WriteAllBytes(path, tex.EncodeToPNG());
            Object.DestroyImmediate(tex);
            AssetDatabase.ImportAsset(path);

            var importer = (TextureImporter)AssetImporter.GetAtPath(path);
            importer.wrapMode = TextureWrapMode.Repeat;
            importer.anisoLevel = 8;
            importer.mipmapEnabled = true;
            importer.sRGBTexture = true;
            importer.SaveAndReimport();
            return AssetDatabase.LoadAssetAtPath<Texture2D>(path);
        }

        static void EnsureFolders()
        {
            foreach (var dir in new[] { Root, Root + "/Scenes", MaterialsDir, TexturesDir, SettingsDir })
                if (!AssetDatabase.IsValidFolder(dir))
                {
                    var parentDir = Path.GetDirectoryName(dir).Replace('\\', '/');
                    AssetDatabase.CreateFolder(parentDir, Path.GetFileName(dir));
                }
        }

        // ------------------------------------------------------------------ screenshots

        /// Renders the camera off-screen and writes a PNG. HDRP needs a few frames for
        /// the sky and history buffers to settle, so the camera is rendered several times.
        internal static void Capture(Camera cam, string dir, string name, int width = 1920, int height = 1080)
        {
            if (string.IsNullOrEmpty(dir)) return;
            Directory.CreateDirectory(dir);

            var rt = new RenderTexture(width, height, 24, RenderTextureFormat.ARGB32, RenderTextureReadWrite.sRGB);
            rt.Create();
            var request = new RenderPipeline.StandardRequest { destination = rt };
            for (int i = 0; i < 24; i++)
            {
                if (RenderPipeline.SupportsRenderRequest(cam, request))
                    RenderPipeline.SubmitRenderRequest(cam, request);
                else
                {
                    cam.targetTexture = rt;
                    cam.Render();
                    cam.targetTexture = null;
                }
            }

            var prev = RenderTexture.active;
            RenderTexture.active = rt;
            var tex = new Texture2D(width, height, TextureFormat.RGB24, false);
            tex.ReadPixels(new Rect(0, 0, width, height), 0, 0);
            tex.Apply();
            RenderTexture.active = prev;

            File.WriteAllBytes(Path.Combine(dir, name + ".png"), tex.EncodeToPNG());
            Object.DestroyImmediate(tex);
            rt.Release();
            Object.DestroyImmediate(rt);
            Debug.Log($"[RoboticsShowcase] Captured {name}.png");
        }
    }
}
