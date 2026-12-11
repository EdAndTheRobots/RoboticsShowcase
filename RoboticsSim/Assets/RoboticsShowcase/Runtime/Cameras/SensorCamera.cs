using System;
using System.Collections.Generic;
using Unity.Collections;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.Rendering.HighDefinition;

namespace RoboticsShowcase.Cameras
{
    /// <summary>
    /// One simulated camera. Sits on a URDF optical frame, renders through a calibrated lens,
    /// adds sensor noise on the GPU, and hands back raw bytes in the layout a camera driver
    /// would: rgb8, and optionally 16UC1 depth in millimetres aligned to the same pixels.
    ///
    /// Unity can only render flat (pinhole) views, and no flat view is 150 degrees wide. So a
    /// fisheye is stitched from two flat views turned 45 degrees left and right: for every
    /// output pixel we work out, once, which view holds the light that would have hit it.
    /// </summary>
    public class SensorCamera : MonoBehaviour
    {
        public string cameraName = "camera";
        [Tooltip("Optical frame this camera sits in (x right, y down, z forward): the image's frame_id.")]
        public string frameId = "camera_optical";
        public CameraIntrinsics intrinsics = new();
        [Tooltip("3x4 projection for the rectified image, row by row, as CameraInfo.P wants it.")]
        public double[] rectifiedP = new double[12];
        public bool depth;
        [Tooltip("Layers this camera looks straight through, such as the housing its lens pokes out of.")]
        public LayerMask blindTo;

        [Header("Sensor noise")]
        public float readNoise = 0.0015f;
        public float shotNoise = 0.0002f;
        [Range(0, 1)] public float vignette = 0.25f;
        public int seed = 1;

        [Header("Stereo depth")]
        [Tooltip("Focal length (pixels) times stereo baseline (metres).")]
        public float depthFocalTimesBaseline = 32f;
        [Tooltip("Matching error, pixels of disparity.")]
        public float disparityNoise = 0.08f;
        public float minDepth = 0.1f, maxDepth = 10f;

        public ComputeShader compute;
        public Shader depthShader;

        public enum Stream { Color, Depth }
        /// Raw image bytes, the stream they belong to and the timestamp they were taken at.
        public event Action<SensorCamera, Stream, long, NativeArray<byte>> FrameReady;

        class Face
        {
            public Camera Cam;
            public RenderTexture Color, Depth;
            public Quaternion FromOptical;            // optical axes -> this face's optical axes
            public float L, R, B, T;                  // frustum edges at unit distance
        }

        readonly List<Face> faces = new();
        GraphicsBuffer lensMap, colorOut, depthOut;
        int kColor, kDepth;
        Material depthMaterial;

        public int ColorBytes => intrinsics.width * intrinsics.height * 3;
        public int DepthBytes => intrinsics.width * intrinsics.height * 2;

        void OnEnable()
        {
            var yaws = intrinsics.model == LensModel.Equidistant ? new[] { -45f, 45f } : new[] { 0f };
            foreach (var yaw in yaws) faces.Add(new Face { FromOptical = Quaternion.Inverse(Quaternion.AngleAxis(yaw, Vector3.up)) });

            // Optical "yaw right" is +x; a rotation about y works out the same in both
            // handednesses here because optical y points down.
            var map = BuildLensMap();
            for (int i = 0; i < faces.Count; i++) CreateFaceCamera(faces[i], yaws[i]);

            lensMap = new GraphicsBuffer(GraphicsBuffer.Target.Structured, map.Length, 16);
            lensMap.SetData(map);
            colorOut = new GraphicsBuffer(GraphicsBuffer.Target.Raw, ColorBytes / 4, 4);
            kColor = compute.FindKernel("PackColor");
            kDepth = compute.FindKernel("PackDepth");
            if (depth) depthOut = new GraphicsBuffer(GraphicsBuffer.Target.Raw, DepthBytes / 4, 4);
        }

        void OnDisable()
        {
            AsyncGPUReadback.WaitAllRequests();
            foreach (var f in faces)
            {
                if (f.Cam != null) Destroy(f.Cam.gameObject);
                if (f.Color != null) f.Color.Release();
                if (f.Depth != null) f.Depth.Release();
            }
            faces.Clear();
            lensMap?.Release();
            colorOut?.Release();
            depthOut?.Release();
            depthOut = null;
        }

        /// Takes the picture. `wait` blocks until the bytes are back from the GPU.
        public void Capture(long stampNs, int frame, bool wait)
        {
            foreach (var f in faces) f.Cam.Render();

            compute.SetInt("_Width", intrinsics.width);
            compute.SetInt("_Height", intrinsics.height);
            compute.SetInt("_Seed", unchecked(seed * 73856093 ^ frame * 19349663));

            compute.SetFloat("_ReadNoise", readNoise);
            compute.SetFloat("_ShotNoise", shotNoise);
            compute.SetFloat("_Vignette", vignette);
            compute.SetTexture(kColor, "_Face0", faces[0].Color);
            compute.SetTexture(kColor, "_Face1", faces[^1].Color);
            compute.SetBuffer(kColor, "_LensMap", lensMap);
            compute.SetBuffer(kColor, "_Out", colorOut);
            compute.Dispatch(kColor, intrinsics.width / 64, intrinsics.height / 8, 1);
            var color = AsyncGPUReadback.Request(colorOut, r => Deliver(r, Stream.Color, stampNs));

            AsyncGPUReadbackRequest depthReq = default;
            if (depth)
            {
                compute.SetFloat("_StereoFB", depthFocalTimesBaseline);
                compute.SetFloat("_DisparityNoise", disparityNoise);
                compute.SetFloat("_MinDepth", minDepth);
                compute.SetFloat("_MaxDepth", maxDepth);
                compute.SetVector("_DepthSize", new Vector2(faces[0].Depth.width, faces[0].Depth.height));
                compute.SetTexture(kDepth, "_Depth", faces[0].Depth);
                compute.SetBuffer(kDepth, "_LensMap", lensMap);
                compute.SetBuffer(kDepth, "_Out", depthOut);
                compute.Dispatch(kDepth, intrinsics.width / 32, intrinsics.height / 8, 1);
                depthReq = AsyncGPUReadback.Request(depthOut, r => Deliver(r, Stream.Depth, stampNs));
            }

            if (!wait) return;
            color.WaitForCompletion();
            if (depth) depthReq.WaitForCompletion();
        }

        void Deliver(AsyncGPUReadbackRequest r, Stream stream, long stampNs)
        {
            if (this == null || !isActiveAndEnabled) return;
            if (r.hasError) { Debug.LogWarning($"[RoboticsShowcase] {cameraName}: GPU readback failed, frame lost"); return; }
            FrameReady?.Invoke(this, stream, stampNs, r.GetData<byte>());
        }

        // ------------------------------------------------------------------ the lens

        /// For every output pixel: which face sees that ray, and where in it. Also sizes each
        /// face's frustum to cover exactly the rays that land on it.
        Vector4[] BuildLensMap()
        {
            int w = intrinsics.width, h = intrinsics.height;
            var tan = new Vector4[w * h];
            foreach (var f in faces) { f.L = f.B = float.MaxValue; f.R = f.T = float.MinValue; }

            for (int v = 0; v < h; v++)
            for (int u = 0; u < w; u++)
            {
                if (!intrinsics.PixelToRay(u, v, out var ray)) { tan[v * w + u] = new Vector4(0, 0, -1, 0); continue; }
                int face = faces.Count == 1 || ray.x < 0 ? 0 : 1;
                var p = faces[face].FromOptical * ray;
                var t = new Vector2(p.x / p.z, -p.y / p.z);      // y up from here on, as Unity likes it
                var f = faces[face];
                f.L = Mathf.Min(f.L, t.x); f.R = Mathf.Max(f.R, t.x);
                f.B = Mathf.Min(f.B, t.y); f.T = Mathf.Max(f.T, t.y);
                tan[v * w + u] = new Vector4(t.x, t.y, face, 0);
            }

            foreach (var f in faces)
            {
                // A little slack so filtering never reads past the edge.
                const float slack = 0.01f;
                f.L -= slack; f.B -= slack; f.R += slack; f.T += slack;
            }

            for (int i = 0; i < tan.Length; i++)
            {
                if (tan[i].z < 0) continue;
                var f = faces[(int)tan[i].z];
                // Towards its edges a flat view spends more pixels per degree than a fisheye
                // does: read from a smaller mip there, or fine detail turns into shimmer.
                float stretch = faces.Count == 1 ? 1f : Mathf.Sqrt(Mathf.Pow(1 + tan[i].x * tan[i].x + tan[i].y * tan[i].y, 1.5f));
                tan[i] = new Vector4((tan[i].x - f.L) / (f.R - f.L), (tan[i].y - f.B) / (f.T - f.B), tan[i].z, Mathf.Log(stretch, 2f));
            }
            return tan;
        }

        void CreateFaceCamera(Face f, float yaw)
        {
            var go = new GameObject($"{cameraName}_view") { hideFlags = HideFlags.DontSave };
            go.transform.SetParent(transform, false);
            // This transform is a ROS optical frame written in Unity's axes: image right is
            // its z, image up is its x, and straight ahead is its y.
            go.transform.localRotation = Quaternion.LookRotation(Vector3.up, Vector3.right) * Quaternion.AngleAxis(yaw, Vector3.up);

            var cam = f.Cam = go.AddComponent<Camera>();
            cam.cullingMask = ~blindTo;
            cam.enabled = false;   // rendered on demand, never by itself
            cam.nearClipPlane = 0.02f;
            cam.farClipPlane = 100f;
            float n = cam.nearClipPlane;
            int rw = Mathf.CeilToInt((f.R - f.L) * (float)intrinsics.fx), rh = Mathf.CeilToInt((f.T - f.B) * (float)intrinsics.fy);
            f.Color = new RenderTexture(rw, rh, 24, RenderTextureFormat.ARGB32, RenderTextureReadWrite.sRGB)
            {
                useMipMap = faces.Count > 1, autoGenerateMips = true, filterMode = FilterMode.Trilinear, name = $"{cameraName}_color",
            };
            cam.targetTexture = f.Color;
            cam.aspect = (float)rw / rh;
            cam.fieldOfView = 2 * Mathf.Atan((f.T - f.B) / 2) * Mathf.Rad2Deg;
            cam.projectionMatrix = Matrix4x4.Frustum(f.L * n, f.R * n, f.B * n, f.T * n, n, cam.farClipPlane);

            var hd = go.AddComponent<HDAdditionalCameraData>();
            hd.antialiasing = HDAdditionalCameraData.AntialiasingMode.None;
            hd.customRenderingSettings = true;
            // Anything that blends earlier frames into this one, or that depends on where a
            // pixel sits on screen, would smear motion and show the stitch. Off it goes.
            foreach (var field in new[]
            {
                FrameSettingsField.Antialiasing, FrameSettingsField.MotionBlur, FrameSettingsField.MotionVectors,
                FrameSettingsField.ObjectMotionVectors, FrameSettingsField.SSAO, FrameSettingsField.SSR, FrameSettingsField.SSGI,
                FrameSettingsField.ContactShadows, FrameSettingsField.Volumetrics, FrameSettingsField.ReprojectionForVolumetrics,
                FrameSettingsField.DepthOfField, FrameSettingsField.Bloom, FrameSettingsField.LensFlareDataDriven,
                FrameSettingsField.LensDistortion, FrameSettingsField.ChromaticAberration, FrameSettingsField.Vignette,
                FrameSettingsField.FilmGrain,
            })
            {
                hd.renderingPathCustomFrameSettingsOverrideMask.mask[(uint)field] = true;
                hd.renderingPathCustomFrameSettings.SetEnabled(field, false);
            }

            if (!depth) return;
            f.Depth = new RenderTexture(rw, rh, 0, RenderTextureFormat.RFloat) { filterMode = FilterMode.Point, name = $"{cameraName}_depth" };
            if (depthMaterial == null) depthMaterial = new Material(depthShader);
            var volume = go.AddComponent<CustomPassVolume>();
            volume.injectionPoint = CustomPassInjectionPoint.BeforePostProcess;
            volume.targetCamera = cam;
            var pass = (DepthGrabPass)volume.AddPassOfType<DepthGrabPass>();
            pass.target = f.Depth;
            pass.material = depthMaterial;
            pass.targetColorBuffer = CustomPass.TargetBuffer.None;
            pass.targetDepthBuffer = CustomPass.TargetBuffer.None;
        }
    }
}
