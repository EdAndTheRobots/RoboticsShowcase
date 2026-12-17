using System;
using System.Collections;
using System.Collections.Generic;
using System.IO;
using NUnit.Framework;
using RoboticsShowcase.Cameras;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.SceneManagement;
using UnityEngine.TestTools;

namespace RoboticsShowcase.Tests
{
    /// <summary>
    /// Are the simulated cameras telling the truth? Every check compares pixels with geometry
    /// worked out independently: physics raycasts for depth, projected positions for colour.
    /// </summary>
    public class CameraTruthTest
    {
        readonly Dictionary<string, byte[]> frames = new();
        SensorCamera left, right, torso;

        static string Key(SensorCamera c, SensorCamera.Stream s) => c.frameId + "/" + s;

        IEnumerator LoadAndCapture(bool noise)
        {
            SceneManager.LoadScene("SimArena");
            yield return null;
            yield return null;
            foreach (var c in UnityEngine.Object.FindObjectsByType<SensorCamera>())
            {
                if (c.frameId.StartsWith("left")) left = c;
                else if (c.frameId.StartsWith("right")) right = c;
                else torso = c;
                if (!noise) c.readNoise = c.shotNoise = c.disparityNoise = c.vignette = 0;
                c.FrameReady += (cam, stream, _, bytes) => frames[Key(cam, stream)] = bytes.ToArray();
            }
            var rig = UnityEngine.Object.FindAnyObjectByType<CameraRig>();
            float end = Time.realtimeSinceStartup + 30;
            while (rig.FramesFired < 15 && Time.realtimeSinceStartup < end) yield return null;
            yield return new WaitForSeconds(0.2f);
            Assert.AreEqual(4, frames.Count, "expected left, right, torso colour and torso depth");
        }

        [UnityTest]
        public IEnumerator DepthMatchesPhysics()
        {
            yield return LoadAndCapture(noise: false);
            var lens = torso.intrinsics;
            var bytes = frames[Key(torso, SensorCamera.Stream.Depth)];
            int tested = 0, close = 0;
            var errors = new List<float>();
            for (int v = 20; v < lens.height - 20; v += 10)
            for (int u = 20; u < lens.width - 20; u += 10)
            {
                lens.PixelToRay(u, v, out var ray);
                var dir = torso.transform.TransformDirection(OpticalToUnity(ray));
                if (!Physics.Raycast(torso.transform.position, dir, out var hit, 20f)) continue;
                if (hit.collider.GetComponentInParent<Robots.Robot>() != null) continue;   // its collision shapes are only approximate
                int mm = bytes[(v * lens.width + u) * 2] | bytes[(v * lens.width + u) * 2 + 1] << 8;
                if (mm == 0) continue;                                                     // an honest "don't know"
                float truth = hit.distance * ray.z;
                tested++;
                errors.Add(Mathf.Abs(mm / 1000f - truth));
                if (errors[^1] < 0.003f + 0.002f * truth) close++;
            }
            errors.Sort();
            Debug.Log($"[RoboticsShowcase] depth vs raycast: {tested} pixels, {100f * close / tested:F1}% within tolerance, median error {errors[tested / 2] * 1000:F2} mm, 95th {errors[tested * 95 / 100] * 1000:F2} mm");
            Assert.Greater(tested, 1000);
            Assert.Greater(close, tested * 0.95f);
        }

        [UnityTest]
        public IEnumerator CubesAppearWhereTheLensSaysTheyShould()
        {
            yield return LoadAndCapture(noise: false);
            int seen = 0;
            foreach (var cam in new[] { left, right, torso })
            foreach (var (name, channel) in new[] { ("Red cube", 0), ("Green cube", 1), ("Blue cube", 2) })
            {
                // The top face is unobstructed from above.
                var world = GameObject.Find(name).transform.position;
                var local = cam.transform.InverseTransformPoint(world);
                var p = cam.intrinsics.Project(UnityToOptical(local));
                int u = Mathf.RoundToInt(p.x), v = Mathf.RoundToInt(p.y);
                Debug.Log($"[RoboticsShowcase] {cam.cameraName}: {name} expected at ({u}, {v})");
                if (u < 5 || v < 5 || u > cam.intrinsics.width - 5 || v > cam.intrinsics.height - 5) continue;
                // Something else in the way (since Tutorial 6, the side table hides the blue cube
                // from the torso camera)? Then that camera can't be marked on that cube.
                var from = cam.transform.position;
                if (Physics.Raycast(from, world - from, out var hit, (world - from).magnitude) && hit.transform.name != name)
                {
                    Debug.Log($"[RoboticsShowcase] {cam.cameraName}: {name} hidden behind {hit.transform.name}");
                    continue;
                }
                var b = frames[Key(cam, SensorCamera.Stream.Color)];
                int i = (v * cam.intrinsics.width + u) * 3;
                var rgb = new[] { b[i], b[i + 1], b[i + 2] };
                seen++;
                for (int c = 0; c < 3; c++)
                    if (c != channel) Assert.Greater(rgb[channel], rgb[c] + 10, $"{cam.cameraName} {name} at ({u},{v}) is rgb({rgb[0]},{rgb[1]},{rgb[2]})");
            }
            Assert.GreaterOrEqual(seen, 6);
        }

        [UnityTest]
        public IEnumerator SavePictures()
        {
            yield return LoadAndCapture(noise: true);
            var dir = Arg("-captureDir");
            if (dir == null) yield break;
            Directory.CreateDirectory(dir);
            foreach (var cam in new[] { left, right, torso })
            {
                Save(dir, cam, SensorCamera.Stream.Color);
                if (cam.depth) Save(dir, cam, SensorCamera.Stream.Depth);
            }
            Portrait(dir);
        }

        // The robot and what it's looking at, from the side of the room.
        static void Portrait(string dir)
        {
            var view = Camera.main;
            view.transform.position = new Vector3(-2.3f, 1.7f, 2.1f);
            view.transform.LookAt(new Vector3(0, 0.75f, 0.45f));
            view.fieldOfView = 40;
            var rt = new RenderTexture(1920, 1080, 24, RenderTextureFormat.ARGB32, RenderTextureReadWrite.sRGB);
            var request = new RenderPipeline.StandardRequest { destination = rt };
            for (int i = 0; i < 24; i++) RenderPipeline.SubmitRenderRequest(view, request);
            RenderTexture.active = rt;
            var tex = new Texture2D(rt.width, rt.height, TextureFormat.RGB24, false);
            tex.ReadPixels(new Rect(0, 0, rt.width, rt.height), 0, 0);
            RenderTexture.active = null;
            File.WriteAllBytes(Path.Combine(dir, "portrait.png"), tex.EncodeToPNG());
        }

        void Save(string dir, SensorCamera cam, SensorCamera.Stream stream)
        {
            int w = cam.intrinsics.width, h = cam.intrinsics.height;
            var b = frames[Key(cam, stream)];
            var tex = new Texture2D(w, h, TextureFormat.RGB24, false);
            var px = new Color32[w * h];
            for (int y = 0; y < h; y++)
            for (int x = 0; x < w; x++)
            {
                int i = y * w + x;
                px[(h - 1 - y) * w + x] = stream == SensorCamera.Stream.Color
                    ? new Color32(b[i * 3], b[i * 3 + 1], b[i * 3 + 2], 255)
                    : DepthColor(b[i * 2] | b[i * 2 + 1] << 8);
            }
            tex.SetPixels32(px);
            File.WriteAllBytes(Path.Combine(dir, $"raw_{cam.frameId}_{stream}.png"), tex.EncodeToPNG());
        }

        static Color32 DepthColor(int mm) => mm == 0 ? new Color32(0, 0, 0, 255)
            : (Color32)Color.HSVToRGB(Mathf.Clamp01((mm - 300) / 2200f) * 0.75f, 0.85f, 1f);

        static Vector3 OpticalToUnity(Vector3 o) => new(-o.y, o.z, o.x);
        static Vector3 UnityToOptical(Vector3 u) => new(u.z, -u.x, u.y);

        static string Arg(string name)
        {
            var args = Environment.GetCommandLineArgs();
            int i = Array.IndexOf(args, name);
            return i >= 0 && i + 1 < args.Length ? args[i + 1] : null;
        }
    }
}
