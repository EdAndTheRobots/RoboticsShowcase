using System.IO;
using System.Text.RegularExpressions;
using UnityEditor;
using UnityEngine;

namespace RoboticsShowcase.Editor.Urdf
{
    /// Import rules for every mesh under Robots/.
    ///
    /// 1. No lights or cameras. Robot meshes are often exported from Blender with
    ///    the default scene's Light and Camera still inside. Reachy 2's Collada
    ///    files carry 1000-unit point lights, which blow the scene out to white.
    ///
    /// 2. Collada axes. A URDF expects a mesh in its link frame: x forward, z up.
    ///    Unity's Collada import turns a Z-up file Y-up but leaves it facing a
    ///    quarter turn away from where the URDF frame conversion expects it, so
    ///    torsos and shoulders end up rotated 90 degrees about the vertical. The
    ///    fix is the same one Unity's official URDF Importer applies.
    class RobotMeshPostprocessor : AssetPostprocessor
    {
        const string RobotsFolder = "Assets/RoboticsShowcase/Robots/";

        // Bump when the rules change so Unity re-imports the meshes.
        public override uint GetVersion() => 2;

        bool IsRobotMesh => assetPath.StartsWith(RobotsFolder);
        bool IsCollada => Path.GetExtension(assetPath).ToLowerInvariant() == ".dae";

        void OnPreprocessModel()
        {
            if (!IsRobotMesh) return;
            var importer = (ModelImporter)assetImporter;
            importer.importLights = false;
            importer.importCameras = false;
        }

        void OnPostprocessModel(GameObject root)
        {
            if (!IsRobotMesh || !IsCollada) return;
            var t = root.transform;
            // Only Z-up files are handled: that's what ROS tools export, and the
            // only case checked against real robots so far.
            if (ReadUpAxis(assetPath) != "Z_UP") return;
            t.SetPositionAndRotation(new Vector3(-t.position.z, t.position.y, -t.position.x),
                                     Quaternion.Euler(0f, 90f, 0f) * t.rotation);
        }

        static string ReadUpAxis(string assetPath)
        {
            var full = Path.Combine(Path.GetDirectoryName(Application.dataPath), assetPath);
            // The <asset> header sits at the top of the file; no need to parse it all.
            using var reader = new StreamReader(full);
            var head = new char[8192];
            int n = reader.Read(head, 0, head.Length);
            var m = Regex.Match(new string(head, 0, n), @"<up_axis>\s*(\w+)\s*</up_axis>");
            return m.Success ? m.Groups[1].Value : "Y_UP";
        }
    }
}
