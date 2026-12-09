using UnityEditor;

namespace RoboticsShowcase.Editor.Urdf
{
    /// Robot meshes are often exported from Blender with the default scene's
    /// Light and Camera still inside the file. Unity imports those as real
    /// lights (Reachy 2's Collada files carry 1000-unit point lights), which
    /// blows the whole scene out to white. Meshes under Robots/ never need
    /// lights or cameras, so they are switched off at import time.
    class RobotMeshPostprocessor : AssetPostprocessor
    {
        const string RobotsFolder = "Assets/RoboticsShowcase/Robots/";

        void OnPreprocessModel()
        {
            if (!assetPath.StartsWith(RobotsFolder)) return;
            var importer = (ModelImporter)assetImporter;
            importer.importLights = false;
            importer.importCameras = false;
        }
    }
}
