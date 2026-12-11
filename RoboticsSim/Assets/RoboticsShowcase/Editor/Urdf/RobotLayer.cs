using UnityEditor;
using UnityEngine;

namespace RoboticsShowcase.Editor.Urdf
{
    /// <summary>
    /// A "Robot" physics layer whose members ignore each other but still collide with
    /// everything else. Both the layer name and the collision matrix live in
    /// ProjectSettings, so the change shows up in git like any other setting.
    /// </summary>
    public static class RobotLayer
    {
        public static int Ensure()
        {
            int layer = Find(UrdfImportOptions.RobotLayerName);
            Physics.IgnoreLayerCollision(layer, layer, true);
            AssetDatabase.SaveAssets();
            return layer;
        }

        /// The layer with this name, added to the project if it isn't there yet.
        public static int Find(string name)
        {
            int layer = LayerMask.NameToLayer(name);
            if (layer < 0)
            {
                var tags = new SerializedObject(AssetDatabase.LoadAllAssetsAtPath("ProjectSettings/TagManager.asset")[0]);
                var layers = tags.FindProperty("layers");
                for (int i = 8; i < 32 && layer < 0; i++)      // 0-7 are Unity's built-in layers
                    if (string.IsNullOrEmpty(layers.GetArrayElementAtIndex(i).stringValue))
                    {
                        layers.GetArrayElementAtIndex(i).stringValue = name;
                        layer = i;
                    }
                tags.ApplyModifiedPropertiesWithoutUndo();
            }
            return layer;
        }
    }
}
