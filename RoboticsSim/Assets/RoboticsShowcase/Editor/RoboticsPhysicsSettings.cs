using UnityEditor;
using UnityEngine;

namespace RoboticsShowcase.Editor
{
    /// <summary>
    /// Project-wide physics settings tuned for articulated robots
    /// (ArticulationBody chains driven by a ROS 2 controller).
    /// Run from the menu, or headless with:
    ///   Unity -batchmode -projectPath RoboticsSim -executeMethod RoboticsShowcase.Editor.RoboticsPhysicsSettings.Apply -quit
    /// </summary>
    public static class RoboticsPhysicsSettings
    {
        // 200 Hz physics. Comfortably above a typical 50–100 Hz ROS 2 control loop,
        // so each controller command is integrated over several small, stable steps.
        public const float FixedTimestep = 0.005f;

        // Cap catch-up work: at most 20 physics steps per rendered frame.
        public const float MaximumAllowedTimestep = 0.1f;

        // Long joint chains (shoulder → wrist → gripper) need more solver passes than
        // stacked boxes do. Articulations can still override this per body.
        public const int SolverIterations = 16;
        public const int SolverVelocityIterations = 4;

        [MenuItem("Robotics Showcase/Apply Robotics Physics Settings")]
        public static void Apply()
        {
            // --- Time (TimeManager.asset) ---
            // Setting Time.fixedDeltaTime from an editor script only changes the running
            // value, so write the project setting itself.
            var time = AssetDatabase.LoadAllAssetsAtPath("ProjectSettings/TimeManager.asset");
            if (time.Length > 0)
            {
                var so = new SerializedObject(time[0]);
                // Unity 6 stores the fixed timestep as a rational number (count / rate)
                // so 200 Hz is exact rather than 0.004999999.
                var count = so.FindProperty("Fixed Timestep.m_Count");
                var rate = so.FindProperty("Fixed Timestep.m_Rate.m_Numerator");
                var denom = so.FindProperty("Fixed Timestep.m_Rate.m_Denominator");
                if (count != null && rate != null && denom != null)
                    count.longValue = (long)System.Math.Round(FixedTimestep * rate.longValue / denom.longValue);
                else
                    SetFloat(so, "Fixed Timestep", FixedTimestep);
                SetFloat(so, "Maximum Allowed Timestep", MaximumAllowedTimestep);
                so.ApplyModifiedPropertiesWithoutUndo();
            }

            // --- Physics (DynamicsManager.asset) ---
            Physics.gravity = new Vector3(0f, -9.81f, 0f);
            Physics.defaultSolverIterations = SolverIterations;
            Physics.defaultSolverVelocityIterations = SolverVelocityIterations;

            // A few settings have no public setter, so edit the settings asset directly.
            var dynamics = AssetDatabase.LoadAllAssetsAtPath("ProjectSettings/DynamicsManager.asset");
            if (dynamics.Length > 0)
            {
                var so = new SerializedObject(dynamics[0]);
                SetInt(so, "m_SolverType", 1);                    // 1 = Temporal Gauss Seidel
                SetBool(so, "m_EnableEnhancedDeterminism", true); // reproducible runs for testing and learning
                so.ApplyModifiedPropertiesWithoutUndo();
            }

            AssetDatabase.SaveAssets();
            Debug.Log($"[RoboticsShowcase] Physics: TGS solver, {SolverIterations}/{SolverVelocityIterations} iterations, " +
                      $"fixed step {FixedTimestep}s ({1f / FixedTimestep:0} Hz), enhanced determinism on.");
        }

        static void SetInt(SerializedObject so, string name, int value)
        {
            var p = so.FindProperty(name);
            if (p != null) p.intValue = value;
            else Debug.LogWarning($"[RoboticsShowcase] DynamicsManager has no property {name}");
        }

        static void SetFloat(SerializedObject so, string name, float value)
        {
            var p = so.FindProperty(name);
            if (p != null) p.floatValue = value;
            else Debug.LogWarning($"[RoboticsShowcase] {so.targetObject.name} has no property {name}");
        }

        static void SetBool(SerializedObject so, string name, bool value)
        {
            var p = so.FindProperty(name);
            if (p != null) p.boolValue = value;
            else Debug.LogWarning($"[RoboticsShowcase] DynamicsManager has no property {name}");
        }
    }
}
