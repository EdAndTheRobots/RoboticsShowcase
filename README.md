# Robotics Showcase

A humanoid-robotics digital twin built in the open: a Unity 6.6 HDRP simulation
driven by ROS 2, documented as a series of step-by-step tutorials.

| Folder | What lives there |
| --- | --- |
| `RoboticsSim/` | Unity 6.6 (6000.6.12f1) HDRP project |
| `docs/tutorials/` | Images and notes for each tutorial |

## Tutorials

1. **A physics-ready HDRP arena** — create the project from the command line, tune
   PhysX for articulated robots, and generate a walled test room from code.
2. Importing the robot *(coming next)*
3. ROS 2 in Docker: moving both arms from the keyboard *(planned)*

## Rebuild the arena from the command line

```bash
UNITY=/Applications/Unity/Hub/Editor/6000.6.12f1/Unity.app/Contents/MacOS/Unity
$UNITY -batchmode -projectPath RoboticsSim \
  -executeMethod RoboticsShowcase.Editor.RoboticsPhysicsSettings.Apply -quit
$UNITY -batchmode -projectPath RoboticsSim \
  -executeMethod RoboticsShowcase.Editor.SimArenaBuilder.BuildFromCommandLine \
  -captureDir "$PWD/docs/tutorials/01-unity-setup/images" -quit
```

Both steps are also in the editor under **Robotics Showcase** in the menu bar.
