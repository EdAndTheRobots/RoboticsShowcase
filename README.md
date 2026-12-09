# Robotics Showcase

A humanoid-robotics digital twin built in the open: a Unity 6.6 HDRP simulation
driven by ROS 2, documented as a series of step-by-step tutorials.

| Folder | What lives there |
| --- | --- |
| `RoboticsSim/` | Unity 6.6 (6000.6.12f1) HDRP project |
| `docs/tutorials/` | Images and notes for each tutorial |
| `tools/robots/` | Scripts that fetch robot descriptions (URDF + meshes) |
| `ros2/` | ROS 2 Jazzy in Docker: Unity's TCP endpoint plus our own ROS 2 packages |

## Tutorials

1. **A physics-ready HDRP arena** — create the project from the command line, tune
   PhysX for articulated robots, and generate a walled test room from code.
2. **Bringing the robot home** — expand Reachy 2's xacro in a ROS 2 container and turn the
   URDF into Unity articulation bodies with a small, robot-agnostic importer.
3. **Pulling the strings with ROS 2** — ROS 2 Jazzy in Docker, bridged to Unity over TCP,
   so the arrow keys raise and lower both arms through real ROS 2 topics.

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

## Import Reachy 2

```bash
tools/robots/fetch_reachy2.sh            # URDF + meshes from Pollen Robotics (needs Docker)
$UNITY -batchmode -projectPath RoboticsSim \
  -executeMethod RoboticsShowcase.Editor.Reachy2Setup.ImportFromCommandLine \
  -captureDir "$PWD/docs/tutorials/02-importing-reachy2/images" -quit
```

Reachy 2's description files are Apache-2.0, © Pollen Robotics; see
`RoboticsSim/Assets/RoboticsShowcase/Robots/Reachy2/README.md`.

## Drive the arms through ROS 2

```bash
docker compose -f ros2/compose.yaml up -d --build   # ROS 2 Jazzy + Unity TCP endpoint on localhost:10000
```

Open `SimArena`, press Play, and hold the Up or Down arrow. Unity publishes `/joy`, the
`arm_lift` node in the container answers on `/reachy/joint_commands`, and Unity reports
back on `/reachy/joint_states`. The same loop runs headless as a Play mode test:

```bash
$UNITY -batchmode -projectPath RoboticsSim -runTests -testPlatform PlayMode \
  -captureDir "$PWD/docs/tutorials/03-ros2-docker/images"
```
