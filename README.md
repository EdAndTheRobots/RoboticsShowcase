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
4. **Through the robot's eyes**: Reachy 2's real cameras, simulated down to the lens and
   published raw over ROS 2, with a Python entry point for ML and repeatable recordings.
5. **A window into the robot's mind**: watch the cameras live in Foxglove, replay
   recordings, and see what the Python code makes of each picture.
6. **Reaching out**: turn the camera's red pixels into a 3D position in the robot's own
   frame, solve the arm's inverse kinematics in plain numpy, and put Reachy 2's open hand
   around the red cube.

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

## See through Reachy 2's cameras

The container from the last section also carries the cameras: two 960x720 fisheyes in the
head and a 1280x720 colour and depth camera in the torso, uncompressed, on the real robot's
topic names. With `SimArena` playing:

```bash
docker exec -it ros2 /entrypoint.sh ros2 run reachy_vision live
```

Give it your own code with `--ros-args -p consumer:=my_module:MyClass`; see
`ros2/src/reachy_vision/reachy_vision/consumers.py`. To record, and to play a recording to
the same code later (raw video is up to 260 MB a second):

```bash
ros2/record.sh my_run
docker exec ros2 /entrypoint.sh ros2 run reachy_vision check_bag /recordings/my_run
docker exec ros2 /entrypoint.sh ros2 run reachy_vision replay /recordings/my_run reachy_vision.consumers:RedCube
```

## Watch it in Foxglove

The container also runs `foxglove_bridge`, reachable from this computer only. In
[Foxglove](https://app.foxglove.dev) (Chrome or the desktop app, free account), open a
connection to `ws://localhost:8765` and import the layout `ros2/foxglove/reachy_cameras.json`.

`/view/left`, `/view/right`, `/view/color` and `/view/depth` are small JPEGs at up to 10 fps,
made only while somebody is watching. `/view/debug` is whatever your own code draws:

```bash
docker exec -it ros2 /entrypoint.sh ros2 run reachy_vision live --ros-args -p consumer:=reachy_vision.consumers:RedCube
ros2/play.sh my_run       # the same, from a recording instead of Unity
```

## Reach for the red cube

The red cube sits on a side table within the right hand's reach. Rebuild the container once
(`docker compose -f ros2/compose.yaml up -d --build`), press Play, then:

```bash
docker exec -it ros2 /entrypoint.sh ros2 launch reachy_arm reach.launch.py
```

The torso camera finds the cube (`/vision/red_cube`), TF turns that into the robot's frame,
and the `reach` node solves the arm's inverse kinematics and moves the hand in, gripper open.
`/reach/status` says what it is doing. To back the arm out again:

```bash
docker exec ros2 /entrypoint.sh ros2 topic pub --once /reach/home std_msgs/msg/Empty "{}"
```

Once it is home, drag the cube somewhere else in the Scene view and the arm reaches for it again
(or says why it cannot). The headless
version marks itself against Unity's ground truth:

```bash
$UNITY -batchmode -projectPath RoboticsSim -runTests -testPlatform PlayMode \
  -testFilter ReachTest -captureDir "$PWD/docs/tutorials/06-reaching/images"
```

## Evaluate in lockstep

Live runs skip frames when the computer can't keep up. For evaluation, record in lockstep:
Unity waits for every frame to be sent, so none is lost and a run can be repeated. Start
`record.sh` first, then run this without `-nographics`, with the editor closed:

```bash
$UNITY -batchmode -projectPath RoboticsSim -runTests -testPlatform PlayMode \
  -testFilter CameraStreamTest -lockstep -noEcho -streamSeconds 8
```
