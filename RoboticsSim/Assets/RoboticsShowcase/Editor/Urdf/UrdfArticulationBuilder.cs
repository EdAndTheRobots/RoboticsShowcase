using System.Collections.Generic;
using System.IO;
using System.Linq;
using RoboticsShowcase.Robots;
using UnityEditor;
using UnityEngine;

namespace RoboticsShowcase.Editor.Urdf
{
    /// <summary>Settings that are about the simulation, not the robot's geometry.</summary>
    public class UrdfImportOptions
    {
        public float Stiffness = 5000f;        // drive spring, N·m/rad or N/m
        public float Damping = 200f;           // drive damper
        public float DefaultForceLimit = 500f; // used when the URDF effort is 0 or missing
        public bool ImmovableBase;             // pin the root link to the world
        public bool SelfCollision;             // let the robot's links collide with each other
        public const string RobotLayerName = "Robot";
        public float MinMass = 0.02f;          // kg; tiny or missing masses destabilise the solver
        public float MinInertia = 1e-5f;       // kg·m²
        /// Starting positions by URDF joint name (radians or metres). Mimic joints
        /// follow their leader automatically, including the URDF offset.
        public Dictionary<string, float> InitialPositions = new();
        /// Links whose collision shapes are skipped, e.g. struts of a closed-loop
        /// mechanism that a tree of articulation bodies can only approximate.
        public HashSet<string> NoCollisionLinks = new();
        /// Rotation applied to every imported mesh so its axes match the URDF link frame.
        public Quaternion MeshCorrection = Quaternion.identity;
    }

    /// <summary>
    /// Builds a prefab of ArticulationBodies from a URDF. Robot-agnostic: everything
    /// specific to one robot lives in its own setup script (see Reachy2Setup).
    ///
    /// The key move is collapsing fixed joints. URDFs are full of fixed "frame" links
    /// (camera mounts, dummy links, wheel frames). Each one becomes a plain child
    /// Transform, and its mass and colliders are folded into the nearest moving
    /// ancestor, so only links that can actually move become ArticulationBodies.
    /// </summary>
    public static class UrdfArticulationBuilder
    {
        struct Pose
        {
            public Vector3 Position;
            public Quaternion Rotation;
            public static Pose Identity => new() { Position = Vector3.zero, Rotation = Quaternion.identity };
            public Pose Then(Pose local) => new()
            {
                Position = Position + Rotation * local.Position,
                Rotation = Rotation * local.Rotation,
            };
            public Pose Inverse()
            {
                var inv = Quaternion.Inverse(Rotation);
                return new Pose { Position = inv * -Position, Rotation = inv };
            }
        }

        public class Report
        {
            public int Links, Bodies, MovableJoints, MimicJoints;
            public float TotalMass;
            public override string ToString() =>
                $"{Links} links -> {Bodies} articulation bodies, {MovableJoints} movable joints ({MimicJoints} mimic), {TotalMass:F1} kg";
        }

        public static GameObject Build(string urdfAssetPath, UrdfImportOptions options, out Report report)
        {
            var model = UrdfModel.Load(Path.GetFullPath(urdfAssetPath));
            var ctx = new Context(model, options, Path.GetDirectoryName(urdfAssetPath).Replace('\\', '/'));
            var root = ctx.Build();
            report = ctx.Report;
            return root;
        }

        static Pose ToUnity(UrdfModel.Pose p) => new()
        {
            Position = RosFrames.ToUnity(p.Xyz),
            Rotation = RosFrames.ToUnity(RosFrames.RosFromRpy(p.Rpy)),
        };

        class Context
        {
            readonly UrdfModel model;
            readonly UrdfImportOptions opt;
            readonly string assetDir;
            readonly Dictionary<string, Pose> poseInRobot = new();      // link frame relative to the robot root
            readonly Dictionary<string, string> owner = new();          // link -> link that carries its body
            readonly Dictionary<string, GameObject> linkObjects = new();
            readonly Dictionary<string, Material> colorMaterials = new();
            public readonly Report Report = new();

            public Context(UrdfModel model, UrdfImportOptions opt, string assetDir)
            {
                this.model = model;
                this.opt = opt;
                this.assetDir = assetDir;
            }

            public GameObject Build()
            {
                Walk(model.RootLink, Pose.Identity, model.RootLink);

                var robotGo = new GameObject(model.Name);
                robotGo.AddComponent<Robot>();

                CreateLink(model.RootLink, robotGo.transform);
                foreach (var body in linkObjects.Where(kv => owner[kv.Key] == kv.Key))
                    SetupBody(body.Key, body.Value);
                ApplyInitialPositions();

                // URDF collision shapes overlap wherever two links meet, and PhysX would
                // spend the first frame violently pushing them apart. Robots live on a
                // layer that doesn't collide with itself (Physics.IgnoreCollision doesn't
                // reach articulation links, and isn't saved anyway).
                if (!opt.SelfCollision)
                {
                    int layer = RobotLayer.Ensure();
                    foreach (var t in robotGo.GetComponentsInChildren<Transform>(true)) t.gameObject.layer = layer;
                }

                Report.Links = model.Links.Count;
                return robotGo;
            }

            // Pass 1: where is every link, and which body does it belong to?
            void Walk(string link, Pose pose, string ownerLink)
            {
                poseInRobot[link] = pose;
                owner[link] = ownerLink;
                foreach (var j in model.ChildJointsOf(link))
                    Walk(j.Child, pose.Then(ToUnity(j.Origin)), j.IsMovable ? j.Child : ownerLink);
            }

            // Pass 2: GameObjects. Bodies hang directly under their parent body, frames
            // under their parent link, so PhysX only ever sees body-to-body joints.
            void CreateLink(string link, Transform parent)
            {
                var go = new GameObject(link);
                linkObjects[link] = go;
                go.transform.SetParent(parent, false);
                var parentLink = model.ParentJointOf(link)?.Parent;
                var local = parentLink == null ? Pose.Identity : poseInRobot[parentLink].Inverse().Then(poseInRobot[link]);
                if (owner[link] == link && parentLink != null)
                {
                    // Re-parent onto the owning body of the parent link.
                    var parentBody = linkObjects[owner[parentLink]];
                    go.transform.SetParent(parentBody.transform, false);
                    local = poseInRobot[owner[parentLink]].Inverse().Then(poseInRobot[link]);
                }
                go.transform.localPosition = local.Position;
                go.transform.localRotation = local.Rotation;

                var data = model.Links[link];
                if (data.Visuals.Count > 0)
                {
                    var visuals = Child(go.transform, "Visuals");
                    foreach (var v in data.Visuals) AddVisual(v, visuals);
                }
                if (data.Collisions.Count > 0 && !opt.NoCollisionLinks.Contains(link))
                {
                    var collisions = Child(go.transform, "Collisions");
                    foreach (var c in data.Collisions) AddCollision(c, collisions);
                }

                foreach (var j in model.ChildJointsOf(link))
                    CreateLink(j.Child, go.transform);
            }

            // ------------------------------------------------------------------ bodies and joints

            void SetupBody(string link, GameObject go)
            {
                var body = go.AddComponent<ArticulationBody>();
                Report.Bodies++;
                SetMassProperties(link, body);
                body.linearDamping = 0.05f;
                body.angularDamping = 0.05f;

                var joint = model.ParentJointOf(link);
                if (joint == null)
                {
                    body.immovable = opt.ImmovableBase;
                    return;
                }

                Report.MovableJoints++;
                var unityAxis = RosFrames.ToUnity(joint.Axis);
                bool revolute = joint.Type is "revolute" or "continuous";
                // ROS rotations are right-handed, Unity's left-handed: flipping the axis
                // keeps a positive joint angle meaning the same physical motion.
                if (revolute) unityAxis = -unityAxis;
                body.anchorPosition = Vector3.zero;
                body.anchorRotation = Quaternion.FromToRotation(Vector3.right, unityAxis);
                body.matchAnchors = true;
                body.jointFriction = joint.Friction;

                float scale = revolute ? Mathf.Rad2Deg : 1f;   // Unity drives revolute joints in degrees
                var drive = new ArticulationDrive
                {
                    driveType = ArticulationDriveType.Force,
                    // Targets and limits are in degrees, but stiffness and damping are
                    // handed to PhysX as-is: per radian.
                    stiffness = opt.Stiffness,
                    damping = Mathf.Max(opt.Damping, joint.Damping),
                    forceLimit = joint.Effort > 0 ? joint.Effort : opt.DefaultForceLimit,
                };

                if (revolute)
                {
                    body.jointType = ArticulationJointType.RevoluteJoint;
                    body.twistLock = joint.Type == "continuous" || !joint.HasLimits
                        ? ArticulationDofLock.FreeMotion
                        : ArticulationDofLock.LimitedMotion;
                }
                else if (joint.Type == "prismatic")
                {
                    body.jointType = ArticulationJointType.PrismaticJoint;
                    body.linearLockX = ArticulationDofLock.LimitedMotion;
                    body.linearLockY = ArticulationDofLock.LockedMotion;
                    body.linearLockZ = ArticulationDofLock.LockedMotion;
                }
                drive.lowerLimit = joint.Lower * scale;
                drive.upperLimit = joint.Upper * scale;
                drive.target = 0f;   // set properly by ApplyInitialPositions
                body.xDrive = drive;

                var info = go.AddComponent<RobotJoint>();
                info.jointName = joint.Name;
                info.urdfType = joint.Type;
                if (!string.IsNullOrEmpty(joint.Mimic))
                {
                    Report.MimicJoints++;
                    info.mimicJoint = joint.Mimic;
                    info.mimicMultiplier = joint.MimicMultiplier;
                    info.mimicOffset = joint.MimicOffset;
                }
            }

            /// A URDF's zero pose isn't always a sensible pose. Reachy 2's torso
            /// struts, for example, are mimic joints whose offsets only line up with
            /// the base once applied. This pins each joint's anchors at the zero pose,
            /// then turns or slides the link to its starting position and points the
            /// drive at it.
            void ApplyInitialPositions()
            {
                float Initial(UrdfModel.Joint j) =>
                    !string.IsNullOrEmpty(j.Mimic) && model.Joints.FirstOrDefault(l => l.Name == j.Mimic) is { } leader
                        ? Initial(leader) * j.MimicMultiplier + j.MimicOffset
                        : opt.InitialPositions.TryGetValue(j.Name, out var v) ? v : 0f;

                foreach (var info in linkObjects.Values.Select(go => go.GetComponent<RobotJoint>()).Where(i => i != null))
                {
                    var body = info.Body;
                    var t = body.transform;
                    var joint = model.Joints.First(j => j.Name == info.jointName);
                    bool revolute = body.jointType == ArticulationJointType.RevoluteJoint;
                    var drive = body.xDrive;
                    float scale = revolute ? Mathf.Rad2Deg : 1f;
                    float value = Mathf.Clamp(Initial(joint) * scale, drive.lowerLimit, drive.upperLimit);

                    // Freeze the parent anchor where the zero pose put it...
                    body.matchAnchors = false;
                    body.parentAnchorPosition = t.localPosition;
                    body.parentAnchorRotation = t.localRotation * body.anchorRotation;

                    // ...then move the link along its joint.
                    var axis = body.anchorRotation * Vector3.right;   // joint axis in the link's own frame
                    if (revolute) t.localRotation *= Quaternion.AngleAxis(value, axis);
                    else t.localPosition += t.localRotation * (axis * value);

                    drive.target = value;
                    body.xDrive = drive;
                }
            }

            /// Folds the inertials of every link this body owns into one mass, centre of
            /// mass and principal inertia, all in the body's own (Unity) frame.
            void SetMassProperties(string bodyLink, ArticulationBody body)
            {
                var bodyFromRobot = poseInRobot[bodyLink].Inverse();
                var parts = new List<(float m, Vector3 com, Matrix3 inertia)>();
                foreach (var link in owner.Where(kv => kv.Value == bodyLink).Select(kv => kv.Key))
                {
                    var inertial = model.Links[link].Inertial;
                    if (inertial == null || inertial.Mass <= 0) continue;
                    var frame = bodyFromRobot.Then(poseInRobot[link]).Then(ToUnity(inertial.Origin));
                    var ros = new Matrix3(
                        inertial.Ixx, inertial.Ixy, inertial.Ixz,
                        inertial.Ixy, inertial.Iyy, inertial.Iyz,
                        inertial.Ixz, inertial.Iyz, inertial.Izz);
                    var inBody = Matrix3.Rotation(frame.Rotation) * Matrix3.RosToUnity(ros) * Matrix3.Rotation(frame.Rotation).Transposed;
                    parts.Add((inertial.Mass, frame.Position, inBody));
                }

                float mass = parts.Sum(p => p.m);
                Vector3 com = mass > 0 ? parts.Aggregate(Vector3.zero, (acc, p) => acc + p.m * p.com) / mass : Vector3.zero;
                var total = Matrix3.Zero;
                foreach (var p in parts)
                    total += p.inertia + Matrix3.ParallelAxis(p.m, p.com - com);

                body.mass = Mathf.Max(mass, opt.MinMass);
                Report.TotalMass += body.mass;
                body.automaticCenterOfMass = false;
                body.centerOfMass = com;
                body.automaticInertiaTensor = false;
                total.EigenDecompose(out var moments, out var rotation);
                body.inertiaTensor = Vector3.Max(moments, Vector3.one * opt.MinInertia);
                body.inertiaTensorRotation = rotation;
            }

            // ------------------------------------------------------------------ geometry

            void AddVisual(UrdfModel.Geometry g, Transform parent)
            {
                var go = PlaceGeometry(g, parent, "visual");
                if (g.Type == UrdfModel.GeometryType.Mesh)
                {
                    InstantiateMesh(g, go.transform, keepRenderers: true);
                    return;
                }
                var prim = GameObject.CreatePrimitive(g.Type switch
                {
                    UrdfModel.GeometryType.Box => PrimitiveType.Cube,
                    UrdfModel.GeometryType.Sphere => PrimitiveType.Sphere,
                    _ => PrimitiveType.Cylinder,
                });
                Object.DestroyImmediate(prim.GetComponent<Collider>());
                prim.transform.SetParent(go.transform, false);
                prim.transform.localScale = PrimitiveScale(g);
                prim.GetComponent<MeshRenderer>().sharedMaterial = ColorMaterial(g.Color ?? new Color(0.6f, 0.6f, 0.62f));
            }

            void AddCollision(UrdfModel.Geometry g, Transform parent)
            {
                var go = PlaceGeometry(g, parent, "collision");
                switch (g.Type)
                {
                    case UrdfModel.GeometryType.Box:
                        go.AddComponent<BoxCollider>().size = Abs(RosFrames.ToUnity(g.Size));
                        break;
                    case UrdfModel.GeometryType.Sphere:
                        go.AddComponent<SphereCollider>().radius = g.Radius;
                        break;
                    case UrdfModel.GeometryType.Cylinder:
                        // PhysX has no cylinder shape; a 24-sided convex prism is close enough
                        // for wheels to roll and bars to rest.
                        var mc = go.AddComponent<MeshCollider>();
                        mc.sharedMesh = CylinderMesh(g.Radius, g.Length);
                        mc.convex = true;
                        break;
                    case UrdfModel.GeometryType.Mesh:
                        InstantiateMesh(g, go.transform, keepRenderers: false);
                        break;
                }
            }

            GameObject PlaceGeometry(UrdfModel.Geometry g, Transform parent, string kind)
            {
                var name = g.Type == UrdfModel.GeometryType.Mesh
                    ? Path.GetFileNameWithoutExtension(g.MeshUri)
                    : $"{kind}_{g.Type.ToString().ToLowerInvariant()}";
                var go = new GameObject(name);
                go.transform.SetParent(parent, false);
                var pose = ToUnity(g.Origin);
                go.transform.localPosition = pose.Position;
                go.transform.localRotation = pose.Rotation;
                return go;
            }

            void InstantiateMesh(UrdfModel.Geometry g, Transform parent, bool keepRenderers)
            {
                var path = ResolveMesh(g.MeshUri);
                var asset = AssetDatabase.LoadAssetAtPath<GameObject>(path);
                if (asset == null)
                {
                    Debug.LogWarning($"[URDF] Mesh not found: {g.MeshUri} (looked for {path})");
                    return;
                }
                var instance = (GameObject)PrefabUtility.InstantiatePrefab(asset, parent);
                instance.transform.localRotation = opt.MeshCorrection * instance.transform.localRotation;
                instance.transform.localScale = Vector3.Scale(instance.transform.localScale, Abs(RosFrames.ToUnity(g.MeshScale)));
                if (instance.GetComponentInChildren<Light>(true) != null || instance.GetComponentInChildren<Camera>(true) != null)
                    Debug.LogWarning($"[URDF] {path} contains a light or camera; RobotMeshPostprocessor should have stripped it on import.");
                if (keepRenderers) return;

                // Collision meshes become convex MeshColliders and lose their renderers.
                PrefabUtility.UnpackPrefabInstance(instance, PrefabUnpackMode.Completely, InteractionMode.AutomatedAction);
                foreach (var mf in instance.GetComponentsInChildren<MeshFilter>())
                {
                    var mc = mf.gameObject.AddComponent<MeshCollider>();
                    mc.sharedMesh = mf.sharedMesh;
                    mc.convex = true;
                    Object.DestroyImmediate(mf.GetComponent<MeshRenderer>());
                    Object.DestroyImmediate(mf);
                }
            }

            /// package://pkg/path resolves to &lt;urdf folder&gt;/pkg/path, the layout the
            /// fetch script produces.
            string ResolveMesh(string uri)
            {
                var rel = uri;
                if (rel.StartsWith("package://")) rel = rel.Substring("package://".Length);
                else if (rel.StartsWith("file://"))
                {
                    rel = rel.Substring("file://".Length);
                    int share = rel.LastIndexOf("/share/");
                    if (share >= 0) rel = rel.Substring(share + "/share/".Length);
                }
                return $"{assetDir}/{rel}";
            }

            Vector3 PrimitiveScale(UrdfModel.Geometry g) => g.Type switch
            {
                UrdfModel.GeometryType.Box => Abs(RosFrames.ToUnity(g.Size)),
                UrdfModel.GeometryType.Sphere => Vector3.one * g.Radius * 2f,
                // Unity's cylinder is 2 m tall along Y with a 0.5 m radius; URDF's runs along z (Unity y).
                _ => new Vector3(g.Radius * 2f, g.Length / 2f, g.Radius * 2f),
            };

            Material ColorMaterial(Color c)
            {
                var key = ColorUtility.ToHtmlStringRGBA(c);
                if (colorMaterials.TryGetValue(key, out var m)) return m;
                var dir = EnsureFolder(assetDir + "/Generated");
                var path = $"{dir}/Color_{key}.mat";
                m = AssetDatabase.LoadAssetAtPath<Material>(path);
                if (m == null)
                {
                    m = new Material(Shader.Find("HDRP/Lit"));
                    m.SetColor("_BaseColor", c);
                    m.SetFloat("_Smoothness", 0.4f);
                    AssetDatabase.CreateAsset(m, path);
                }
                return colorMaterials[key] = m;
            }

            Mesh CylinderMesh(float radius, float length)
            {
                var dir = EnsureFolder(assetDir + "/Generated");
                var path = $"{dir}/Cylinder_r{radius * 1000:F0}mm_l{length * 1000:F0}mm.asset";
                var existing = AssetDatabase.LoadAssetAtPath<Mesh>(path);
                if (existing != null) return existing;

                const int sides = 24;
                var verts = new List<Vector3>();
                var tris = new List<int>();
                for (int i = 0; i < sides; i++)
                {
                    float a = i * Mathf.PI * 2f / sides;
                    var p = new Vector3(Mathf.Cos(a) * radius, 0f, Mathf.Sin(a) * radius);
                    verts.Add(p + Vector3.up * length / 2f);
                    verts.Add(p - Vector3.up * length / 2f);
                }
                for (int i = 0; i < sides; i++)
                {
                    int a = i * 2, b = ((i + 1) % sides) * 2;
                    tris.AddRange(new[] { a, b, a + 1, b, b + 1, a + 1 });
                    if (i > 0 && i < sides - 1)
                    {
                        tris.AddRange(new[] { 0, b, a });
                        tris.AddRange(new[] { 1, a + 1, b + 1 });
                    }
                }
                var mesh = new Mesh { name = Path.GetFileNameWithoutExtension(path) };
                mesh.SetVertices(verts);
                mesh.SetTriangles(tris, 0);
                mesh.RecalculateNormals();
                mesh.RecalculateBounds();
                AssetDatabase.CreateAsset(mesh, path);
                return mesh;
            }

            static Transform Child(Transform parent, string name)
            {
                var t = new GameObject(name).transform;
                t.SetParent(parent, false);
                return t;
            }

            static Vector3 Abs(Vector3 v) => new(Mathf.Abs(v.x), Mathf.Abs(v.y), Mathf.Abs(v.z));
        }

        internal static string EnsureFolder(string dir)
        {
            if (AssetDatabase.IsValidFolder(dir)) return dir;
            var parent = Path.GetDirectoryName(dir).Replace('\\', '/');
            EnsureFolder(parent);
            AssetDatabase.CreateFolder(parent, Path.GetFileName(dir));
            return dir;
        }
    }
}
