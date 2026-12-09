using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Xml.Linq;
using UnityEngine;

namespace RoboticsShowcase.Editor.Urdf
{
    /// <summary>
    /// A plain, Unity-free reading of a URDF file. Values stay in ROS conventions
    /// (metres, radians, x forward / y left / z up); conversion happens in the builder.
    /// Only what a simulator needs is read: Gazebo, ros2_control and transmission
    /// tags are ignored.
    /// </summary>
    public class UrdfModel
    {
        public string Name;
        public readonly Dictionary<string, Link> Links = new();
        public readonly List<Joint> Joints = new();
        public string RootLink;

        public class Pose
        {
            public Vector3 Xyz;
            public Vector3 Rpy;
        }

        public enum GeometryType { Box, Cylinder, Sphere, Mesh }

        public class Geometry
        {
            public Pose Origin;
            public GeometryType Type;
            public Vector3 Size;          // box
            public float Radius, Length;  // cylinder, sphere
            public string MeshUri;        // package://pkg/path or file://
            public Vector3 MeshScale = Vector3.one;
            public Color? Color;          // visual only, from an inline <material>
        }

        public class Inertial
        {
            public Pose Origin;
            public float Mass;
            public float Ixx, Ixy, Ixz, Iyy, Iyz, Izz;
        }

        public class Link
        {
            public string Name;
            public Inertial Inertial;
            public readonly List<Geometry> Visuals = new();
            public readonly List<Geometry> Collisions = new();
        }

        public class Joint
        {
            public string Name, Type, Parent, Child;
            public Pose Origin;
            public Vector3 Axis = new(1, 0, 0);
            public float Lower, Upper, Effort, Velocity;
            public bool HasLimits;
            public float Damping, Friction;
            public string Mimic;
            public float MimicMultiplier = 1, MimicOffset;
            public bool IsMovable => Type != "fixed" && Type != "floating" && Type != "planar";
        }

        public Joint ParentJointOf(string link) => Joints.FirstOrDefault(j => j.Child == link);
        public IEnumerable<Joint> ChildJointsOf(string link) => Joints.Where(j => j.Parent == link);

        // ------------------------------------------------------------------ parsing

        public static UrdfModel Load(string path) => Parse(XDocument.Load(path).Root);

        public static UrdfModel Parse(XElement robot)
        {
            var model = new UrdfModel { Name = (string)robot.Attribute("name") };

            // Named materials can be declared once at the top level and referenced later.
            var namedColors = robot.Elements("material")
                .Where(m => m.Element("color") != null)
                .ToDictionary(m => (string)m.Attribute("name"), m => ParseColor(m.Element("color")));

            foreach (var l in robot.Elements("link"))
            {
                var link = new Link { Name = (string)l.Attribute("name") };
                var inertial = l.Element("inertial");
                if (inertial != null)
                {
                    var i = inertial.Element("inertia");
                    link.Inertial = new Inertial
                    {
                        Origin = ParsePose(inertial.Element("origin")),
                        Mass = F(inertial.Element("mass"), "value"),
                        Ixx = F(i, "ixx"), Ixy = F(i, "ixy"), Ixz = F(i, "ixz"),
                        Iyy = F(i, "iyy"), Iyz = F(i, "iyz"), Izz = F(i, "izz"),
                    };
                }
                foreach (var v in l.Elements("visual"))
                    if (ParseGeometry(v, namedColors) is { } g) link.Visuals.Add(g);
                foreach (var c in l.Elements("collision"))
                    if (ParseGeometry(c, namedColors) is { } g) link.Collisions.Add(g);
                model.Links[link.Name] = link;
            }

            foreach (var j in robot.Elements("joint"))
            {
                var joint = new Joint
                {
                    Name = (string)j.Attribute("name"),
                    Type = (string)j.Attribute("type"),
                    Parent = (string)j.Element("parent")?.Attribute("link"),
                    Child = (string)j.Element("child")?.Attribute("link"),
                    Origin = ParsePose(j.Element("origin")),
                };
                if (j.Element("axis") is { } axis) joint.Axis = V3((string)axis.Attribute("xyz")).normalized;
                if (j.Element("limit") is { } lim)
                {
                    joint.HasLimits = lim.Attribute("lower") != null || lim.Attribute("upper") != null;
                    joint.Lower = F(lim, "lower");
                    joint.Upper = F(lim, "upper");
                    joint.Effort = F(lim, "effort");
                    joint.Velocity = F(lim, "velocity");
                }
                if (j.Element("dynamics") is { } dyn)
                {
                    joint.Damping = F(dyn, "damping");
                    joint.Friction = F(dyn, "friction");
                }
                if (j.Element("mimic") is { } mimic)
                {
                    joint.Mimic = (string)mimic.Attribute("joint");
                    joint.MimicMultiplier = mimic.Attribute("multiplier") != null ? F(mimic, "multiplier") : 1f;
                    joint.MimicOffset = F(mimic, "offset");
                }
                model.Joints.Add(joint);
            }

            var children = new HashSet<string>(model.Joints.Select(j => j.Child));
            model.RootLink = model.Links.Keys.First(n => !children.Contains(n));
            return model;
        }

        static Geometry ParseGeometry(XElement e, Dictionary<string, Color> namedColors)
        {
            var geo = e.Element("geometry")?.Elements().FirstOrDefault();
            if (geo == null) return null;
            var g = new Geometry { Origin = ParsePose(e.Element("origin")) };
            switch (geo.Name.LocalName)
            {
                case "box": g.Type = GeometryType.Box; g.Size = V3((string)geo.Attribute("size")); break;
                case "cylinder": g.Type = GeometryType.Cylinder; g.Radius = F(geo, "radius"); g.Length = F(geo, "length"); break;
                case "sphere": g.Type = GeometryType.Sphere; g.Radius = F(geo, "radius"); break;
                case "mesh":
                    g.Type = GeometryType.Mesh;
                    g.MeshUri = (string)geo.Attribute("filename");
                    if (geo.Attribute("scale") != null) g.MeshScale = V3((string)geo.Attribute("scale"));
                    break;
                default: return null;
            }
            if (e.Element("material") is { } mat)
            {
                if (mat.Element("color") is { } c) g.Color = ParseColor(c);
                else if (namedColors.TryGetValue((string)mat.Attribute("name") ?? "", out var named)) g.Color = named;
            }
            return g;
        }

        static Pose ParsePose(XElement origin) => new()
        {
            Xyz = origin == null ? Vector3.zero : V3((string)origin.Attribute("xyz")),
            Rpy = origin == null ? Vector3.zero : V3((string)origin.Attribute("rpy")),
        };

        static Color ParseColor(XElement c)
        {
            var v = Floats((string)c.Attribute("rgba"));
            return v.Length == 4 ? new Color(v[0], v[1], v[2], v[3]) : Color.gray;
        }

        static float F(XElement e, string attr)
        {
            var a = e?.Attribute(attr);
            return a == null ? 0f : float.Parse(a.Value.Trim(), CultureInfo.InvariantCulture);
        }

        static Vector3 V3(string s)
        {
            var v = Floats(s);
            return v.Length == 3 ? new Vector3(v[0], v[1], v[2]) : Vector3.zero;
        }

        static float[] Floats(string s) => string.IsNullOrWhiteSpace(s)
            ? new float[0]
            : s.Split((char[])null, System.StringSplitOptions.RemoveEmptyEntries)
                .Select(x => float.Parse(x, CultureInfo.InvariantCulture)).ToArray();
    }
}
