using System;
using RoboticsShowcase.Cameras;
using RosMessageTypes.Sensor;
using Unity.Collections;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.ROSTCPConnector.MessageGeneration;
using UnityEngine;

namespace RoboticsShowcase.Ros
{
    /// <summary>
    /// Puts a SensorCamera's bytes on ROS 2 untouched: sensor_msgs/Image (rgb8, 16UC1) plus a
    /// CameraInfo with the same stamp. Topic names are the real Reachy 2's.
    /// </summary>
    [RequireComponent(typeof(SensorCamera))]
    public class CameraPublisher : MonoBehaviour
    {
        public string imageTopic = "/camera/color/image_raw";
        public string infoTopic = "/camera/color/camera_info";
        public string depthTopic = "";
        public string depthInfoTopic = "";
        [Tooltip("Where the frame_bridge node listens.")]
        public int port = 10001;
        [Tooltip("Messages that may wait for the network. An image and its CameraInfo are two.")]
        public int queueSize = 12;

        SensorCamera cam;
        CameraRig rig;
        FrameLink colorLink, depthLink;
        readonly MessageSerializer serializer = new();

        public bool Connected => colorLink is { Connected: true } && (!cam.depth || depthLink.Connected);
        public int Waiting => (colorLink?.Waiting ?? 0) + (depthLink?.Waiting ?? 0);
        public long Dropped => (colorLink?.Dropped ?? 0) + (depthLink?.Dropped ?? 0);

        void Start()
        {
            cam = GetComponent<SensorCamera>();
            string host = ROSConnection.GetOrCreateInstance().RosIPAddress;
            rig = FindAnyObjectByType<CameraRig>();
            bool lossless = rig != null && rig.lockstep;
            colorLink = new FrameLink(host, port, queueSize, lossless);
            if (cam.depth) depthLink = new FrameLink(host, port, queueSize, lossless);
            cam.FrameReady += Publish;
            if (rig == null) return;
            rig.Busy += IsBusy;
            rig.Ready += IsReady;
        }

        void OnDestroy()
        {
            if (cam != null) cam.FrameReady -= Publish;
            if (rig != null) { rig.Busy -= IsBusy; rig.Ready -= IsReady; }
            colorLink?.Dispose();
            depthLink?.Dispose();
        }

        bool IsReady() => Connected;

        // Two firings' worth still on their way out: the network isn't keeping up.
        bool IsBusy() => colorLink.Waiting > 4 || depthLink is { Waiting: > 4 };

        void Publish(SensorCamera _, SensorCamera.Stream stream, long stampNs, NativeArray<byte> bytes)
        {
            bool isDepth = stream == SensorCamera.Stream.Depth;
            var link = isDepth ? depthLink : colorLink;
            var lens = cam.intrinsics;

            // Calibration first: if the image has arrived, so has what's needed to use it.
            link.Send(isDepth ? depthInfoTopic : infoTopic, "sensor_msgs/msg/CameraInfo", Cdr(Info(stampNs)), default);

            // Everything but the pixels, which go on the end. In CDR that's simply where they
            // belong, so all that's left is to say how many are coming.
            var head = Cdr(new ImageMsg
            {
                header = RosTime.Header(stampNs, cam.frameId),
                width = (uint)lens.width,
                height = (uint)lens.height,
                encoding = isDepth ? "16UC1" : "rgb8",
                is_bigendian = 0,
                step = (uint)(lens.width * (isDepth ? 2 : 3)),
                data = new byte[0],
            });
            BitConverter.TryWriteBytes(head.AsSpan(head.Length - 4), bytes.Length);
            link.Send(isDepth ? depthTopic : imageTopic, "sensor_msgs/msg/Image", head, bytes);
        }

        byte[] Cdr(Message msg)
        {
            serializer.Clear();
            serializer.SerializeMessage(msg);
            return serializer.GetBytes();
        }

        CameraInfoMsg Info(long stampNs)
        {
            var lens = cam.intrinsics;
            return new CameraInfoMsg
            {
                header = RosTime.Header(stampNs, cam.frameId),
                width = (uint)lens.width,
                height = (uint)lens.height,
                distortion_model = lens.RosDistortionModel,
                d = lens.d,
                k = new[] { lens.fx, 0, lens.cx, 0, lens.fy, lens.cy, 0, 0, 1 },
                r = new double[] { 1, 0, 0, 0, 1, 0, 0, 0, 1 },
                p = cam.rectifiedP,
                roi = new RegionOfInterestMsg(),
            };
        }
    }
}
