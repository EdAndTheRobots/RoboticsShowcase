using RosMessageTypes.Sensor;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;
using UnityEngine.InputSystem;

namespace RoboticsShowcase.Ros
{
    /// <summary>
    /// Pretends the keyboard is a one-axis joystick: Up arrow is +1, Down is -1.
    /// Unity only reports the keys; deciding what they do is ROS 2's job.
    /// </summary>
    public class ArrowKeysJoyPublisher : MonoBehaviour
    {
        public string topic = "/joy";
        [Tooltip("Messages per second while Play mode runs.")]
        public float rate = 30f;

        ROSConnection ros;
        float nextSend;

        void Start()
        {
            ros = ROSConnection.GetOrCreateInstance();
            ros.RegisterPublisher<JoyMsg>(topic);
        }

        void Update()
        {
            if (Time.unscaledTime < nextSend) return;
            nextSend = Time.unscaledTime + 1f / rate;

            var kb = Keyboard.current;
            float axis = 0f;
            if (kb != null && kb.upArrowKey.isPressed) axis += 1f;
            if (kb != null && kb.downArrowKey.isPressed) axis -= 1f;

            ros.Publish(topic, new JoyMsg(RosTime.Header(), new[] { axis }, new int[0]));
        }
    }
}
