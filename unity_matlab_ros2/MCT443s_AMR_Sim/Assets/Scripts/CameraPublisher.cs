using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Sensor;

namespace MCT443s
{
    /// <summary>
    /// Captures frames from a front-mounted Unity Camera at 20 Hz and publishes
    /// sensor_msgs/CompressedImage (JPEG) on /camera/image_raw/compressed
    /// for ROS2 OpenCV black-tape lane detection (MCT443s Sections 3.3 & 5.3).
    /// </summary>
    [RequireComponent(typeof(Camera))]
    public class CameraPublisher : MonoBehaviour
    {
        [Header("ROS2 Settings")]
        public bool enableRos = false; // Set true once ROS-TCP-Endpoint is running on port 10050
        public string imageTopic = "/camera/image_raw/compressed";
        public string frameId    = "camera_optical_link";
        public float publishRateHz = 20f;

        [Header("Image Resolution & Compression")]
        public int imageWidth  = 320;
        public int imageHeight = 240;
        [Range(10, 100)]
        public int jpegQuality = 75;

        private ROSConnection _ros;
        private Camera _cam;
        private RenderTexture _rt;
        private Texture2D _tex;
        private Rect _readRect;
        private float _accumTime;
        private float _publishPeriod;

        void Start()
        {
            if (enableRos)
            {
                _ros = ROSConnection.GetOrCreateInstance();
                _ros.RegisterPublisher<CompressedImageMsg>(imageTopic);
            }

            _cam = GetComponent<Camera>();
            _rt  = new RenderTexture(imageWidth, imageHeight, 24, RenderTextureFormat.ARGB32);
            _tex = new Texture2D(imageWidth, imageHeight, TextureFormat.RGB24, false);
            _readRect = new Rect(0, 0, imageWidth, imageHeight);
            _publishPeriod = 1f / Mathf.Max(1f, publishRateHz);

            // Prevent Robot_Lane_Camera (depth -1) from ever rendering over Main Camera on Display 0
            _cam.targetTexture = _rt;
            _cam.enabled = false;
        }

        void LateUpdate()
        {
            if (!enableRos || _ros == null) return;
            _accumTime += Time.deltaTime;
            if (_accumTime + 1e-6f < _publishPeriod) return;
            _accumTime = 0f;

            RenderTexture prevActive = RenderTexture.active;
            _cam.targetTexture = _rt;
            _cam.Render();
            RenderTexture.active = _rt;
            _tex.ReadPixels(_readRect, 0, 0, false);
            _tex.Apply(false);
            RenderTexture.active = prevActive;

            byte[] jpgBytes = _tex.EncodeToJPG(jpegQuality);
            var msg = new CompressedImageMsg
            {
                header = RosSimUtils.MakeHeader(frameId),
                format = "jpeg",
                data   = jpgBytes
            };
            _ros.Publish(imageTopic, msg);
        }

        void OnDestroy()
        {
            if (_rt  != null) _rt.Release();
            if (_tex != null) Destroy(_tex);
        }
    }
}
