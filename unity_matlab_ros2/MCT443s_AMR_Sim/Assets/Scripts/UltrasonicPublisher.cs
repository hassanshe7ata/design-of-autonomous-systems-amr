using System;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Sensor;

namespace MCT443s
{
    /// <summary>
    /// Simulates a front-mounted HC-SR04 Ultrasonic Sensor at 50 Hz using a 5-ray
    /// +/-12 deg Physics.Raycast cone (matching Full_AMR_Simulation.slx) and publishes
    /// sensor_msgs/Range on /ultrasonic/range.
    /// Draws live green/red debug rays in Scene/Game view.
    /// </summary>
    public class UltrasonicPublisher : MonoBehaviour
    {
        [Header("ROS2 Settings")]
        public bool enableRos = false; // Set true once ROS-TCP-Endpoint is running on port 10050
        public string rangeTopic = "/ultrasonic/range";
        public string frameId    = "ultrasonic_link";
        public float publishRateHz = 50f;

        [Header("HC-SR04 Parameters")]
        public float minRangeM       = 0.02f;
        public float maxRangeM       = 4.00f;
        public float halfConeDeg     = 12f;
        public float triggerWarningM = 0.30f; // Red ray visualization threshold (matches 30 cm avoidance trigger)
        public float noiseStdM       = 0.005f; // 0.5 cm std
        public LayerMask hitLayers   = ~0;
        public bool drawDebugRays    = true;
        public int randomSeed        = 101;

        [Header("Live Telemetry (Read-Only)")]
        public float lastRangeCm = 400f;

        private ROSConnection _ros;
        private System.Random _rng;
        private float _accumTime;
        private float _publishPeriod;
        private Transform _robotRoot;
        private readonly RaycastHit[] _hitBuffer = new RaycastHit[16];
        private readonly float[] _rayOffsetsDeg = { -12f, -6f, 0f, 6f, 12f };

        void Start()
        {
            if (enableRos)
            {
                _ros = ROSConnection.GetOrCreateInstance();
                _ros.RegisterPublisher<RangeMsg>(rangeTopic);
            }
            _rng = new System.Random(randomSeed);
            _publishPeriod = 1f / Mathf.Max(1f, publishRateHz);
            _robotRoot = transform.root;
            triggerWarningM = Mathf.Min(triggerWarningM, 0.30f);
        }

        void FixedUpdate()
        {
            _accumTime += Time.fixedDeltaTime;
            if (_accumTime + 1e-6f < _publishPeriod) return;
            _accumTime = 0f;

            float dMin = maxRangeM;
            Vector3 origin = transform.position;

            for (int i = 0; i < _rayOffsetsDeg.Length; i++)
            {
                float angleDeg = _rayOffsetsDeg[i] * (halfConeDeg / 12f);
                Vector3 dir = Quaternion.AngleAxis(angleDeg, transform.up) * transform.forward;
                float rayDist = maxRangeM;

                int hitCount = Physics.RaycastNonAlloc(origin, dir, _hitBuffer, maxRangeM, hitLayers, QueryTriggerInteraction.Ignore);
                for (int h = 0; h < hitCount; h++)
                {
                    Collider col = _hitBuffer[h].collider;
                    if (col == null) continue;
                    if (_robotRoot != null && col.transform.IsChildOf(_robotRoot)) continue; // Ignore self colliders
                    float hd = _hitBuffer[h].distance;
                    if (hd >= minRangeM && hd < rayDist)
                        rayDist = hd;
                }
                if (rayDist < dMin)
                    dMin = rayDist;

                if (drawDebugRays)
                {
                    Color c = (rayDist <= triggerWarningM) ? Color.red : Color.green;
                    Debug.DrawRay(origin, dir * Mathf.Min(rayDist, 2.0f), c, _publishPeriod);
                }
            }

            float measuredM = maxRangeM;
            if (dMin < maxRangeM)
            {
                double noisy = dMin + noiseStdM * RosSimUtils.NextGaussian(_rng);
                measuredM = Mathf.Clamp((float)(Math.Round(noisy * 1000.0) / 1000.0), minRangeM, maxRangeM);
            }
            lastRangeCm = measuredM * 100f;

            var msg = new RangeMsg
            {
                header         = RosSimUtils.MakeHeader(frameId),
                radiation_type = RangeMsg.ULTRASOUND,
                field_of_view  = 2f * halfConeDeg * Mathf.Deg2Rad,
                min_range      = minRangeM,
                max_range      = maxRangeM,
                range          = measuredM
            };
            if (enableRos && _ros != null)
            {
                _ros.Publish(rangeTopic, msg);
            }
        }
    }
}
