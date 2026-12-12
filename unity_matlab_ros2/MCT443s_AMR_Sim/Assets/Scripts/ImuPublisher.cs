using System;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.ROSTCPConnector.ROSGeometry;
using RosMessageTypes.Sensor;

namespace MCT443s
{
    /// <summary>
    /// Simulates the MPU-6050 IMU at 100 Hz and publishes sensor_msgs/Imu on /imu/data.
    /// Noise & bias parameters match Full_AMR_Simulation.slx & MPU-6050.pdf:
    ///   - Gyro noise density: 0.005 dps/sqrt(Hz), Z constant bias: 1.0 deg/s
    ///   - Accel noise density: 400 ug/sqrt(Hz), constant bias: [0.02, -0.015, 0.03] m/s^2
    /// Uses Unity ROSGeometry FLU conversion (Right-Handed: +X fwd, +Y left, +Z up).
    /// </summary>
    public class ImuPublisher : MonoBehaviour
    {
        [Header("ROS2 Settings")]
        public bool enableRos = false; // Set true once ROS-TCP-Endpoint is running on port 10050
        public string imuTopic = "/imu/data";
        public string frameId  = "imu_link";
        public float publishRateHz = 100f;

        [Header("Chassis Physics Body (ArticulationBody or Rigidbody)")]
        public ArticulationBody chassisArticulation;
        public Rigidbody chassisRigidbody;

        [Header("MPU-6050 Noise & Bias Parameters")]
        public float gyroNoiseDensityDps = 0.005f;     // deg/s/sqrt(Hz)
        public Vector3 gyroConstantBiasDps = new Vector3(0.1f, -0.05f, 1.0f); // deg/s (FLU)
        public float accelNoiseDensityUg = 400f;       // ug/sqrt(Hz)
        public Vector3 accelConstantBias = new Vector3(0.02f, -0.015f, 0.03f); // m/s^2 (FLU)
        public int randomSeed = 67;

        private ROSConnection _ros;
        private System.Random _rng;
        private Vector3 _prevWorldVel = Vector3.zero;
        private float _accumTime;
        private float _publishPeriod;
        private double _gyroSigmaRad;
        private double _accelSigma;

        void Start()
        {
            if (enableRos)
            {
                _ros = ROSConnection.GetOrCreateInstance();
                _ros.RegisterPublisher<ImuMsg>(imuTopic);
            }
            _rng = new System.Random(randomSeed);

            if (chassisArticulation == null) chassisArticulation = GetComponent<ArticulationBody>();
            if (chassisRigidbody == null)    chassisRigidbody    = GetComponent<Rigidbody>();

            _publishPeriod = 1f / Mathf.Max(1f, publishRateHz);
            // Discrete noise std matching double-sided NoiseDensity * sqrt(Fs/2)
            _gyroSigmaRad = (gyroNoiseDensityDps * Mathf.Deg2Rad) * Math.Sqrt(publishRateHz * 0.5);
            _accelSigma   = (accelNoiseDensityUg * 1e-6 * 9.80665) * Math.Sqrt(publishRateHz * 0.5);
        }

        void FixedUpdate()
        {
            Vector3 worldVel = GetWorldVelocity();
            Vector3 worldAngVel = GetWorldAngularVelocity();
            Vector3 worldAcc = (worldVel - _prevWorldVel) / Time.fixedDeltaTime;
            _prevWorldVel = worldVel;

            _accumTime += Time.fixedDeltaTime;
            if (_accumTime + 1e-6f < _publishPeriod) return;
            _accumTime = 0f;

            // Specific force in body frame (acceleration - gravity)
            Vector3 bodyAccUnity = transform.InverseTransformDirection(worldAcc - Physics.gravity);
            Vector3 bodyAngVelUnity = transform.InverseTransformDirection(worldAngVel);

            // Convert Unity Left-Handed (Y-up) -> ROS FLU Right-Handed (+X fwd, +Y left, +Z up)
            // Angular velocity is an axial pseudovector: use FromUnityAngularVelocity so CCW left turns give +gyroZ!
            Vector3<FLU> accFlu = bodyAccUnity.To<FLU>();
            Vector3<FLU> gyrFlu = Vector3<FLU>.FromUnityAngularVelocity(bodyAngVelUnity);
            Quaternion<FLU> quatFlu = transform.rotation.To<FLU>();

            // Add MPU-6050 bias & Gaussian white noise
            double gx = gyrFlu.x + gyroConstantBiasDps.x * Mathf.Deg2Rad + _gyroSigmaRad * RosSimUtils.NextGaussian(_rng);
            double gy = gyrFlu.y + gyroConstantBiasDps.y * Mathf.Deg2Rad + _gyroSigmaRad * RosSimUtils.NextGaussian(_rng);
            double gz = gyrFlu.z + gyroConstantBiasDps.z * Mathf.Deg2Rad + _gyroSigmaRad * RosSimUtils.NextGaussian(_rng);

            double ax = accFlu.x + accelConstantBias.x + _accelSigma * RosSimUtils.NextGaussian(_rng);
            double ay = accFlu.y + accelConstantBias.y + _accelSigma * RosSimUtils.NextGaussian(_rng);
            double az = accFlu.z + accelConstantBias.z + _accelSigma * RosSimUtils.NextGaussian(_rng);

            double gVar = _gyroSigmaRad * _gyroSigmaRad;
            double aVar = _accelSigma * _accelSigma;

            var msg = new ImuMsg
            {
                header = RosSimUtils.MakeHeader(frameId),
                orientation = new RosMessageTypes.Geometry.QuaternionMsg(quatFlu.x, quatFlu.y, quatFlu.z, quatFlu.w),
                orientation_covariance = new double[] { -1, 0, 0, 0, 0, 0, 0, 0, 0 },
                angular_velocity = new RosMessageTypes.Geometry.Vector3Msg(gx, gy, gz),
                angular_velocity_covariance = new double[] { gVar, 0, 0, 0, gVar, 0, 0, 0, gVar },
                linear_acceleration = new RosMessageTypes.Geometry.Vector3Msg(ax, ay, az),
                linear_acceleration_covariance = new double[] { aVar, 0, 0, 0, aVar, 0, 0, 0, aVar }
            };

            if (enableRos && _ros != null)
            {
                _ros.Publish(imuTopic, msg);
            }
        }

        private Vector3 GetWorldVelocity()
        {
            if (chassisArticulation != null) return chassisArticulation.velocity;
            if (chassisRigidbody != null)    return chassisRigidbody.velocity;
            return Vector3.zero;
        }

        private Vector3 GetWorldAngularVelocity()
        {
            if (chassisArticulation != null) return chassisArticulation.angularVelocity;
            if (chassisRigidbody != null)    return chassisRigidbody.angularVelocity;
            return Vector3.zero;
        }
    }
}
