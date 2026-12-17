using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Geometry;

namespace MCT443s
{
    /// <summary>
    /// Subscribes to /cmd_vel (geometry_msgs/Twist) and drives the 4WD skid-steer
    /// ArticulationBody wheel joints using exact differential-drive inverse kinematics:
    ///   wL = (v - w * B / 2) / r,   wR = (v + w * B / 2) / r
    /// Also supports optional WASD/Arrow keyboard override for standalone Unity testing.
    /// Compatible with both the placeholder robot and an imported URDF robot.
    /// </summary>
    public class CmdVelSubscriber : MonoBehaviour
    {
        [Header("ROS2 Settings")]
        public bool enableRos = false; // Set true once ROS-TCP-Endpoint is running on port 10050
        public string cmdVelTopic = "/cmd_vel";
        public float cmdTimeoutSec = 0.5f;

        [Header("Robot Geometry (Matches Project/robot_params.m)")]
        public float wheelRadius = 0.04f;    // 80 mm diameter
        public float trackWidth  = 0.28f;    // 28 cm axle length

        [Header("Wheel ArticulationBody Joints")]
        public ArticulationBody frontLeftWheel;
        public ArticulationBody rearLeftWheel;
        public ArticulationBody frontRightWheel;
        public ArticulationBody rearRightWheel;

        [Header("Wheel Drive Tuning")]
        public float driveDamping = 45f;
        public float forceLimit   = 75f;
        public bool invertLeftSign  = false;
        public bool invertRightSign = false;

        [Header("4WD Skid-Steer Turning & Tire Relief")]
        public ArticulationBody chassisArticulation;
        public bool replaceMeshWheelCollidersWithSpheres = true;
        public bool applyLowScrubWheelMaterial = true;
        public bool enforceCalibratedSkidSteerTuning = true;
        public float wheelDynamicFriction = 0.22f;
        public float wheelStaticFriction  = 0.22f;
        public bool enableYawAssist = true;
        public float yawAssistGain = 1.6f;       // Crisp yaw response without discrete instability
        public float yawFeedforward = 0.10f;     // Gentle viscous damping compensation (1:1 yaw rate)
        public float coulombScrubTorque = 0.25f; // Smooth Coulomb scrub cancellation (zero deadband)
        public float maxYawAssistTorque = 12.0f; // N*m headroom for high-speed 0.93 m/s obstacle drift turns
        public bool enableLateralTireGrip = true;
        public float lateralTireGripGain = 140.0f; // Anisotropic rubber lateral traction [N/(m/s)] without yaw scrub

        [Header("Standalone Keyboard Test (WASD / Arrows)")]
        public bool enableKeyboardTest = true;
        public float keyboardLinearSpeed  = 0.40f; // m/s
        public float keyboardAngularSpeed = 1.60f; // rad/s

        private ROSConnection _ros;
        private float _rosLinearV;
        private float _rosAngularW;
        private float _lastCmdTime = -10f;
        private bool _hasReceivedAnyCmd;
        private float _waitWarnTime = -1f;
        private PhysicMaterial _wheelMat;

        public bool HasReceivedCmdVel => _hasReceivedAnyCmd;
        public bool HasLiveCmdVel => enableRos && _hasReceivedAnyCmd && (Time.time - _lastCmdTime <= cmdTimeoutSec);

        void Start()
        {
            if (enableRos)
            {
                enableKeyboardTest = false; // Autonomous ROS2 mode only; manual WASD requires disabling ROS2 bridge
                _ros = ROSConnection.GetOrCreateInstance();
                _ros.Subscribe<TwistMsg>(cmdVelTopic, OnCmdVel);
            }

            if (chassisArticulation == null)
                chassisArticulation = GetComponent<ArticulationBody>();

            // Enforce calibrated tuning so already-serialized scene fields do not stall 4WD turns
            driveDamping = Mathf.Max(driveDamping, 45f);
            forceLimit   = Mathf.Max(forceLimit, 75f);
            if (enforceCalibratedSkidSteerTuning)
            {
                wheelDynamicFriction = Mathf.Max(wheelDynamicFriction, 0.22f);
                wheelStaticFriction  = Mathf.Max(wheelStaticFriction, 0.22f);
                coulombScrubTorque   = 0.25f;
                yawFeedforward       = 0.10f;
                yawAssistGain        = 1.6f;
                maxYawAssistTorque   = Mathf.Max(maxYawAssistTorque, 12.0f);
            }

            if (applyLowScrubWheelMaterial)
            {
                _wheelMat = new PhysicMaterial("Car1_WheelTire")
                {
                    dynamicFriction = wheelDynamicFriction,
                    staticFriction  = wheelStaticFriction,
                    bounciness      = 0f,
                    frictionCombine = PhysicMaterialCombine.Minimum,
                    bounceCombine   = PhysicMaterialCombine.Minimum
                };
            }

            ConfigureWheelDrive(frontLeftWheel);
            ConfigureWheelDrive(rearLeftWheel);
            ConfigureWheelDrive(frontRightWheel);
            ConfigureWheelDrive(rearRightWheel);
        }

        private void ConfigureWheelDrive(ArticulationBody wheel)
        {
            if (wheel == null) return;
            var drive = wheel.xDrive;
            drive.stiffness = 0f;
            drive.damping = driveDamping;
            drive.forceLimit = forceLimit;
            wheel.xDrive = drive;

            if (replaceMeshWheelCollidersWithSpheres)
            {
                foreach (var mc in wheel.GetComponentsInChildren<MeshCollider>(true))
                {
                    // Align smooth SphereCollider to visual tire center to remove polygon chatter & twist scrub
                    var sc = wheel.gameObject.GetComponent<SphereCollider>();
                    if (sc == null) sc = wheel.gameObject.AddComponent<SphereCollider>();
                    sc.center = wheel.centerOfMass;
                    sc.radius = wheelRadius;
                    mc.enabled = false;
                }
            }

            if (_wheelMat != null)
            {
                foreach (var col in wheel.GetComponentsInChildren<Collider>(true))
                {
                    if (col.enabled)
                        col.sharedMaterial = _wheelMat;
                }
            }
        }

        private void OnCmdVel(TwistMsg msg)
        {
            _rosLinearV        = (float)msg.linear.x;
            _rosAngularW       = (float)msg.angular.z;
            _lastCmdTime       = Time.time;
            _hasReceivedAnyCmd = true;
        }

        void FixedUpdate()
        {
            float v = 0f;
            float w = 0f;

            // Strict separation: ROS2 mode accepts /cmd_vel only; manual WASD applies only when ROS2 is disabled
            if (enableRos)
            {
                if (_hasReceivedAnyCmd && Time.time - _lastCmdTime <= cmdTimeoutSec)
                {
                    v = _rosLinearV;
                    w = _rosAngularW;
                }
                else if (!_hasReceivedAnyCmd && _waitWarnTime < 0f && Time.time > 3.0f)
                {
                    _waitWarnTime = Time.time;
                    Debug.LogWarning("[MCT443s] Autonomous ROS2 mode active — waiting for /cmd_vel from Simulink (MATLAB_ROS2_Unity_CoSim.slx) or ROS2 controller (launch_all_ros2.ps1).");
                }
            }
            else if (enableKeyboardTest)
            {
                float fwd  = Input.GetAxis("Vertical");
                float turn = -Input.GetAxis("Horizontal"); // +w = CCW left turn in ROS FLU
                v = fwd  * keyboardLinearSpeed;
                w = turn * keyboardAngularSpeed;
            }

            // Inverse kinematics -> wheel angular velocity [rad/s] -> [deg/s] for ArticulationDrive
            float wL_deg = ((v - w * trackWidth * 0.5f) / wheelRadius) * Mathf.Rad2Deg;
            float wR_deg = ((v + w * trackWidth * 0.5f) / wheelRadius) * Mathf.Rad2Deg;

            if (invertLeftSign)  wL_deg = -wL_deg;
            if (invertRightSign) wR_deg = -wR_deg;

            SetWheelTargetVelocity(frontLeftWheel,  wL_deg);
            SetWheelTargetVelocity(rearLeftWheel,   wL_deg);
            SetWheelTargetVelocity(frontRightWheel, wR_deg);
            SetWheelTargetVelocity(rearRightWheel,  wR_deg);

            // Anisotropic tire-scrub relief so 4WD chassis tracks differential-drive yaw rate without deadband
            if (enableYawAssist && chassisArticulation != null && (Mathf.Abs(v) > 1e-3f || Mathf.Abs(w) > 1e-3f))
            {
                Vector3 upAxis = chassisArticulation.transform.up;
                float targetUnityYawRate = -w; // ROS +w (CCW left) == Unity -Y angular velocity
                float currentUnityYawRate = Vector3.Dot(chassisArticulation.angularVelocity, upAxis);
                float yawErr = targetUnityYawRate - currentUnityYawRate;
                float scrubComp = coulombScrubTorque * (float)System.Math.Tanh(targetUnityYawRate / 0.04f);
                float torqueMag = Mathf.Clamp(
                    scrubComp + yawFeedforward * targetUnityYawRate + yawAssistGain * yawErr,
                    -maxYawAssistTorque,
                    maxYawAssistTorque);
                chassisArticulation.AddTorque(upAxis * torqueMag, ForceMode.Force);
            }

            // Anisotropic lateral tire traction prevents icy sideways drift at 0.93 m/s without resisting yaw
            if (enableLateralTireGrip && chassisArticulation != null)
            {
                Vector3 rightAxis = chassisArticulation.transform.right;
                float vLat = Vector3.Dot(chassisArticulation.velocity, rightAxis);
                chassisArticulation.AddForce(-rightAxis * (lateralTireGripGain * vLat), ForceMode.Force);
            }
        }

        private static void SetWheelTargetVelocity(ArticulationBody wheel, float degPerSec)
        {
            if (wheel == null) return;
            var drive = wheel.xDrive;
            drive.targetVelocity = degPerSec;
            wheel.xDrive = drive;
        }
    }
}
