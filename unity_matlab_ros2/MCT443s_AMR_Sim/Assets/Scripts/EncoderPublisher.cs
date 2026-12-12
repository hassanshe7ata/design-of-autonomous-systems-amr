using System;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Std;

namespace MCT443s
{
    /// <summary>
    /// Simulates Left & Right X4 Quadrature Wheel Encoders at 50 Hz.
    /// Quantizes ArticulationBody wheel joint angles to exact CPR = 1980 ticks/rev
    /// (PPR = 495 x 4, matching base.cpp & Full_AMR_Simulation.slx) and publishes:
    ///   /wheel_encoders (std_msgs/Float64MultiArray):
    ///     [ticksL, ticksR, rpmL, rpmR, angleL_rad, angleR_rad]
    /// </summary>
    public class EncoderPublisher : MonoBehaviour
    {
        [Header("ROS2 Settings")]
        public bool enableRos = false; // Set true once ROS-TCP-Endpoint is running on port 10050
        public string encoderTopic = "/wheel_encoders";
        public float publishRateHz = 50f;

        [Header("Encoder Hardware Specs (Matches base.cpp)")]
        public int countsPerRevolution = 1980; // PPR=495, X4 CPR=1980

        [Header("Wheel ArticulationBody Joints")]
        public ArticulationBody leftWheelPrimary;
        public ArticulationBody leftWheelSecondary;
        public ArticulationBody rightWheelPrimary;
        public ArticulationBody rightWheelSecondary;

        public bool invertLeftSign  = false;
        public bool invertRightSign = false;

        [Header("Live Telemetry (Read-Only)")]
        public long ticksL;
        public long ticksR;
        public double rpmL;
        public double rpmR;

        private ROSConnection _ros;
        private float _accumTime;
        private float _publishPeriod;
        private long _prevTicksL;
        private long _prevTicksR;
        private double _angleL;
        private double _angleR;
        private double _prevFL, _prevRL, _prevFR, _prevRR;
        private bool _initialized;

        void Start()
        {
            if (enableRos)
            {
                _ros = ROSConnection.GetOrCreateInstance();
                _ros.RegisterPublisher<Float64MultiArrayMsg>(encoderTopic);
            }
            _publishPeriod = 1f / Mathf.Max(1f, publishRateHz);
        }

        void FixedUpdate()
        {
            double fl = ReadJointPos(leftWheelPrimary,    invertLeftSign);
            double rl = ReadJointPos(leftWheelSecondary,  invertLeftSign);
            double fr = ReadJointPos(rightWheelPrimary,   invertRightSign);
            double rr = ReadJointPos(rightWheelSecondary, invertRightSign);

            if (!_initialized)
            {
                _prevFL = fl; _prevRL = rl;
                _prevFR = fr; _prevRR = rr;
                _angleL = 0.0; _angleR = 0.0;
                _prevTicksL = 0; _prevTicksR = 0;
                _initialized = true;
                return;
            }

            // Wrap-safe incremental wheel angle integration (guards against +/-pi PhysX wrapping)
            double dL = AverageDelta(leftWheelPrimary, ref _prevFL, fl, leftWheelSecondary, ref _prevRL, rl);
            double dR = AverageDelta(rightWheelPrimary, ref _prevFR, fr, rightWheelSecondary, ref _prevRR, rr);
            _angleL += dL;
            _angleR += dR;

            _accumTime += Time.fixedDeltaTime;
            if (_accumTime + 1e-6f < _publishPeriod) return;
            double dt = _accumTime;
            _accumTime = 0f;

            ticksL = (long)Math.Floor((_angleL / (2.0 * Math.PI)) * countsPerRevolution);
            ticksR = (long)Math.Floor((_angleR / (2.0 * Math.PI)) * countsPerRevolution);

            long dTicksL = ticksL - _prevTicksL;
            long dTicksR = ticksR - _prevTicksR;
            _prevTicksL = ticksL;
            _prevTicksR = ticksR;

            rpmL = ((double)dTicksL / countsPerRevolution) * (60.0 / dt);
            rpmR = ((double)dTicksR / countsPerRevolution) * (60.0 / dt);

            double quantAngleL = ((double)ticksL / countsPerRevolution) * 2.0 * Math.PI;
            double quantAngleR = ((double)ticksR / countsPerRevolution) * 2.0 * Math.PI;

            var msg = new Float64MultiArrayMsg
            {
                layout = new MultiArrayLayoutMsg(),
                data = new double[] { ticksL, ticksR, rpmL, rpmR, quantAngleL, quantAngleR }
            };
            if (enableRos && _ros != null)
            {
                _ros.Publish(encoderTopic, msg);
            }
        }

        private static double ReadJointPos(ArticulationBody a, bool invert)
        {
            if (a == null || a.jointPosition.dofCount == 0) return 0.0;
            double v = a.jointPosition[0];
            return invert ? -v : v;
        }

        private static double UnwrapStep(double curr, ref double prev)
        {
            double d = curr - prev;
            prev = curr;
            const double twoPi = 2.0 * Math.PI;
            while (d > Math.PI)  d -= twoPi;
            while (d < -Math.PI) d += twoPi;
            return d;
        }

        private static double AverageDelta(ArticulationBody a, ref double prevA, double currA, ArticulationBody b, ref double prevB, double currB)
        {
            double sum = 0.0;
            int cnt = 0;
            if (a != null && a.jointPosition.dofCount > 0) { sum += UnwrapStep(currA, ref prevA); cnt++; }
            if (b != null && b.jointPosition.dofCount > 0) { sum += UnwrapStep(currB, ref prevB); cnt++; }
            return cnt > 0 ? sum / cnt : 0.0;
        }
    }
}
