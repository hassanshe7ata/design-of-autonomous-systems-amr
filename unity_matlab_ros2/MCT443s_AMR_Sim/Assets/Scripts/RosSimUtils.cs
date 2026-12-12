using System;
using UnityEngine;
using RosMessageTypes.BuiltinInterfaces;
using RosMessageTypes.Std;

namespace MCT443s
{
    /// <summary>
    /// Helper for ROS2/ROS1 Header timestamps and Gaussian noise generation
    /// so all sensor publishers compile cleanly regardless of ROS protocol setting.
    /// </summary>
    public static class RosSimUtils
    {
        public static HeaderMsg MakeHeader(string frameId)
        {
            double t = Time.timeAsDouble;
            int sec = (int)Math.Floor(t);
            uint nsec = (uint)((t - sec) * 1e9);
#if ROS2
            return new HeaderMsg
            {
                stamp = new TimeMsg(sec, nsec),
                frame_id = frameId
            };
#else
            return new HeaderMsg
            {
                stamp = new TimeMsg((uint)Math.Max(0, sec), nsec),
                frame_id = frameId
            };
#endif
        }

        /// <summary>Box-Muller standard normal sample N(0, 1).</summary>
        public static double NextGaussian(System.Random rng)
        {
            double u1 = 1.0 - rng.NextDouble();
            double u2 = 1.0 - rng.NextDouble();
            return Math.Sqrt(-2.0 * Math.Log(u1)) * Math.Sin(2.0 * Math.PI * u2);
        }
    }
}
