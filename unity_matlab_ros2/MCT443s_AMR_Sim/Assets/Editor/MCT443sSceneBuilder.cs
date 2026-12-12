using System.IO;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.UrdfImporter;
using MCT443s;

namespace MCT443s.EditorTools
{
    /// <summary>
    /// 1-click Unity Editor tool for the MCT443s Autonomous Mobile Robot project:
    ///   - Menu: MCT443s -> 1. Configure ROS2 (127.0.0.1:10000) & 100 Hz Physics
    ///   - Menu: MCT443s -> 2. Build Task 2 Track & Import Car_1.SLDASM URDF (Recommended)
    ///   - Menu: MCT443s -> 3. Build Task 2 Track & Placeholder 4WD Robot (Fallback)
    /// </summary>
    [InitializeOnLoad]
    public static class MCT443sSceneBuilder
    {
        private const string CarUrdfRelPath = "Assets/URDF/Car_1.SLDASM/Car_1.SLDASM.urdf";

        static MCT443sSceneBuilder()
        {
            EditorApplication.delayCall += HideCameraGizmoIcons;
            EditorApplication.playModeStateChanged += _ => HideCameraGizmoIcons();
            EditorSceneManager.sceneOpened += (_, __) => HideCameraGizmoIcons();
        }

        [MenuItem("MCT443s/1. Configure ROS2 (127.0.0.1:10050) & 100 Hz Physics")]
        public static void ConfigureRos2AndPhysics()
        {
            BuildTargetGroup targetGroup = BuildTargetGroup.Standalone;
            string defines = PlayerSettings.GetScriptingDefineSymbolsForGroup(targetGroup);
            if (!defines.Contains("ROS2"))
            {
                defines = string.IsNullOrEmpty(defines) ? "ROS2" : defines + ";ROS2";
                PlayerSettings.SetScriptingDefineSymbolsForGroup(targetGroup, defines);
            }

            Time.fixedDeltaTime = 0.01f;

            var ros = ROSConnection.GetOrCreateInstance();
            ros.RosIPAddress = "127.0.0.1";
            ros.RosPort = 10050; // Port 10000 is used by Grafana on this PC
            ros.ConnectOnStart = false;
            EditorUtility.SetDirty(ros);

            Debug.Log("[MCT443s] Configured ROS2 define, Fixed Timestep = 0.01 s (100 Hz), ROSConnection = 127.0.0.1:10050 (ConnectOnStart = false for safe standalone testing).");
            EditorUtility.DisplayDialog(
                "MCT443s ROS2 Configuration Complete",
                "Configured:\n" +
                "• Scripting Define: ROS2\n" +
                "• Physics Fixed Timestep: 0.01 s (100 Hz)\n" +
                "• ROS TCP Endpoint: 127.0.0.1:10050 (avoids Grafana on port 10000)\n" +
                "• ConnectOnStart: OFF (safe offline driving with WASD; enable via Menu Step 4 once ROS2 is running)\n\n" +
                "Click Step 2 to build the track & import Car_1.SLDASM!",
                "OK");
        }

        [MenuItem("MCT443s/2. Build Task 2 Track & Import Car_1.SLDASM URDF (Recommended)")]
        public static void BuildTask2WithCar1Urdf()
        {
            if (!File.Exists(CarUrdfRelPath))
            {
                EditorUtility.DisplayDialog("URDF Not Found", "Expected URDF at:\n" + CarUrdfRelPath, "OK");
                return;
            }

            var scene = EditorSceneManager.NewScene(NewSceneSetup.DefaultGameObjects, NewSceneMode.Single);
            BuildTrackEnvironment();

            // Import SolidWorks Y-Up URDF cleanly
            var settings = new ImportSettings
            {
                chosenAxis = ImportSettings.axisType.yAxis,
                convexMethod = ImportSettings.convexDecomposer.unity,
                OverwriteExistingPrefabs = true
            };

            GameObject robotRoot = null;
            var importer = UrdfRobotExtensions.Create(CarUrdfRelPath, settings);
            while (importer.MoveNext())
            {
                if (importer.Current != null) robotRoot = importer.Current;
            }

            if (robotRoot == null)
            {
                Debug.LogError("[MCT443s] Failed to import Car_1.SLDASM URDF.");
                return;
            }

            robotRoot.name = "Car_1_AMR";
            // Place wheels cleanly on road floor (y = 0); lowest wheel point is -0.157 m below Car origin
            robotRoot.transform.position = new Vector3(0.0f, 0.165f, 0.0f);
            robotRoot.transform.rotation = Quaternion.identity;

            // Disable default URDF-Importer keyboard controller so CmdVelSubscriber owns the wheel drives
            var defaultCtrl = robotRoot.GetComponent<Unity.Robotics.UrdfImporter.Control.Controller>();
            if (defaultCtrl != null) Object.DestroyImmediate(defaultCtrl);

            // Find Car chassis link and all 4 wheel ArticulationBodies
            Transform carLink = FindChildRecursive(robotRoot.transform, "Car") ?? robotRoot.transform;
            ArticulationBody chassisAB = carLink.GetComponent<ArticulationBody>() ?? robotRoot.GetComponentInChildren<ArticulationBody>();
            ArticulationBody fl = FindWheelAB(robotRoot.transform, "FL_Wheel");
            ArticulationBody rl = FindWheelAB(robotRoot.transform, "RL_Wheel");
            ArticulationBody fr = FindWheelAB(robotRoot.transform, "FR_Wheel");
            ArticulationBody rr = FindWheelAB(robotRoot.transform, "RR_Wheel");

            // Give root ArticulationBody realistic damping & smooth wheel grip
            if (chassisAB != null)
            {
                chassisAB.immovable = false;
                chassisAB.linearDamping = 0.4f;
                chassisAB.angularDamping = 0.5f;
            }

            // Attach & auto-wire CmdVelSubscriber with exact measured Car_1.SLDASM geometry
            var cmdSub = carLink.gameObject.AddComponent<CmdVelSubscriber>();
            cmdSub.wheelRadius         = 0.0461f;  // Measured from Car_1 STL wheels (92.3 mm dia)
            cmdSub.trackWidth          = 0.210f;   // Measured wheel center-to-center track width
            cmdSub.frontLeftWheel      = fl;
            cmdSub.rearLeftWheel       = rl;
            cmdSub.frontRightWheel     = fr;
            cmdSub.rearRightWheel      = rr;
            cmdSub.chassisArticulation = chassisAB;
            cmdSub.driveDamping        = 40f;
            cmdSub.forceLimit          = 60f;
            // URDF axis="0 1 0" already aligns positive rotation with +Z forward rolling
            cmdSub.invertLeftSign      = false;
            cmdSub.invertRightSign     = false;

            // Attach & auto-wire IMU Publisher (100 Hz MPU-6050)
            var imuPub = carLink.gameObject.AddComponent<ImuPublisher>();
            imuPub.chassisArticulation = chassisAB;

            // Attach & auto-wire Encoder Publisher (50 Hz, CPR=1980)
            var encPub = carLink.gameObject.AddComponent<EncoderPublisher>();
            encPub.leftWheelPrimary    = fl;
            encPub.leftWheelSecondary  = rl;
            encPub.rightWheelPrimary   = fr;
            encPub.rightWheelSecondary = rr;
            encPub.invertLeftSign      = false;
            encPub.invertRightSign     = false;

            // Mount HC-SR04 Ultrasonic Sensor on front bumper of Car_1 (+0.165 m forward)
            string matDir = "Assets/Materials";
            Material sensorMat = CreateOrLoadMat(matDir + "/SensorAccent.mat", new Color(0.85f, 0.22f, 0.22f));
            GameObject usObj = new GameObject("Ultrasonic_HC_SR04");
            usObj.transform.SetParent(carLink, false);
            usObj.transform.localPosition = new Vector3(0f, -0.04f, 0.165f);
            usObj.AddComponent<UltrasonicPublisher>();

            GameObject usVis = GameObject.CreatePrimitive(PrimitiveType.Cube);
            usVis.name = "Ultrasonic_Visual";
            usVis.transform.SetParent(usObj.transform, false);
            usVis.transform.localScale = new Vector3(0.045f, 0.02f, 0.015f);
            usVis.GetComponent<Renderer>().sharedMaterial = sensorMat;
            Object.DestroyImmediate(usVis.GetComponent<Collider>());

            // Mount Front-Tilted Lane-Detection Camera on top of Car_1
            GameObject camObj = new GameObject("Robot_Lane_Camera");
            camObj.transform.SetParent(carLink, false);
            camObj.transform.localPosition = new Vector3(0f, 0.10f, 0.13f);
            camObj.transform.localRotation = Quaternion.Euler(25f, 0f, 0f);
            var rCam = camObj.AddComponent<Camera>();
            rCam.fieldOfView = 60f;
            rCam.nearClipPlane = 0.05f;
            rCam.farClipPlane = 20f;
            rCam.depth = -1;
            camObj.AddComponent<CameraPublisher>();

            // Configure ROSConnection & Multi-Perspective Camera Rig (3rd / 1st / Top-Down / Overview)
            SetupCameraAndRos(carLink, usObj.GetComponent<UltrasonicPublisher>(), encPub);

            string sceneDir = "Assets/Scenes";
            if (!AssetDatabase.IsValidFolder(sceneDir))
                AssetDatabase.CreateFolder("Assets", "Scenes");
            string scenePath = sceneDir + "/MCT443s_Task2_Car1.unity";
            EditorSceneManager.SaveScene(scene, scenePath);
            AssetDatabase.SaveAssets();

            Debug.Log("[MCT443s] Imported Car_1.SLDASM, wired all 4 wheels + IMU + Encoders + Ultrasonic + Camera, and saved " + scenePath);
        }

        [MenuItem("MCT443s/3. Build Task 2 Track & Placeholder 4WD Robot (Fallback)")]
        public static void BuildTask2PlaceholderScene()
        {
            var scene = EditorSceneManager.NewScene(NewSceneSetup.DefaultGameObjects, NewSceneMode.Single);
            BuildTrackEnvironment();

            string matDir = "Assets/Materials";
            Material chassisMat = CreateOrLoadMat(matDir + "/RobotChassis.mat", new Color(0.20f, 0.48f, 0.82f));
            Material wheelMat   = CreateOrLoadMat(matDir + "/RobotWheel.mat",   new Color(0.14f, 0.14f, 0.14f));
            Material sensorMat  = CreateOrLoadMat(matDir + "/SensorAccent.mat", new Color(0.85f, 0.22f, 0.22f));

            GameObject robot = new GameObject("AMR_Robot_Placeholder");
            robot.transform.position = new Vector3(0.0f, 0.08f, 0.0f);

            var rootAB = robot.AddComponent<ArticulationBody>();
            rootAB.mass = 2.5f;
            rootAB.linearDamping = 0.5f;
            rootAB.angularDamping = 0.5f;

            GameObject chassisVis = GameObject.CreatePrimitive(PrimitiveType.Cube);
            chassisVis.name = "Chassis_Body";
            chassisVis.transform.SetParent(robot.transform, false);
            chassisVis.transform.localScale = new Vector3(0.24f, 0.06f, 0.37f);
            chassisVis.GetComponent<Renderer>().sharedMaterial = chassisMat;

            var fl = CreateWheel(robot.transform, "Wheel_FL", new Vector3(-0.14f, -0.04f,  0.125f), wheelMat);
            var rl = CreateWheel(robot.transform, "Wheel_RL", new Vector3(-0.14f, -0.04f, -0.125f), wheelMat);
            var fr = CreateWheel(robot.transform, "Wheel_FR", new Vector3( 0.14f, -0.04f,  0.125f), wheelMat);
            var rr = CreateWheel(robot.transform, "Wheel_RR", new Vector3( 0.14f, -0.04f, -0.125f), wheelMat);

            var cmdSub = robot.AddComponent<CmdVelSubscriber>();
            cmdSub.frontLeftWheel  = fl; cmdSub.rearLeftWheel   = rl;
            cmdSub.frontRightWheel = fr; cmdSub.rearRightWheel  = rr;

            var imuPub = robot.AddComponent<ImuPublisher>();
            imuPub.chassisArticulation = rootAB;

            var encPub = robot.AddComponent<EncoderPublisher>();
            encPub.leftWheelPrimary    = fl; encPub.leftWheelSecondary  = rl;
            encPub.rightWheelPrimary   = fr; encPub.rightWheelSecondary = rr;

            GameObject usObj = new GameObject("Ultrasonic_HC_SR04");
            usObj.transform.SetParent(robot.transform, false);
            usObj.transform.localPosition = new Vector3(0f, 0.01f, 0.19f);
            usObj.AddComponent<UltrasonicPublisher>();

            GameObject usVis = GameObject.CreatePrimitive(PrimitiveType.Cube);
            usVis.name = "Ultrasonic_Visual";
            usVis.transform.SetParent(usObj.transform, false);
            usVis.transform.localScale = new Vector3(0.045f, 0.02f, 0.015f);
            usVis.GetComponent<Renderer>().sharedMaterial = sensorMat;
            Object.DestroyImmediate(usVis.GetComponent<Collider>());

            GameObject camObj = new GameObject("Robot_Lane_Camera");
            camObj.transform.SetParent(robot.transform, false);
            camObj.transform.localPosition = new Vector3(0f, 0.14f, 0.14f);
            camObj.transform.localRotation = Quaternion.Euler(25f, 0f, 0f);
            var rCam = camObj.AddComponent<Camera>();
            rCam.fieldOfView = 60f; rCam.nearClipPlane = 0.05f; rCam.farClipPlane = 20f; rCam.depth = -1;
            camObj.AddComponent<CameraPublisher>();

            SetupCameraAndRos(robot.transform, usObj.GetComponent<UltrasonicPublisher>(), encPub);

            string sceneDir = "Assets/Scenes";
            if (!AssetDatabase.IsValidFolder(sceneDir))
                AssetDatabase.CreateFolder("Assets", "Scenes");
            string scenePath = sceneDir + "/MCT443s_Task2_Placeholder.unity";
            EditorSceneManager.SaveScene(scene, scenePath);
            AssetDatabase.SaveAssets();
        }

        private static void BuildTrackEnvironment()
        {
            string matDir = "Assets/Materials";
            if (!AssetDatabase.IsValidFolder(matDir))
                AssetDatabase.CreateFolder("Assets", "Materials");

            Material floorMat    = CreateOrLoadMat(matDir + "/TrackFloor.mat",   new Color(0.86f, 0.86f, 0.86f));
            Material tapeMat     = CreateOrLoadMat(matDir + "/BlackTape.mat",    new Color(0.05f, 0.05f, 0.05f));
            Material obstacleMat = CreateOrLoadMat(matDir + "/ObstacleBox.mat",  new Color(0.76f, 0.52f, 0.30f));

            GameObject trackRoot = new GameObject("MCT443s_Task2_Track");

            GameObject floor = GameObject.CreatePrimitive(PrimitiveType.Cube);
            floor.name = "Road_Floor";
            floor.transform.SetParent(trackRoot.transform);
            floor.transform.position = new Vector3(-0.20f, -0.05f, 5.0f);
            floor.transform.localScale = new Vector3(3.0f, 0.10f, 13.0f);
            floor.GetComponent<Renderer>().sharedMaterial = floorMat;

            float[] tapeX = { 0.20f, -0.20f, -0.60f };
            string[] tapeNames = { "Tape_RightOuter", "Tape_CenterDivider", "Tape_LeftOuter" };
            for (int i = 0; i < tapeX.Length; i++)
            {
                GameObject tape = GameObject.CreatePrimitive(PrimitiveType.Cube);
                tape.name = tapeNames[i];
                tape.transform.SetParent(trackRoot.transform);
                tape.transform.position = new Vector3(tapeX[i], 0.001f, 5.0f);
                tape.transform.localScale = new Vector3(0.025f, 0.002f, 10.6f);
                tape.GetComponent<Renderer>().sharedMaterial = tapeMat;
                Object.DestroyImmediate(tape.GetComponent<Collider>());
            }

            CreateTapeLine(trackRoot.transform, "Line_Start",  new Vector3(-0.20f, 0.0015f,  0.0f), new Vector3(0.84f, 0.002f, 0.03f), tapeMat);
            CreateTapeLine(trackRoot.transform, "Line_Finish", new Vector3(-0.20f, 0.0015f, 10.0f), new Vector3(0.84f, 0.002f, 0.03f), tapeMat);

            CreateObstacle(trackRoot.transform, "Obstacle_1_Right_4m", new Vector3( 0.00f, 0.125f, 4.0f), new Vector3(0.22f, 0.25f, 0.24f), obstacleMat);
            CreateObstacle(trackRoot.transform, "Obstacle_2_Left_8m",  new Vector3(-0.40f, 0.125f, 8.0f), new Vector3(0.22f, 0.25f, 0.24f), obstacleMat);
        }

        private static void SetupCameraAndRos(Transform targetRobot, UltrasonicPublisher usPub, EncoderPublisher encPub)
        {
            if (Camera.main != null)
            {
                Camera.main.transform.position = new Vector3(0.0f, 0.65f, -0.95f);
                Camera.main.transform.LookAt(new Vector3(0.0f, 0.15f, 0.45f));

                var rig = Camera.main.GetComponent<CameraRigSwitcher>();
                if (rig == null) rig = Camera.main.gameObject.AddComponent<CameraRigSwitcher>();
                rig.targetRobot = targetRobot;
                rig.ultrasonicRef = usPub;
                rig.encoderRef = encPub;
                rig.currentMode = CameraRigSwitcher.CameraMode.ThirdPerson;
            }
            // Configure ROSConnection cleanly on port 10050 with ConnectOnStart = false (no crash when ROS2 is offline)
            var ros = ROSConnection.GetOrCreateInstance();
            ros.RosIPAddress = "127.0.0.1";
            ros.RosPort = 10050;
            ros.ConnectOnStart = false;
            EditorUtility.SetDirty(ros);
            HideCameraGizmoIcons();
        }

        [MenuItem("MCT443s/6. Hide Camera Gizmo Icons")]
        public static void HideCameraGizmoIcons()
        {
            GizmoUtility.SetIconEnabled(typeof(Camera), false);
            GizmoUtility.SetGizmoEnabled(typeof(Camera), false);
            UnityEditorInternal.InternalEditorUtility.RepaintAllViews();
        }

        [MenuItem("MCT443s/4. Enable ROS2 Bridge (127.0.0.1:10050)")]
        public static void EnableRos2Bridge()  => SetRosBridgeState(true);

        [MenuItem("MCT443s/5. Disable ROS2 Bridge (Offline WASD Mode)")]
        public static void DisableRos2Bridge() => SetRosBridgeState(false);

        [MenuItem("MCT443s/7. Launch ROS2 Autonomous Stack (Auto)")]
        public static void LaunchRos2AutonomousStack()
        {
            SetRosBridgeState(true);
            LaunchWorkspaceScript("Start_ROS2_Autonomous.bat");
        }

        [MenuItem("MCT443s/8. Launch Bridge Only (For MATLAB Simulink)")]
        public static void LaunchBridgeOnlyForMatlab()
        {
            SetRosBridgeState(true);
            LaunchWorkspaceScript("Start_MATLAB_Bridge_Only.bat");
        }

        [MenuItem("MCT443s/9. Stop ROS2 Nodes")]
        public static void StopRos2NodesMenu()
        {
            string workspaceRoot = Directory.GetParent(Directory.GetParent(Application.dataPath).FullName).FullName;
            string stopPs1 = Path.Combine(workspaceRoot, "ros2_ws", "stop_ros2_nodes.ps1");
            if (!File.Exists(stopPs1))
            {
                Debug.LogWarning("[MCT443s] stop_ros2_nodes.ps1 not found at: " + stopPs1);
                return;
            }
            var psi = new System.Diagnostics.ProcessStartInfo("powershell.exe",
                $"-NoLogo -NoProfile -ExecutionPolicy Bypass -File \"{stopPs1}\"")
            {
                UseShellExecute = false,
                CreateNoWindow = true,
                WorkingDirectory = Path.GetDirectoryName(stopPs1)
            };
            using (var p = System.Diagnostics.Process.Start(psi))
            {
                p?.WaitForExit(5000);
            }
            Debug.Log("[MCT443s] Stopped MCT443s ROS2 nodes.");
        }

        private static void LaunchWorkspaceScript(string fileName)
        {
            string workspaceRoot = Directory.GetParent(Directory.GetParent(Application.dataPath).FullName).FullName;
            string scriptPath = Path.Combine(workspaceRoot, fileName);
            if (!File.Exists(scriptPath))
            {
                EditorUtility.DisplayDialog("Launcher Not Found", "Expected launcher at:\n" + scriptPath, "OK");
                return;
            }
            var psi = new System.Diagnostics.ProcessStartInfo("cmd.exe", $"/c start \"\" \"{scriptPath}\"")
            {
                UseShellExecute = true,
                WorkingDirectory = workspaceRoot
            };
            System.Diagnostics.Process.Start(psi);
            Debug.Log("[MCT443s] Launched: " + scriptPath);
        }

        private static void SetRosBridgeState(bool enabled)
        {
            foreach (var c in Object.FindObjectsOfType<CmdVelSubscriber>(true))
            {
                c.enableRos = enabled;
                c.enableKeyboardTest = !enabled;
                EditorUtility.SetDirty(c);
            }
            foreach (var c in Object.FindObjectsOfType<ImuPublisher>(true))        { c.enableRos = enabled; EditorUtility.SetDirty(c); }
            foreach (var c in Object.FindObjectsOfType<EncoderPublisher>(true))    { c.enableRos = enabled; EditorUtility.SetDirty(c); }
            foreach (var c in Object.FindObjectsOfType<UltrasonicPublisher>(true)) { c.enableRos = enabled; EditorUtility.SetDirty(c); }
            foreach (var c in Object.FindObjectsOfType<CameraPublisher>(true))     { c.enableRos = enabled; EditorUtility.SetDirty(c); }

            var ros = Object.FindObjectOfType<ROSConnection>(true);
            if (ros != null)
            {
                ros.RosIPAddress = "127.0.0.1";
                ros.RosPort = 10050;
                ros.ConnectOnStart = enabled;
                EditorUtility.SetDirty(ros);
            }
            EditorSceneManager.MarkSceneDirty(EditorSceneManager.GetActiveScene());
            if (!Application.isPlaying)
                EditorSceneManager.SaveOpenScenes();
            HideCameraGizmoIcons();
            Debug.Log("[MCT443s] ROS2 Bridge " + (enabled ? "ENABLED (127.0.0.1:10050)" : "DISABLED (Offline WASD Mode)"));
        }

        private static Transform FindChildRecursive(Transform parent, string name)
        {
            if (parent.name == name) return parent;
            foreach (Transform child in parent)
            {
                var found = FindChildRecursive(child, name);
                if (found != null) return found;
            }
            return null;
        }

        private static ArticulationBody FindWheelAB(Transform root, string wheelName)
        {
            var t = FindChildRecursive(root, wheelName);
            return t != null ? t.GetComponent<ArticulationBody>() : null;
        }

        private static ArticulationBody CreateWheel(Transform parent, string name, Vector3 localPos, Material mat)
        {
            GameObject w = new GameObject(name);
            w.transform.SetParent(parent, false);
            w.transform.localPosition = localPos;
            var ab = w.AddComponent<ArticulationBody>();
            ab.jointType = ArticulationJointType.RevoluteJoint;
            ab.mass = 0.15f;
            var drive = ab.xDrive;
            drive.stiffness = 0f; drive.damping = 10f; drive.forceLimit = 15f;
            ab.xDrive = drive;

            GameObject cyl = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
            cyl.name = "Wheel_Visual";
            cyl.transform.SetParent(w.transform, false);
            cyl.transform.localRotation = Quaternion.Euler(0f, 0f, 90f);
            cyl.transform.localScale = new Vector3(0.08f, 0.015f, 0.08f);
            cyl.GetComponent<Renderer>().sharedMaterial = mat;
            Object.DestroyImmediate(cyl.GetComponent<Collider>());

            var col = w.AddComponent<SphereCollider>();
            col.radius = 0.04f;
            return ab;
        }

        private static void CreateTapeLine(Transform parent, string name, Vector3 pos, Vector3 scale, Material mat)
        {
            GameObject g = GameObject.CreatePrimitive(PrimitiveType.Cube);
            g.name = name; g.transform.SetParent(parent);
            g.transform.position = pos; g.transform.localScale = scale;
            g.GetComponent<Renderer>().sharedMaterial = mat;
            Object.DestroyImmediate(g.GetComponent<Collider>());
        }

        private static void CreateObstacle(Transform parent, string name, Vector3 pos, Vector3 scale, Material mat)
        {
            GameObject g = GameObject.CreatePrimitive(PrimitiveType.Cube);
            g.name = name; g.transform.SetParent(parent);
            g.transform.position = pos; g.transform.localScale = scale;
            g.GetComponent<Renderer>().sharedMaterial = mat;
        }

        private static Material CreateOrLoadMat(string path, Color color)
        {
            var mat = AssetDatabase.LoadAssetAtPath<Material>(path);
            if (mat == null)
            {
                mat = new Material(Shader.Find("Standard"));
                mat.color = color;
                mat.SetFloat("_Glossiness", 0.15f);
                AssetDatabase.CreateAsset(mat, path);
            }
            return mat;
        }
    }
}
