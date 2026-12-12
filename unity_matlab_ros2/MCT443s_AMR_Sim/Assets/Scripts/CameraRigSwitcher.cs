using UnityEngine;
using UnityEngine.EventSystems;
using UnityEngine.UI;

namespace MCT443s
{
    /// <summary>
    /// Multi-perspective live camera switcher for the MCT443s AMR Unity simulation.
    /// Uses a Unity uGUI Canvas + EventSystem (works reliably across mouse clicks,
    /// touch taps, HiDPI displays, and zoomed Unity Game View scales) plus Keyboard [1-4 / C]:
    ///   [1] 3rd Person Chase Cam
    ///   [2] 1st Person Driver / Front Camera View
    ///   [3] Top-Down Bird's-Eye Follow Cam (inspect lane centering & tape clearance)
    ///   [4] Full 10 m Track Overview Cam
    /// </summary>
    public class CameraRigSwitcher : MonoBehaviour
    {
        public enum CameraMode
        {
            ThirdPerson = 0,
            FirstPerson = 1,
            TopDown     = 2,
            TrackOverview = 3
        }

        [Header("Target Robot Transform (Car Chassis)")]
        public Transform targetRobot;
        public UltrasonicPublisher ultrasonicRef;
        public EncoderPublisher encoderRef;

        [Header("Active Camera Mode")]
        public CameraMode currentMode = CameraMode.ThirdPerson;

        [Header("Camera Offsets & Smoothing")]
        public Vector3 thirdPersonOffset = new Vector3(0f, 0.70f, -1.15f);
        public Vector3 thirdPersonLookOffset = new Vector3(0f, 0.05f, 0.55f);
        public Vector3 firstPersonOffset = new Vector3(0f, 0.14f, 0.15f);
        public float firstPersonPitchDeg = 16f;
        public float topDownHeight = 2.6f;
        public float smoothSpeed = 10f;

        [Header("HUD Overlay")]
        public bool showHud = true;

        private readonly string[] _modeLabels = {
            "[1] 3rd Person",
            "[2] 1st Person",
            "[3] Top-Down",
            "[4] Overview"
        };

        private static readonly Color ActiveBtnColor   = new Color(0.18f, 0.72f, 0.36f, 0.96f);
        private static readonly Color InactiveBtnColor = new Color(0.18f, 0.21f, 0.27f, 0.94f);
        private static readonly Color TimerIdleColor   = new Color(0.06f, 0.08f, 0.12f, 0.88f);
        private static readonly Color TimerDoneColor   = new Color(0.12f, 0.56f, 0.28f, 0.92f);

        private Canvas _hudCanvas;
        private Text _statusText;
        private Text _timerText;
        private Image _timerBgImage;
        private CmdVelSubscriber _cmdSub;
        private readonly Button[] _modeButtons = new Button[4];
        private readonly Image[] _modeButtonImages = new Image[4];
        private bool _missionStarted;
        private bool _missionFinished;
        private float _missionStartTime;
        private float _missionElapsedSec;

        public float MissionElapsedSec => _missionElapsedSec;
        public bool IsMissionFinished => _missionFinished;

        void Start()
        {
            ResolveReferences();
            BuildHudCanvas();
            ApplyCameraPose(true);
            RefreshButtonVisuals();
        }

        void Update()
        {
            if (Input.GetKeyDown(KeyCode.Alpha1) || Input.GetKeyDown(KeyCode.Keypad1)) SetMode(CameraMode.ThirdPerson);
            if (Input.GetKeyDown(KeyCode.Alpha2) || Input.GetKeyDown(KeyCode.Keypad2)) SetMode(CameraMode.FirstPerson);
            if (Input.GetKeyDown(KeyCode.Alpha3) || Input.GetKeyDown(KeyCode.Keypad3)) SetMode(CameraMode.TopDown);
            if (Input.GetKeyDown(KeyCode.Alpha4) || Input.GetKeyDown(KeyCode.Keypad4)) SetMode(CameraMode.TrackOverview);
            if (Input.GetKeyDown(KeyCode.C)) CycleMode();

            if (_hudCanvas != null && _hudCanvas.gameObject.activeSelf != showHud)
                _hudCanvas.gameObject.SetActive(showHud);
        }

        public void CycleMode() => SetMode((CameraMode)(((int)currentMode + 1) % 4));

        public void SetMode(CameraMode newMode)
        {
            currentMode = newMode;
            ApplyCameraPose(true); // Snap immediately on switch
            RefreshButtonVisuals();
        }

        public Button GetModeButton(int index)
        {
            return (index >= 0 && index < _modeButtons.Length) ? _modeButtons[index] : null;
        }

        void LateUpdate()
        {
            ApplyCameraPose(false);
            UpdateStatusText();
        }

        private void ResolveReferences()
        {
            if (targetRobot == null)
            {
                var cmd = FindObjectOfType<CmdVelSubscriber>(true);
                if (cmd != null)
                {
                    targetRobot = cmd.transform;
                    _cmdSub = cmd;
                }
            }
            else
            {
                _cmdSub = targetRobot.GetComponent<CmdVelSubscriber>();
            }
            if (ultrasonicRef == null) ultrasonicRef = FindObjectOfType<UltrasonicPublisher>(true);
            if (encoderRef == null)    encoderRef    = FindObjectOfType<EncoderPublisher>(true);
        }

        private void ApplyCameraPose(bool instant)
        {
            if (targetRobot == null) return;

            float dt = Time.unscaledDeltaTime;
            float t = (instant || dt <= 0f) ? 1f : (1f - Mathf.Exp(-smoothSpeed * dt));

            switch (currentMode)
            {
                case CameraMode.ThirdPerson:
                {
                    Vector3 desiredPos = targetRobot.TransformPoint(thirdPersonOffset);
                    Vector3 lookTarget = targetRobot.TransformPoint(thirdPersonLookOffset);
                    transform.position = Vector3.Lerp(transform.position, desiredPos, t);
                    Quaternion desiredRot = Quaternion.LookRotation(lookTarget - transform.position, Vector3.up);
                    transform.rotation = Quaternion.Slerp(transform.rotation, desiredRot, t);
                    break;
                }
                case CameraMode.FirstPerson:
                {
                    transform.position = targetRobot.TransformPoint(firstPersonOffset);
                    transform.rotation = targetRobot.rotation * Quaternion.Euler(firstPersonPitchDeg, 0f, 0f);
                    break;
                }
                case CameraMode.TopDown:
                {
                    Vector3 desiredPos = new Vector3(targetRobot.position.x, topDownHeight, targetRobot.position.z + 0.35f);
                    transform.position = Vector3.Lerp(transform.position, desiredPos, t);
                    transform.rotation = Quaternion.Slerp(transform.rotation, Quaternion.Euler(90f, 0f, 0f), t);
                    break;
                }
                case CameraMode.TrackOverview:
                {
                    Vector3 desiredPos = new Vector3(2.8f, 4.8f, 4.5f);
                    Vector3 lookTarget = new Vector3(-0.2f, 0.0f, 5.0f);
                    transform.position = Vector3.Lerp(transform.position, desiredPos, t);
                    Quaternion desiredRot = Quaternion.LookRotation(lookTarget - transform.position, Vector3.up);
                    transform.rotation = Quaternion.Slerp(transform.rotation, desiredRot, t);
                    break;
                }
            }
        }

        private void BuildHudCanvas()
        {
            EnsureEventSystem();

            GameObject canvasGo = new GameObject("MCT443s_CameraHudCanvas");
            _hudCanvas = canvasGo.AddComponent<Canvas>();
            _hudCanvas.renderMode = RenderMode.ScreenSpaceOverlay;
            _hudCanvas.sortingOrder = 500;

            CanvasScaler scaler = canvasGo.AddComponent<CanvasScaler>();
            scaler.uiScaleMode = CanvasScaler.ScaleMode.ScaleWithScreenSize;
            scaler.referenceResolution = new Vector2(1280f, 720f);
            scaler.matchWidthOrHeight = 0.5f;

            canvasGo.AddComponent<GraphicRaycaster>();
            Font font = LoadHudFont();

            // Top-center Mission Timer counting until Car_1 reaches the 10 m finish line
            GameObject timerBgGo = CreateUiPanel(canvasGo.transform, "MissionTimerBar", new Vector2(320f, 38f), new Vector2(0.5f, 1f), new Vector2(0.5f, 1f), new Vector2(0f, -10f), TimerIdleColor);
            _timerBgImage = timerBgGo.GetComponent<Image>();
            _timerText = CreateUiText(timerBgGo.transform, "TimerText", "TIME: 00.00 s  [READY]", font, 17, TextAnchor.MiddleCenter);
            _timerText.fontStyle = FontStyle.Bold;
            _timerText.raycastTarget = false;

            // Status bar above the 4 camera buttons
            GameObject statusBgGo = CreateUiPanel(canvasGo.transform, "StatusBar", new Vector2(840f, 34f), new Vector2(0.5f, 0f), new Vector2(0.5f, 0f), new Vector2(0f, 64f), new Color(0.08f, 0.10f, 0.14f, 0.84f));
            _statusText = CreateUiText(statusBgGo.transform, "StatusText", "", font, 14, TextAnchor.MiddleCenter);
            _statusText.raycastTarget = false;

            // Horizontal row of 4 responsive camera perspective buttons
            GameObject btnRowGo = new GameObject("CameraButtonRow");
            btnRowGo.transform.SetParent(canvasGo.transform, false);
            RectTransform rowRt = btnRowGo.AddComponent<RectTransform>();
            rowRt.anchorMin = new Vector2(0.5f, 0f);
            rowRt.anchorMax = new Vector2(0.5f, 0f);
            rowRt.pivot     = new Vector2(0.5f, 0f);
            rowRt.sizeDelta = new Vector2(720f, 44f);
            rowRt.anchoredPosition = new Vector2(0f, 12f);

            float gap = 10f;
            float btnW = (720f - 3f * gap) / 4f;
            for (int i = 0; i < _modeLabels.Length; i++)
            {
                int capturedIdx = i;
                GameObject bGo = new GameObject($"Btn_View_{i + 1}");
                bGo.transform.SetParent(btnRowGo.transform, false);
                RectTransform bRt = bGo.AddComponent<RectTransform>();
                bRt.anchorMin = new Vector2(0f, 0f);
                bRt.anchorMax = new Vector2(0f, 1f);
                bRt.pivot     = new Vector2(0f, 0.5f);
                bRt.sizeDelta = new Vector2(btnW, 0f);
                bRt.anchoredPosition = new Vector2(i * (btnW + gap), 0f);

                Image img = bGo.AddComponent<Image>();
                img.color = InactiveBtnColor;
                img.raycastTarget = true;

                Button btn = bGo.AddComponent<Button>();
                btn.targetGraphic = img;
                btn.navigation = new Navigation { mode = Navigation.Mode.None };
                ColorBlock cb = btn.colors;
                cb.normalColor = Color.white;
                cb.highlightedColor = new Color(1.15f, 1.15f, 1.15f, 1f);
                cb.pressedColor = new Color(0.82f, 0.82f, 0.82f, 1f);
                cb.selectedColor = Color.white;
                btn.colors = cb;
                btn.onClick.AddListener(() => SetMode((CameraMode)capturedIdx));
                var tap = bGo.AddComponent<ViewButtonTap>();
                tap.owner = this;
                tap.mode = (CameraMode)capturedIdx;

                Text lbl = CreateUiText(bGo.transform, "Label", _modeLabels[i], font, 16, TextAnchor.MiddleCenter);
                lbl.fontStyle = FontStyle.Bold;
                lbl.raycastTarget = false;

                _modeButtons[i] = btn;
                _modeButtonImages[i] = img;
            }

            _hudCanvas.gameObject.SetActive(showHud);
            UpdateStatusText();
        }

        private void RefreshButtonVisuals()
        {
            for (int i = 0; i < _modeButtonImages.Length; i++)
            {
                if (_modeButtonImages[i] != null)
                    _modeButtonImages[i].color = ((int)currentMode == i) ? ActiveBtnColor : InactiveBtnColor;
            }
            UpdateStatusText();
        }

        private void UpdateStatusText()
        {
            if (_statusText == null || targetRobot == null) return;
            float rosX = targetRobot.position.z;
            float rosY = -targetRobot.position.x;
            UpdateMissionTimer(rosX);
            string usTxt  = ultrasonicRef != null ? $" | US: {ultrasonicRef.lastRangeCm:F0} cm" : "";
            string rpmTxt = encoderRef    != null ? $" | RPM: {encoderRef.rpmL:F0}/{encoderRef.rpmR:F0}" : "";
            string modeTxt = "";
            if (_cmdSub != null)
            {
                if (!_cmdSub.enableRos)             modeTxt = " | MANUAL (ROS2 Off)";
                else if (_cmdSub.HasLiveCmdVel)     modeTxt = " | AUTO: ROS2";
                else if (_cmdSub.HasReceivedCmdVel) modeTxt = " | AUTO: Idle";
                else                                modeTxt = " | WAIT /cmd_vel (Run Simulink/ROS2)";
            }
            _statusText.text = $"{_modeLabels[(int)currentMode]} | X={rosX:F2}m Y={rosY:F2}m{usTxt}{rpmTxt}{modeTxt} | Keys 1-4/C";
        }

        private void UpdateMissionTimer(float rosX)
        {
            if (_missionFinished && rosX < 0.10f)
            {
                _missionStarted = false;
                _missionFinished = false;
                _missionElapsedSec = 0f;
            }
            if (!_missionStarted)
            {
                if (rosX > 0.03f || (_cmdSub != null && _cmdSub.HasLiveCmdVel))
                {
                    _missionStarted = true;
                    _missionStartTime = Time.time;
                    _missionElapsedSec = 0f;
                }
            }
            else if (!_missionFinished)
            {
                _missionElapsedSec = Time.time - _missionStartTime;
                bool stoppedAtFinish = (rosX >= 9.75f && _missionElapsedSec > 1.5f && encoderRef != null && System.Math.Abs(encoderRef.rpmL) < 2.0 && System.Math.Abs(encoderRef.rpmR) < 2.0);
                if (rosX >= 9.82f || stoppedAtFinish)
                {
                    _missionFinished = true;
                }
            }

            if (_timerText != null)
            {
                if (!_missionStarted)       _timerText.text = "TIME: 00.00 s  [READY]";
                else if (!_missionFinished) _timerText.text = $"TIME: {_missionElapsedSec:00.00} s  [RUNNING]";
                else                        _timerText.text = $"FINISH: {_missionElapsedSec:00.00} s  [DONE]";
            }
            if (_timerBgImage != null)
                _timerBgImage.color = _missionFinished ? TimerDoneColor : TimerIdleColor;
        }

        public string GetStatusText() => _statusText != null ? _statusText.text : "";
        public string GetTimerText()  => _timerText  != null ? _timerText.text  : "";

        private static void EnsureEventSystem()
        {
            if (FindObjectOfType<EventSystem>(true) != null) return;
            GameObject esGo = new GameObject("MCT443s_EventSystem");
            esGo.AddComponent<EventSystem>();
            esGo.AddComponent<StandaloneInputModule>();
        }

        private static GameObject CreateUiPanel(Transform parent, string name, Vector2 size, Vector2 anchor, Vector2 pivot, Vector2 anchoredPos, Color bgColor)
        {
            GameObject go = new GameObject(name);
            go.transform.SetParent(parent, false);
            RectTransform rt = go.AddComponent<RectTransform>();
            rt.anchorMin = anchor;
            rt.anchorMax = anchor;
            rt.pivot     = pivot;
            rt.sizeDelta = size;
            rt.anchoredPosition = anchoredPos;
            Image img = go.AddComponent<Image>();
            img.color = bgColor;
            img.raycastTarget = false;
            return go;
        }

        private static Text CreateUiText(Transform parent, string name, string content, Font font, int fontSize, TextAnchor align)
        {
            GameObject go = new GameObject(name);
            go.transform.SetParent(parent, false);
            RectTransform rt = go.AddComponent<RectTransform>();
            rt.anchorMin = Vector2.zero;
            rt.anchorMax = Vector2.one;
            rt.offsetMin = Vector2.zero;
            rt.offsetMax = Vector2.zero;

            Text txt = go.AddComponent<Text>();
            txt.font = font;
            txt.fontSize = fontSize;
            txt.alignment = align;
            txt.color = Color.white;
            txt.text = content;
            return txt;
        }

        private static Font LoadHudFont()
        {
            Font f = Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");
            if (f == null)
                f = Font.CreateDynamicFontFromOSFont("Arial", 16);
            return f;
        }

        private class ViewButtonTap : MonoBehaviour, IPointerDownHandler
        {
            public CameraRigSwitcher owner;
            public CameraMode mode;
            public void OnPointerDown(PointerEventData eventData)
            {
                if (owner != null) owner.SetMode(mode);
            }
        }
    }
}
