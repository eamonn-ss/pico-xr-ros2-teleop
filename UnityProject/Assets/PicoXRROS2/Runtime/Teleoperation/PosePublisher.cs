using System;
using UnityEngine;
using UnityEngine.XR;
using UnityEngine.UI;
using TMPro;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Geometry;
using RosMessageTypes.Std;
using RosMessageTypes.BetaInterface;

/// <summary>
/// PICO / XR 头显与左右手柄位姿发布到 ROS。
///
/// 推荐挂载对象：PosePublisherObject
///
/// 推荐绑定：
/// Head Transform            = PICO Video Seethrough XR Origin / Camera Offset / Main Camera
/// Left Controller Transform = PICO Video Seethrough XR Origin / Camera Offset / Left Controller
/// Right Controller Transform= PICO Video Seethrough XR Origin / Camera Offset / Right Controller
///
/// 默认行为：
/// 1. 头显 /head_pose 始终发布 PoseStamped。
/// 2. 左手柄按 MENU 完成校准。
/// 3. 左手柄 PrimaryButton 切换左手柄发布。
/// 4. 右手柄 PrimaryButton 切换右手柄发布。
/// 5. GripButton 按住时 gripper_state = "closed"，松开为 "open"。
///
/// 坐标系约定：
/// Unity / XR: X=右, Y=上, Z=前
/// Robot / ROS: X=前, Y=左, Z=上
/// 映射：robot_x = unity_z, robot_y = -unity_x, robot_z = unity_y
/// </summary>
[DisallowMultipleComponent]
public class PosePublisher : MonoBehaviour
{
    [Header("Transforms - 必须绑定")]
    [Tooltip("PICO Rig 内部 Main Camera")]
    public Transform headTransform;

    [Tooltip("PICO Rig 内部 Left Controller")]
    public Transform leftControllerTransform;

    [Tooltip("PICO Rig 内部 Right Controller")]
    public Transform rightControllerTransform;

    [Header("ROS Topics")]
    public string headTopic = "/head_pose";
    public string leftTopic = "/left_pose";
    public string rightTopic = "/right_pose";

    [Tooltip("ROS Header frame_id")]
    public string frameId = "robot_base";

    [Header("ROS Connection")]
    public string rosIP = "192.168.10.202";
    public ushort rosPort = 10000;

    [Tooltip("启动时读取 PlayerPrefs[SavedIP]")]
    public bool useSavedIP = true;

    [Tooltip("启动时主动调用 ros.Connect。若项目中已有统一 ROSConnection 管理器，可关闭。")]
    public bool connectOnStart = true;

    [Header("Publish Rate")]
    [Tooltip("PICO + WiFi + ROS TCP 初始建议 30Hz，稳定后可调到 50/60Hz")]
    [Range(1f, 120f)]
    public float publishFrequency = 30f;

    [Header("Publish Switch")]
    [Tooltip("头显位姿是否始终发布")]
    public bool publishHeadAlways = true;

    [Tooltip("左右手柄是否必须校准后才能激活发布")]
    public bool requireCalibrationForControllers = true;

    [Tooltip("调试时可打开：不需要按按钮，直接发布左手柄")]
    public bool forcePublishLeft = false;

    [Tooltip("调试时可打开：不需要按按钮，直接发布右手柄")]
    public bool forcePublishRight = false;

    [Header("Calibration")]
    [Tooltip("校准时左右手柄在机器人基坐标系中的初始位置：左手")]
    public Vector3 leftRobotOffset = new Vector3(0.45028f, 0.34615f, 0.23916f);

    [Tooltip("校准时左右手柄在机器人基坐标系中的初始位置：右手")]
    public Vector3 rightRobotOffset = new Vector3(0.45028f, -0.34615f, 0.23916f);

    [Tooltip("头显校准后的机器人基坐标偏移。一般保持 0，除非 ROS 端需要头显相对机器人基座的绝对位置。")]
    public Vector3 headRobotOffset = Vector3.zero;

    [Tooltip("Unity 位移映射到机器人位移后的缩放。默认 1:1。")]
    public Vector3 positionScale = Vector3.one;

    [Tooltip("发布到 ROS 前额外叠加的旋转修正。若机械臂末端姿态方向不对，可先调这里。")]
    public Vector3 eulerRotationCorrection = new Vector3(180f, 0f, 0f);

    [Header("Input Buttons")]
    [Tooltip("校准按钮：默认左手柄 menuButton")]
    public bool useLeftMenuButtonForCalibration = true;

    [Tooltip("左手柄激活按钮：默认 left primaryButton")]
    public bool usePrimaryButtonToToggleLeft = true;

    [Tooltip("右手柄激活按钮：默认 right primaryButton")]
    public bool usePrimaryButtonToToggleRight = true;

    [Header("UI Display")]
    [Tooltip("二选一：推荐拖入 TextMeshProUGUI")]
    public TextMeshProUGUI statusTextTMP;

    [Tooltip("二选一：Legacy Text")]
    public Text statusTextLegacy;

    [Header("Debug")]
    public bool enableDebugLog = true;

    [Tooltip("设备无效时，每隔几秒输出一次日志")]
    public float deviceLogInterval = 3f;

    private ROSConnection ros;
    private float publishInterval = 1f / 30f;
    private float lastPublishTime = -999f;
    private float lastDeviceLogTime = -999f;

    private InputDevice leftDevice;
    private InputDevice rightDevice;
    private InputDevice headDevice;

    private bool sendLeft = false;
    private bool sendRight = false;

    private bool leftGripperClosed = false;
    private bool rightGripperClosed = false;

    private bool hasCalibrated = false;

    private bool prevCalibButton = false;
    private bool prevLeftPrimary = false;
    private bool prevRightPrimary = false;

    private Vector3 headCalibUnityPos;
    private Quaternion headCalibUnityRot;

    private Vector3 leftCalibUnityPos;
    private Quaternion leftCalibUnityRot;

    private Vector3 rightCalibUnityPos;
    private Quaternion rightCalibUnityRot;

    private const string SavedIPKey = "SavedIP";

    private void Start()
    {
        LoadSavedIP();
        ValidateTransforms();
        SetupROS();
        ReacquireXRDevices(forceLog: true);
        SetupStatusText();

        publishInterval = 1f / Mathf.Max(1f, publishFrequency);

        UpdateStatusDisplay();
    }

    private void Update()
    {
        publishInterval = 1f / Mathf.Max(1f, publishFrequency);

        ReacquireXRDevices(forceLog: false);
        UpdateButtonStates();
        UpdateStatusDisplay();

        if (Time.time - lastPublishTime < publishInterval)
        {
            return;
        }

        lastPublishTime = Time.time;
        PublishTick();
    }

    private void LoadSavedIP()
    {
        if (!useSavedIP)
        {
            return;
        }

        string savedIP = PlayerPrefs.GetString(SavedIPKey, "");
        if (!string.IsNullOrWhiteSpace(savedIP))
        {
            rosIP = savedIP;
            if (enableDebugLog)
            {
                Debug.Log($"[PosePublisher] 使用 PlayerPrefs 保存的 ROS IP: {rosIP}");
            }
        }
    }

    private void ValidateTransforms()
    {
        if (headTransform == null)
        {
            Debug.LogError("[PosePublisher] Head Transform 未绑定。请拖入 PICO Rig 内部 Main Camera。");
        }

        if (leftControllerTransform == null)
        {
            Debug.LogError("[PosePublisher] Left Controller Transform 未绑定。请拖入 PICO Rig 内部 Left Controller。");
        }

        if (rightControllerTransform == null)
        {
            Debug.LogError("[PosePublisher] Right Controller Transform 未绑定。请拖入 PICO Rig 内部 Right Controller。");
        }
    }

    private void SetupROS()
    {
        ros = ROSConnection.GetOrCreateInstance();
        ros.RosIPAddress = rosIP;
        ros.RosPort = rosPort;

        if (connectOnStart)
        {
            ros.Connect(rosIP, rosPort);
        }

        ros.RegisterPublisher<PoseStampedMsg>(headTopic);
        ros.RegisterPublisher<GripperPoseStampedMsg>(leftTopic);
        ros.RegisterPublisher<GripperPoseStampedMsg>(rightTopic);

        if (enableDebugLog)
        {
            Debug.Log($"[PosePublisher] ROS: {rosIP}:{rosPort}");
            Debug.Log($"[PosePublisher] Registered topics: {headTopic}, {leftTopic}, {rightTopic}");
        }
    }

    private void SetupStatusText()
    {
        if (statusTextTMP == null && statusTextLegacy == null)
        {
            if (enableDebugLog)
            {
                Debug.LogWarning("[PosePublisher] 未绑定状态 Text。不会影响 ROS 发布。");
            }
            return;
        }

        if (statusTextLegacy != null)
        {
            statusTextLegacy.supportRichText = true;
            if (statusTextLegacy.font == null)
            {
                Debug.LogWarning("[PosePublisher] Legacy Text 未设置 Font，可能不显示文字。");
            }
            if (statusTextLegacy.color.a < 0.01f)
            {
                statusTextLegacy.color = Color.white;
            }
        }
    }

    private void ReacquireXRDevices(bool forceLog)
    {
        bool changed = false;

        if (!headDevice.isValid)
        {
            headDevice = InputDevices.GetDeviceAtXRNode(XRNode.Head);
            changed = true;
        }

        if (!leftDevice.isValid)
        {
            leftDevice = InputDevices.GetDeviceAtXRNode(XRNode.LeftHand);
            changed = true;
        }

        if (!rightDevice.isValid)
        {
            rightDevice = InputDevices.GetDeviceAtXRNode(XRNode.RightHand);
            changed = true;
        }

        if (!enableDebugLog)
        {
            return;
        }

        if (!forceLog && !changed && Time.time - lastDeviceLogTime < deviceLogInterval)
        {
            return;
        }

        if (forceLog || Time.time - lastDeviceLogTime >= deviceLogInterval)
        {
            lastDeviceLogTime = Time.time;

            if (!headDevice.isValid || !leftDevice.isValid || !rightDevice.isValid)
            {
                Debug.LogWarning(
                    $"[PosePublisher] XR Device 状态：Head={headDevice.isValid}, Left={leftDevice.isValid}, Right={rightDevice.isValid}。" +
                    "如果手柄按钮无反应，先确认 PICO 手柄已连接并被 XR Input System 识别。"
                );
            }
        }
    }

    private void UpdateButtonStates()
    {
        bool calibButton = false;
        bool leftPrimary = false;
        bool rightPrimary = false;

        if (useLeftMenuButtonForCalibration && leftDevice.isValid)
        {
            leftDevice.TryGetFeatureValue(CommonUsages.menuButton, out calibButton);
        }

        if (calibButton && !prevCalibButton)
        {
            Calibrate();
        }
        prevCalibButton = calibButton;

        if (leftDevice.isValid)
        {
            leftDevice.TryGetFeatureValue(CommonUsages.gripButton, out leftGripperClosed);

            if (usePrimaryButtonToToggleLeft)
            {
                leftDevice.TryGetFeatureValue(CommonUsages.primaryButton, out leftPrimary);
            }
        }

        if (rightDevice.isValid)
        {
            rightDevice.TryGetFeatureValue(CommonUsages.gripButton, out rightGripperClosed);

            if (usePrimaryButtonToToggleRight)
            {
                rightDevice.TryGetFeatureValue(CommonUsages.primaryButton, out rightPrimary);
            }
        }

        if (leftPrimary && !prevLeftPrimary)
        {
            if (!requireCalibrationForControllers || hasCalibrated)
            {
                sendLeft = !sendLeft;
                Debug.Log($"[PosePublisher] 左手柄发布: {(sendLeft ? "ON" : "OFF")}");
            }
            else
            {
                Debug.LogWarning("[PosePublisher] 左手柄未激活：请先按左手柄 Menu 完成校准。");
            }
        }

        if (rightPrimary && !prevRightPrimary)
        {
            if (!requireCalibrationForControllers || hasCalibrated)
            {
                sendRight = !sendRight;
                Debug.Log($"[PosePublisher] 右手柄发布: {(sendRight ? "ON" : "OFF")}");
            }
            else
            {
                Debug.LogWarning("[PosePublisher] 右手柄未激活：请先按左手柄 Menu 完成校准。");
            }
        }

        prevLeftPrimary = leftPrimary;
        prevRightPrimary = rightPrimary;
    }

    [ContextMenu("Calibrate Now")]
    public void Calibrate()
    {
        if (headTransform == null || leftControllerTransform == null || rightControllerTransform == null)
        {
            Debug.LogError("[PosePublisher] 校准失败：Head / Left / Right Transform 有未绑定字段。");
            return;
        }

        headCalibUnityPos = headTransform.position;
        headCalibUnityRot = headTransform.rotation;

        leftCalibUnityPos = leftControllerTransform.position;
        leftCalibUnityRot = leftControllerTransform.rotation;

        rightCalibUnityPos = rightControllerTransform.position;
        rightCalibUnityRot = rightControllerTransform.rotation;

        hasCalibrated = true;

        Debug.Log(
            "[PosePublisher] 校准完成。" +
            $"\nHead={headCalibUnityPos}, Left={leftCalibUnityPos}, Right={rightCalibUnityPos}"
        );
    }

    private void PublishTick()
    {
        if (ros == null)
        {
            return;
        }

        if (publishHeadAlways && headTransform != null)
        {
            PoseMsg headPose = hasCalibrated
                ? BuildCalibratedHeadPose(headTransform)
                : BuildRawPose(headTransform);

            PublishPoseStamped(headTopic, headPose);
        }

        bool shouldPublishLeft = forcePublishLeft || sendLeft;
        bool shouldPublishRight = forcePublishRight || sendRight;

        if (shouldPublishLeft && leftControllerTransform != null)
        {
            PoseMsg leftPose = hasCalibrated
                ? BuildCalibratedControllerPose(leftControllerTransform, leftCalibUnityPos, leftCalibUnityRot, leftRobotOffset)
                : BuildRawPose(leftControllerTransform);

            PublishGripperPose(leftTopic, leftPose, leftGripperClosed ? "closed" : "open");
        }

        if (shouldPublishRight && rightControllerTransform != null)
        {
            PoseMsg rightPose = hasCalibrated
                ? BuildCalibratedControllerPose(rightControllerTransform, rightCalibUnityPos, rightCalibUnityRot, rightRobotOffset)
                : BuildRawPose(rightControllerTransform);

            PublishGripperPose(rightTopic, rightPose, rightGripperClosed ? "closed" : "open");
        }
    }

    private PoseMsg BuildRawPose(Transform t)
    {
        Vector3 posRobot = UnityPositionToRobot(t.position);
        Quaternion rotRobot = UnityRotationToRobot(t.rotation);
        rotRobot = Quaternion.Euler(eulerRotationCorrection) * rotRobot;

        return ToPoseMsg(posRobot, rotRobot);
    }

    private PoseMsg BuildCalibratedHeadPose(Transform t)
    {
        Vector3 deltaUnity = t.position - headCalibUnityPos;
        Vector3 deltaRobot = ScaleRobotVector(UnityVectorToRobot(deltaUnity));
        Vector3 posRobot = headRobotOffset + deltaRobot;

        Quaternion relativeUnityRot = t.rotation * Quaternion.Inverse(headCalibUnityRot);
        Quaternion rotRobot = UnityRotationToRobot(relativeUnityRot);
        rotRobot = Quaternion.Euler(eulerRotationCorrection) * rotRobot;

        return ToPoseMsg(posRobot, rotRobot);
    }

    private PoseMsg BuildCalibratedControllerPose(
        Transform current,
        Vector3 calibUnityPos,
        Quaternion calibUnityRot,
        Vector3 robotOffset)
    {
        Vector3 deltaUnity = current.position - calibUnityPos;
        Vector3 deltaRobot = ScaleRobotVector(UnityVectorToRobot(deltaUnity));
        Vector3 posRobot = robotOffset + deltaRobot;

        Quaternion relativeUnityRot = current.rotation * Quaternion.Inverse(calibUnityRot);
        Quaternion rotRobot = UnityRotationToRobot(relativeUnityRot);
        rotRobot = Quaternion.Euler(eulerRotationCorrection) * rotRobot;

        return ToPoseMsg(posRobot, rotRobot);
    }

    private Vector3 ScaleRobotVector(Vector3 v)
    {
        return new Vector3(
            v.x * positionScale.x,
            v.y * positionScale.y,
            v.z * positionScale.z
        );
    }

    /// <summary>
    /// Unity 位置直接转机器人位置。
    /// Unity: X=右, Y=上, Z=前
    /// Robot: X=前, Y=左, Z=上
    /// </summary>
    private static Vector3 UnityPositionToRobot(Vector3 unityPosition)
    {
        return new Vector3(
            unityPosition.z,
            -unityPosition.x,
            unityPosition.y
        );
    }

    /// <summary>
    /// Unity 位移向量转机器人位移向量。
    /// </summary>
    private static Vector3 UnityVectorToRobot(Vector3 unityVector)
    {
        return new Vector3(
            unityVector.z,
            -unityVector.x,
            unityVector.y
        );
    }

    /// <summary>
    /// 将 Unity 中的旋转方向转换到机器人坐标系。
    /// 做法：转换 forward/up 两个方向向量，然后在目标坐标系中重建 Quaternion。
    /// </summary>
    private static Quaternion UnityRotationToRobot(Quaternion unityRotation)
    {
        Vector3 robotForward = UnityVectorToRobot(unityRotation * Vector3.forward);
        Vector3 robotUp = UnityVectorToRobot(unityRotation * Vector3.up);

        if (robotForward.sqrMagnitude < 1e-8f || robotUp.sqrMagnitude < 1e-8f)
        {
            return Quaternion.identity;
        }

        return Quaternion.LookRotation(robotForward.normalized, robotUp.normalized);
    }

    private PoseMsg ToPoseMsg(Vector3 position, Quaternion rotation)
    {
        PoseMsg pose = new PoseMsg();

        pose.position = new PointMsg();
        pose.position.x = position.x;
        pose.position.y = position.y;
        pose.position.z = position.z;

        pose.orientation = new QuaternionMsg();
        pose.orientation.x = rotation.x;
        pose.orientation.y = rotation.y;
        pose.orientation.z = rotation.z;
        pose.orientation.w = rotation.w;

        return pose;
    }

    private HeaderMsg BuildHeader()
    {
        HeaderMsg header = new HeaderMsg();
        header.frame_id = frameId;
        FillStamp(header);
        return header;
    }

    private static void FillStamp(HeaderMsg header)
    {
        DateTime epochStart = new DateTime(1970, 1, 1, 0, 0, 0, DateTimeKind.Utc);
        TimeSpan timeSinceEpoch = DateTime.UtcNow - epochStart;

        header.stamp.sec = (int)timeSinceEpoch.TotalSeconds;
        header.stamp.nanosec = (uint)((timeSinceEpoch.Ticks % TimeSpan.TicksPerSecond) * 100);
    }

    private void PublishPoseStamped(string topic, PoseMsg pose)
    {
        PoseStampedMsg msg = new PoseStampedMsg();
        msg.header = BuildHeader();
        msg.pose = pose;

        ros.Publish(topic, msg);
    }

    private void PublishGripperPose(string topic, PoseMsg pose, string gripperState)
    {
        GripperPoseStampedMsg msg = new GripperPoseStampedMsg();
        msg.header = BuildHeader();
        msg.pose = pose;
        msg.gripper_state = gripperState;

        ros.Publish(topic, msg);
    }

    private void UpdateStatusDisplay()
    {
        //string calibrated = hasCalibrated ? "<color=green>已校准</color>" : "<color=red>未校准</color>";
        //string left = (forcePublishLeft || sendLeft) ? "<color=green>发布中</color>" : "<color=red>未发布</color>";
        //string right = (forcePublishRight || sendRight) ? "<color=green>发布中</color>" : "<color=red>未发布</color>";
        //string leftGrip = leftGripperClosed ? "closed" : "open";
        //string rightGrip = rightGripperClosed ? "closed" : "open";

        //string text =
        //    $"PosePublisher\n" +
        //    $"校准状态: {calibrated}\n" +
        //    $"左手柄: {left} / Grip={leftGrip}\n" +
        //    $"右手柄: {right} / Grip={rightGrip}\n" +
        //    $"ROS: {rosIP}:{rosPort}\n" +
       //     $"提示: 左手柄 Menu 校准；左右 PrimaryButton 切换发布。";

	string calibrated = hasCalibrated ? "<color=green>Calibrated</color>" : "<color=red>Not Calibrated</color>";
	string left = (forcePublishLeft || sendLeft) ? "<color=green>Publishing</color>" : "<color=red>Stopped</color>";
	string right = (forcePublishRight || sendRight) ? "<color=green>Publishing</color>" : "<color=red>Stopped</color>";
   	string leftGrip = leftGripperClosed ? "closed" : "open";
        string rightGrip = rightGripperClosed ? "closed" : "open";
	string text =
	    $"PosePublisher\n" +
	    $"Calibration: {calibrated}\n" +
	    $"Left: {left} / Grip={leftGrip}\n" +
	    $"Right: {right} / Grip={rightGrip}\n" +
	    $"ROS: {rosIP}:{rosPort}\n" +
	    $"Tip: Left Menu = Calibrate; PrimaryButton = Toggle Publish.";
        if (statusTextTMP != null)
        {
            statusTextTMP.text = text;
        }
        else if (statusTextLegacy != null)
        {
            statusTextLegacy.text = text;
        }
    }

    public void SetROSIPAddress(string ip)
    {
        if (string.IsNullOrWhiteSpace(ip))
        {
            Debug.LogWarning("[PosePublisher] 输入 IP 为空，未更新。");
            return;
        }

        rosIP = ip;
        PlayerPrefs.SetString(SavedIPKey, ip);
        PlayerPrefs.Save();

        if (ros != null)
        {
            ros.RosIPAddress = rosIP;
            ros.RosPort = rosPort;
        }

        Debug.Log($"[PosePublisher] ROS IP 已更新为: {rosIP}");
    }

    public bool HasCalibrated()
    {
        return hasCalibrated;
    }

    public void SetLeftPublishing(bool enabled)
    {
        sendLeft = enabled;
    }

    public void SetRightPublishing(bool enabled)
    {
        sendRight = enabled;
    }
}
