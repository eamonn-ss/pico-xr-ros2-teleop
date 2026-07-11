using System;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Sensor;

[DisallowMultipleComponent]
public class RosImageDisplayManager : MonoBehaviour
{
    public enum ImageDisplayMode
    {
        /// <summary>
        /// 图像窗口固定在头显视野中，头转到哪里图像跟到哪里。
        /// 适合调试，但容易遮挡真实场景。
        /// </summary>
        HeadLocked,

        /// <summary>
        /// 图像窗口启动时放在头显前方某个世界位置，之后固定在真实空间中。
        /// 最适合 PICO 透视 / MR 场景。
        /// </summary>
        WorldLocked,

        /// <summary>
        /// 图像窗口缓慢跟随头显，不会像 HeadLocked 那样死跟。
        /// 适合需要图像大致跟随但又不想强遮挡的场景。
        /// </summary>
        SoftFollow
    }

    [Header("ROS Settings")]
    [Tooltip("ROS 压缩图像话题，类型必须是 sensor_msgs/msg/CompressedImage")]
    public string rosTopic = "/camera/head/head_camera/color/image_raw/compressed";

    [Tooltip("运行 ros_tcp_endpoint 的电脑 IP")]
    public string rosIPAddress = "192.168.10.202";

    [Tooltip("ROS TCP Endpoint 端口，默认通常是 10000")]
    public int rosPort = 10000;

    [Tooltip("启动时是否读取 PlayerPrefs 中保存的 SavedIP")]
    public bool useSavedIP = true;

    [Header("Camera Settings")]
    [Tooltip("PICO Rig 内部的 Main Camera，建议手动拖入，不要依赖自动查找")]
    public Camera targetCamera;

    [Tooltip("如果 Target Camera 为空，是否自动使用 Camera.main")]
    public bool autoFindMainCamera = true;

    [Header("Display Toggle")]
    [Tooltip("启动后是否默认显示 ROS 相机画面")]
    public bool showImageOnStart = true;

    [Tooltip("当前是否显示 ROS 相机画面。运行时可通过 SetImageDisplayEnabled 或 ToggleImageDisplay 修改")]
    public bool imageDisplayEnabled = true;

    [Tooltip("隐藏画面时是否暂停图像解码。建议开启，可降低性能开销")]
    public bool pauseDecodeWhenHidden = true;

    [Header("MR Display Mode")]
    [Tooltip("图像窗口显示模式。PICO 透视场景推荐 WorldLocked。")]
    public ImageDisplayMode displayMode = ImageDisplayMode.WorldLocked;

    [Tooltip("是否在 Start 时根据当前头显位置初始化 WorldLocked 位置")]
    public bool initializeWorldPoseOnStart = true;

    [Tooltip("SoftFollow 模式下的跟随速度。数值越大跟随越快")]
    [Range(0.1f, 20f)]
    public float followSmooth = 3.0f;

    [Header("Quad Display Settings")]
    [Tooltip("Quad 距离相机的距离。PICO 透视场景建议 2.5 ~ 4.0")]
    public float quadDistance = 3.0f;

    [Tooltip("Quad 在相机局部坐标中的水平偏移。正数向右，负数向左")]
    public float quadOffsetX = 0.9f;

    [Tooltip("Quad 在相机局部坐标中的垂直偏移。正数向上，负数向下")]
    public float quadOffsetY = -0.35f;

    [Tooltip("Quad 在视野中的大小。透视场景建议 0.25 ~ 0.45")]
    [Range(0.05f, 1.5f)]
    public float quadScale = 0.4f;

    [Tooltip("图像宽高比。16:9 填 1.7778；4:3 填 1.3333；填 0 则使用相机宽高比")]
    public float fixedAspect = 1.7778f;

    [Tooltip("是否水平翻转画面")]
    public bool flipX = false;

    [Tooltip("是否垂直翻转画面。若图像上下颠倒则打开")]
    public bool flipY = false;

    [Tooltip("Quad Layer 名称。留空则使用 Default")]
    public string quadLayerName = "";

    [Header("Material Settings")]
    [Tooltip("使用 Unlit 材质，避免受场景光照影响")]
    public bool useUnlitMaterial = true;

    [Tooltip("是否启用透明显示。PICO 透视场景建议开启")]
    public bool enableTransparency = true;

    [Tooltip("图像透明度。1 为完全不透明，0.6~0.8 适合透视场景")]
    [Range(0.1f, 1.0f)]
    public float imageOpacity = 0.75f;

    [Tooltip("无图像时 Quad 的基础颜色")]
    public Color idleColor = new Color(0f, 0f, 0f, 0.35f);

    [Header("Decode Settings")]
    [Tooltip("最大图像解码帧率。PICO 真机建议 15~24")]
    [Range(1f, 60f)]
    public float maxDecodeFPS = 15f;

    [Tooltip("是否打印调试日志")]
    public bool enableDebugLog = true;

    [Tooltip("没有收到图像时，每隔几秒打印一次等待日志")]
    public float waitingLogInterval = 3f;

    private ROSConnection ros;

    private GameObject quadObject;
    private MeshRenderer quadRenderer;
    private Material quadMaterial;
    private Texture2D imageTexture;

    private byte[] latestImageBytes;
    private readonly object imageLock = new object();

    private bool subscribed = false;
    private bool hasReceivedImage = false;
    private bool firstImageDecoded = false;

    private float lastDecodeTime = 0f;
    private float lastWaitingLogTime = 0f;

    private bool worldPoseInitialized = false;
    private Vector3 worldLockedPosition;
    private Quaternion worldLockedRotation;

    private ImageDisplayMode lastDisplayMode;

    private static readonly int MainTexId = Shader.PropertyToID("_MainTex");
    private static readonly int BaseMapId = Shader.PropertyToID("_BaseMap");
    private static readonly int ColorId = Shader.PropertyToID("_Color");
    private static readonly int BaseColorId = Shader.PropertyToID("_BaseColor");
    private static readonly int SurfaceId = Shader.PropertyToID("_Surface");
    private static readonly int BlendId = Shader.PropertyToID("_Blend");
    private static readonly int SrcBlendId = Shader.PropertyToID("_SrcBlend");
    private static readonly int DstBlendId = Shader.PropertyToID("_DstBlend");
    private static readonly int ZWriteId = Shader.PropertyToID("_ZWrite");

    private void Start()
    {
        lastDisplayMode = displayMode;

        InitializeCamera();
        InitializeQuad();
        InitializeTexture();
        InitializeROS();

        SetImageDisplayEnabled(showImageOnStart);

        if (initializeWorldPoseOnStart && displayMode == ImageDisplayMode.WorldLocked)
        {
            ResetWorldLockedPose();
        }
    }

    private void Update()
    {
        if (targetCamera == null)
        {
            return;
        }

        if (lastDisplayMode != displayMode)
        {
            OnDisplayModeChanged();
        }

        if (imageDisplayEnabled)
        {
            UpdateQuadTransform();
        }

        if (imageDisplayEnabled || !pauseDecodeWhenHidden)
        {
            DecodeLatestImageIfNeeded();
        }

        PrintWaitingLogIfNeeded();
    }

    private void OnValidate()
    {
        quadDistance = Mathf.Max(0.1f, quadDistance);
        quadScale = Mathf.Max(0.01f, quadScale);
        maxDecodeFPS = Mathf.Max(1f, maxDecodeFPS);
        followSmooth = Mathf.Max(0.1f, followSmooth);
        imageOpacity = Mathf.Clamp(imageOpacity, 0.1f, 1.0f);

        if (quadMaterial != null)
        {
            ApplyMaterialTransparency();
            ApplyTextureFlip();
        }

        if (quadObject != null)
        {
            quadObject.SetActive(imageDisplayEnabled);
        }
    }

    private void OnDestroy()
    {
        CleanupRuntimeObjects();
    }

    private void InitializeCamera()
    {
        if (targetCamera == null && autoFindMainCamera)
        {
            targetCamera = Camera.main;
        }

        if (targetCamera == null)
        {
            Debug.LogError("[RosImageDisplayManager] 没有找到 Target Camera。请把 PICO Rig 内部的 Main Camera 手动拖到 Target Camera 字段。");
            enabled = false;
            return;
        }

        if (enableDebugLog)
        {
            Debug.Log($"[RosImageDisplayManager] 使用相机: {targetCamera.name}");
        }
    }

    private void InitializeQuad()
    {
        if (!enabled)
        {
            return;
        }

        quadObject = GameObject.CreatePrimitive(PrimitiveType.Quad);
        quadObject.name = "ROS_Compressed_Image_Quad";

        Collider col = quadObject.GetComponent<Collider>();
        if (col != null)
        {
            Destroy(col);
        }

        if (!string.IsNullOrWhiteSpace(quadLayerName))
        {
            int layer = LayerMask.NameToLayer(quadLayerName);
            if (layer >= 0)
            {
                quadObject.layer = layer;
            }
            else
            {
                Debug.LogWarning($"[RosImageDisplayManager] 找不到 Layer: {quadLayerName}，Quad 保持 Default Layer。");
            }
        }

        quadRenderer = quadObject.GetComponent<MeshRenderer>();
        quadRenderer.enabled = true;

        Shader shader = FindSuitableUnlitShader();
        if (shader == null)
        {
            Debug.LogError("[RosImageDisplayManager] 找不到可用的 Shader。请检查项目渲染管线。");
            enabled = false;
            return;
        }

        quadMaterial = new Material(shader);
        quadMaterial.name = "ROS_Image_Quad_Material";

        SetMaterialColor(idleColor);
        ApplyMaterialTransparency();

        quadRenderer.sharedMaterial = quadMaterial;

        UpdateQuadTransform();
        ApplyTextureFlip();

        if (enableDebugLog)
        {
            Debug.Log($"[RosImageDisplayManager] Quad 创建完成。DisplayMode = {displayMode}");
        }
    }

    private Shader FindSuitableUnlitShader()
    {
        if (!useUnlitMaterial)
        {
            Shader standard = Shader.Find("Standard");
            if (standard != null)
            {
                return standard;
            }
        }

        Shader shader = Shader.Find("Unlit/Transparent");
        if (shader != null)
        {
            return shader;
        }

        shader = Shader.Find("Universal Render Pipeline/Unlit");
        if (shader != null)
        {
            return shader;
        }

        shader = Shader.Find("Unlit/Texture");
        if (shader != null)
        {
            return shader;
        }

        shader = Shader.Find("Sprites/Default");
        if (shader != null)
        {
            return shader;
        }

        return Shader.Find("Standard");
    }

    private void InitializeTexture()
    {
        if (!enabled || quadMaterial == null)
        {
            return;
        }

        imageTexture = new Texture2D(2, 2, TextureFormat.RGBA32, false);
        imageTexture.name = "ROS_Compressed_Image_Texture";
        imageTexture.wrapMode = TextureWrapMode.Clamp;
        imageTexture.filterMode = FilterMode.Bilinear;

        SetMaterialTexture(imageTexture);
        SetMaterialColor(idleColor);
        ApplyMaterialTransparency();
        ApplyTextureFlip();
    }

    private void InitializeROS()
    {
        if (!enabled)
        {
            return;
        }

        if (useSavedIP)
        {
            string savedIP = PlayerPrefs.GetString("SavedIP", "");
            if (!string.IsNullOrWhiteSpace(savedIP))
            {
                rosIPAddress = savedIP;
                if (enableDebugLog)
                {
                    Debug.Log($"[RosImageDisplayManager] 使用 PlayerPrefs 保存的 ROS IP: {rosIPAddress}");
                }
            }
        }

        ros = ROSConnection.GetOrCreateInstance();
        ros.RosIPAddress = rosIPAddress;
        ros.RosPort = rosPort;

        ros.Subscribe<CompressedImageMsg>(rosTopic, OnCompressedImageReceived);
        subscribed = true;

        if (enableDebugLog)
        {
            Debug.Log($"[RosImageDisplayManager] 已订阅压缩图像话题: {rosTopic}");
            Debug.Log($"[RosImageDisplayManager] ROS 地址: {rosIPAddress}:{rosPort}");
        }
    }

    private void OnCompressedImageReceived(CompressedImageMsg msg)
    {
        if (msg == null || msg.data == null || msg.data.Length == 0)
        {
            return;
        }

        byte[] copiedBytes = new byte[msg.data.Length];
        Buffer.BlockCopy(msg.data, 0, copiedBytes, 0, msg.data.Length);

        lock (imageLock)
        {
            latestImageBytes = copiedBytes;
        }

        hasReceivedImage = true;
    }

    private void DecodeLatestImageIfNeeded()
    {
        if (!hasReceivedImage || imageTexture == null)
        {
            return;
        }

        float minInterval = 1.0f / Mathf.Max(1.0f, maxDecodeFPS);
        if (Time.unscaledTime - lastDecodeTime < minInterval)
        {
            return;
        }

        lastDecodeTime = Time.unscaledTime;

        byte[] imageBytes = null;

        lock (imageLock)
        {
            if (latestImageBytes != null)
            {
                imageBytes = latestImageBytes;
                latestImageBytes = null;
            }
        }

        if (imageBytes == null || imageBytes.Length == 0)
        {
            return;
        }

        try
        {
            bool ok = imageTexture.LoadImage(imageBytes, markNonReadable: false);

            if (!ok)
            {
                Debug.LogWarning("[RosImageDisplayManager] Texture2D.LoadImage 失败。请确认 ROS 图像是 jpg/png 格式的 CompressedImage。");
                return;
            }

            SetMaterialTexture(imageTexture);

            Color imageColor = Color.white;
            imageColor.a = enableTransparency ? imageOpacity : 1.0f;
            SetMaterialColor(imageColor);

            ApplyMaterialTransparency();
            ApplyTextureFlip();

            if (!firstImageDecoded)
            {
                firstImageDecoded = true;
                Debug.Log($"[RosImageDisplayManager] 第一帧图像解码成功，Texture Size = {imageTexture.width} x {imageTexture.height}");
            }
        }
        catch (Exception e)
        {
            Debug.LogWarning($"[RosImageDisplayManager] 图像解码异常: {e.Message}");
        }
    }

    private void UpdateQuadTransform()
    {
        if (quadObject == null || targetCamera == null)
        {
            return;
        }

        float fov = targetCamera.fieldOfView;
        float height = 2f * quadDistance * Mathf.Tan(fov * 0.5f * Mathf.Deg2Rad);

        float aspect = fixedAspect > 0.01f ? fixedAspect : targetCamera.aspect;
        float width = height * aspect;

        Vector3 scale = new Vector3(width * quadScale, height * quadScale, 1f);

        Vector3 localOffset = new Vector3(quadOffsetX, quadOffsetY, quadDistance);
        Vector3 desiredWorldPosition = targetCamera.transform.TransformPoint(localOffset);
        Quaternion desiredWorldRotation = targetCamera.transform.rotation;

        switch (displayMode)
        {
            case ImageDisplayMode.HeadLocked:
                ApplyHeadLockedTransform(localOffset, scale);
                break;

            case ImageDisplayMode.WorldLocked:
                ApplyWorldLockedTransform(desiredWorldPosition, desiredWorldRotation, scale);
                break;

            case ImageDisplayMode.SoftFollow:
                ApplySoftFollowTransform(desiredWorldPosition, desiredWorldRotation, scale);
                break;
        }
    }

    private void ApplyHeadLockedTransform(Vector3 localOffset, Vector3 scale)
    {
        if (quadObject.transform.parent != targetCamera.transform)
        {
            quadObject.transform.SetParent(targetCamera.transform, false);
        }

        quadObject.transform.localPosition = localOffset;
        quadObject.transform.localRotation = Quaternion.identity;
        quadObject.transform.localScale = scale;
    }

    private void ApplyWorldLockedTransform(Vector3 desiredWorldPosition, Quaternion desiredWorldRotation, Vector3 scale)
    {
        if (!worldPoseInitialized)
        {
            worldLockedPosition = desiredWorldPosition;
            worldLockedRotation = desiredWorldRotation;
            worldPoseInitialized = true;

            quadObject.transform.SetParent(null, true);

            if (enableDebugLog)
            {
                Debug.Log("[RosImageDisplayManager] WorldLocked 位置已初始化。");
            }
        }

        if (quadObject.transform.parent != null)
        {
            quadObject.transform.SetParent(null, true);
        }

        quadObject.transform.position = worldLockedPosition;
        quadObject.transform.rotation = worldLockedRotation;
        quadObject.transform.localScale = scale;
    }

    private void ApplySoftFollowTransform(Vector3 desiredWorldPosition, Quaternion desiredWorldRotation, Vector3 scale)
    {
        if (quadObject.transform.parent != null)
        {
            quadObject.transform.SetParent(null, true);
        }

        if (!worldPoseInitialized)
        {
            quadObject.transform.position = desiredWorldPosition;
            quadObject.transform.rotation = desiredWorldRotation;
            worldPoseInitialized = true;
        }

        float t = Time.deltaTime * followSmooth;

        quadObject.transform.position = Vector3.Lerp(
            quadObject.transform.position,
            desiredWorldPosition,
            t
        );

        quadObject.transform.rotation = Quaternion.Slerp(
            quadObject.transform.rotation,
            desiredWorldRotation,
            t
        );

        quadObject.transform.localScale = scale;
    }

    private void OnDisplayModeChanged()
    {
        worldPoseInitialized = false;
        lastDisplayMode = displayMode;

        if (enableDebugLog)
        {
            Debug.Log($"[RosImageDisplayManager] DisplayMode 已切换为: {displayMode}");
        }
    }

    [ContextMenu("Reset World Locked Pose")]
    public void ResetWorldLockedPose()
    {
        if (quadObject == null || targetCamera == null)
        {
            return;
        }

        Vector3 localOffset = new Vector3(quadOffsetX, quadOffsetY, quadDistance);
        worldLockedPosition = targetCamera.transform.TransformPoint(localOffset);
        worldLockedRotation = targetCamera.transform.rotation;
        worldPoseInitialized = true;

        if (quadObject.transform.parent != null)
        {
            quadObject.transform.SetParent(null, true);
        }

        quadObject.transform.position = worldLockedPosition;
        quadObject.transform.rotation = worldLockedRotation;

        if (enableDebugLog)
        {
            Debug.Log("[RosImageDisplayManager] 已重置 WorldLocked 图像窗口位置。");
        }
    }

    private void ApplyTextureFlip()
    {
        if (quadMaterial == null)
        {
            return;
        }

        Vector2 scale = new Vector2(flipX ? -1f : 1f, flipY ? -1f : 1f);
        Vector2 offset = new Vector2(flipX ? 1f : 0f, flipY ? 1f : 0f);

        quadMaterial.mainTextureScale = scale;
        quadMaterial.mainTextureOffset = offset;

        if (quadMaterial.HasProperty(MainTexId))
        {
            quadMaterial.SetTextureScale(MainTexId, scale);
            quadMaterial.SetTextureOffset(MainTexId, offset);
        }

        if (quadMaterial.HasProperty(BaseMapId))
        {
            quadMaterial.SetTextureScale(BaseMapId, scale);
            quadMaterial.SetTextureOffset(BaseMapId, offset);
        }
    }

    private void ApplyMaterialTransparency()
    {
        if (quadMaterial == null)
        {
            return;
        }

        float alpha = enableTransparency ? imageOpacity : 1.0f;

        Color currentColor = Color.white;

        if (quadMaterial.HasProperty(ColorId))
        {
            currentColor = quadMaterial.GetColor(ColorId);
            currentColor.a = alpha;
            quadMaterial.SetColor(ColorId, currentColor);
        }

        if (quadMaterial.HasProperty(BaseColorId))
        {
            currentColor = quadMaterial.GetColor(BaseColorId);
            currentColor.a = alpha;
            quadMaterial.SetColor(BaseColorId, currentColor);
        }

        if (enableTransparency)
        {
            ConfigureTransparentMaterial();
        }
        else
        {
            ConfigureOpaqueMaterial();
        }
    }

    private void ConfigureTransparentMaterial()
    {
        if (quadMaterial.HasProperty(SrcBlendId))
        {
            quadMaterial.SetInt(SrcBlendId, (int)UnityEngine.Rendering.BlendMode.SrcAlpha);
        }

        if (quadMaterial.HasProperty(DstBlendId))
        {
            quadMaterial.SetInt(DstBlendId, (int)UnityEngine.Rendering.BlendMode.OneMinusSrcAlpha);
        }

        if (quadMaterial.HasProperty(ZWriteId))
        {
            quadMaterial.SetInt(ZWriteId, 0);
        }

        if (quadMaterial.HasProperty(SurfaceId))
        {
            quadMaterial.SetFloat(SurfaceId, 1f);
        }

        if (quadMaterial.HasProperty(BlendId))
        {
            quadMaterial.SetFloat(BlendId, 0f);
        }

        quadMaterial.DisableKeyword("_ALPHATEST_ON");
        quadMaterial.EnableKeyword("_ALPHABLEND_ON");
        quadMaterial.DisableKeyword("_ALPHAPREMULTIPLY_ON");
        quadMaterial.EnableKeyword("_SURFACE_TYPE_TRANSPARENT");

        quadMaterial.renderQueue = (int)UnityEngine.Rendering.RenderQueue.Transparent;
    }

    private void ConfigureOpaqueMaterial()
    {
        if (quadMaterial.HasProperty(SrcBlendId))
        {
            quadMaterial.SetInt(SrcBlendId, (int)UnityEngine.Rendering.BlendMode.One);
        }

        if (quadMaterial.HasProperty(DstBlendId))
        {
            quadMaterial.SetInt(DstBlendId, (int)UnityEngine.Rendering.BlendMode.Zero);
        }

        if (quadMaterial.HasProperty(ZWriteId))
        {
            quadMaterial.SetInt(ZWriteId, 1);
        }

        if (quadMaterial.HasProperty(SurfaceId))
        {
            quadMaterial.SetFloat(SurfaceId, 0f);
        }

        quadMaterial.DisableKeyword("_ALPHATEST_ON");
        quadMaterial.DisableKeyword("_ALPHABLEND_ON");
        quadMaterial.DisableKeyword("_ALPHAPREMULTIPLY_ON");
        quadMaterial.DisableKeyword("_SURFACE_TYPE_TRANSPARENT");

        quadMaterial.renderQueue = (int)UnityEngine.Rendering.RenderQueue.Geometry;
    }

    private void SetMaterialTexture(Texture texture)
    {
        if (quadMaterial == null || texture == null)
        {
            return;
        }

        quadMaterial.mainTexture = texture;

        if (quadMaterial.HasProperty(MainTexId))
        {
            quadMaterial.SetTexture(MainTexId, texture);
        }

        if (quadMaterial.HasProperty(BaseMapId))
        {
            quadMaterial.SetTexture(BaseMapId, texture);
        }
    }

    private void SetMaterialColor(Color color)
    {
        if (quadMaterial == null)
        {
            return;
        }

        Color finalColor = color;

        if (enableTransparency)
        {
            finalColor.a = Mathf.Min(finalColor.a, imageOpacity);
        }
        else
        {
            finalColor.a = 1.0f;
        }

        if (quadMaterial.HasProperty(ColorId))
        {
            quadMaterial.SetColor(ColorId, finalColor);
        }

        if (quadMaterial.HasProperty(BaseColorId))
        {
            quadMaterial.SetColor(BaseColorId, finalColor);
        }
    }

    private void PrintWaitingLogIfNeeded()
    {
        if (!enableDebugLog || hasReceivedImage)
        {
            return;
        }

        if (Time.unscaledTime - lastWaitingLogTime < waitingLogInterval)
        {
            return;
        }

        lastWaitingLogTime = Time.unscaledTime;
        Debug.Log($"[RosImageDisplayManager] 等待 ROS 图像中：{rosTopic}");
    }

    private void CleanupRuntimeObjects()
    {
        if (imageTexture != null)
        {
            Destroy(imageTexture);
            imageTexture = null;
        }

        if (quadMaterial != null)
        {
            Destroy(quadMaterial);
            quadMaterial = null;
        }

        if (quadObject != null)
        {
            Destroy(quadObject);
            quadObject = null;
        }
    }

    public void SetROSIPAddress(string ip)
    {
        if (string.IsNullOrWhiteSpace(ip))
        {
            Debug.LogWarning("[RosImageDisplayManager] 输入 IP 为空，未更新。");
            return;
        }

        rosIPAddress = ip;
        PlayerPrefs.SetString("SavedIP", ip);
        PlayerPrefs.Save();

        if (ros != null)
        {
            ros.RosIPAddress = rosIPAddress;
            ros.RosPort = rosPort;
        }

        Debug.Log($"[RosImageDisplayManager] ROS IP 已更新为: {rosIPAddress}");
    }

    public void SetImageDisplayEnabled(bool enabled)
    {
        imageDisplayEnabled = enabled;

        if (quadObject != null)
        {
            quadObject.SetActive(enabled);
        }

        if (enableDebugLog)
        {
            Debug.Log($"[RosImageDisplayManager] ROS 相机画面显示状态: {(enabled ? "显示" : "隐藏")}");
        }
    }

    public void ToggleImageDisplay()
    {
        SetImageDisplayEnabled(!imageDisplayEnabled);
    }

    public bool IsImageDisplayEnabled()
    {
        return imageDisplayEnabled;
    }

    public void SetQuadVisible(bool visible)
    {
        SetImageDisplayEnabled(visible);
    }

    public void SetDisplayModeHeadLocked()
    {
        displayMode = ImageDisplayMode.HeadLocked;
        worldPoseInitialized = false;
    }

    public void SetDisplayModeWorldLocked()
    {
        displayMode = ImageDisplayMode.WorldLocked;
        worldPoseInitialized = false;
    }

    public void SetDisplayModeSoftFollow()
    {
        displayMode = ImageDisplayMode.SoftFollow;
        worldPoseInitialized = false;
    }

    public void SetImageOpacity(float opacity)
    {
        imageOpacity = Mathf.Clamp(opacity, 0.1f, 1.0f);
        ApplyMaterialTransparency();
    }

    public GameObject GetQuadObject()
    {
        return quadObject;
    }

    public bool HasReceivedImage()
    {
        return hasReceivedImage;
    }

    public bool HasDecodedFirstImage()
    {
        return firstImageDecoded;
    }

    public bool IsSubscribed()
    {
        return subscribed;
    }
}
