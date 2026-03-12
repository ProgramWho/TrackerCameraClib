#pragma once
#pragma execution_character_set("utf-8")

#include <QObject>
#include <QImage>
#include <QThread>
#include <QMutex>
#include <opencv2/opencv.hpp>
#include <memory>
#include <vector>
#include <string>

// 前置声明，避免在头文件中包含海康SDK头文件
struct _MV_CC_DEVICE_INFO_;
typedef struct _MV_CC_DEVICE_INFO_ MV_CC_DEVICE_INFO;
struct _MV_CC_DEVICE_INFO_LIST_;
typedef struct _MV_CC_DEVICE_INFO_LIST_ MV_CC_DEVICE_INFO_LIST;
struct _MV_FRAME_OUT_;
typedef struct _MV_FRAME_OUT_ MV_FRAME_OUT;

namespace Hardware {

/**
 * @brief 相机设备信息
 */
struct CameraDeviceInfo {
    std::string serialNumber;    // 序列号
    std::string modelName;       // 型号名称
    std::string userDefinedName; // 用户自定义名称
    std::string ipAddress;       // IP地址（GigE相机）
    int deviceIndex;             // 设备索引
    bool isAccessible;           // 是否可访问
};

/**
 * @brief 相机参数配置
 */
struct CameraParameters {
    int width = 0;               // 图像宽度
    int height = 0;              // 图像高度
    float exposureTime = 10000;  // 曝光时间（微秒）
    float gain = 0;              // 增益
    int pixelFormat = 0;         // 像素格式
    float frameRate = 30;        // 帧率
    
    // 触发模式
    bool triggerMode = false;    // 是否启用触发模式
    int triggerSource = 0;       // 触发源
};

/**
 * @brief 海康威视相机控制模块
 * 
 * 功能：
 * 1. 相机枚举和连接管理
 * 2. 图像采集（连续采集和单帧采集）
 * 3. 相机参数设置
 * 4. 图像格式转换（海康格式 -> OpenCV Mat）
 */
class CameraModule : public QObject
{
    Q_OBJECT

public:
    explicit CameraModule(QObject* parent = nullptr);
    ~CameraModule();

    // ========== 静态初始化函数 ==========
    /**
     * @brief 初始化SDK（程序启动时调用一次）
     */
    static bool InitializeSDK();
    
    /**
     * @brief 反初始化SDK（程序退出时调用）
     */
    static bool FinalizeSDK();
    
    /**
     * @brief 获取SDK版本
     */
    static std::string GetSDKVersion();

    // ========== 设备枚举和连接 ==========
    /**
     * @brief 枚举所有可用的相机设备
     * @return 设备信息列表
     */
    std::vector<CameraDeviceInfo> EnumerateDevices();
    
    /**
     * @brief 通过设备索引打开相机
     * @param deviceIndex 设备索引（从EnumerateDevices返回）
     * @return 是否成功
     */
    bool OpenDevice(int deviceIndex);
    
    /**
     * @brief 通过序列号打开相机
     * @param serialNumber 相机序列号
     * @return 是否成功
     */
    bool OpenDeviceBySerialNumber(const std::string& serialNumber);
    
    /**
     * @brief 关闭相机
     */
    void CloseDevice();
    
    /**
     * @brief 检查相机是否已连接
     */
    bool IsConnected() const;

    // ========== 图像采集 ==========
    /**
     * @brief 开始连续采集
     * @return 是否成功
     */
    bool StartGrabbing();
    
    /**
     * @brief 停止采集
     */
    void StopGrabbing();
    
    /**
     * @brief 是否正在采集
     */
    bool IsGrabbing() const;
    
    /**
     * @brief 获取一帧图像（主动获取模式）
     * @param timeoutMs 超时时间（毫秒）
     * @return OpenCV Mat格式的图像
     */
    cv::Mat GrabFrame(int timeoutMs = 1000);
    
    /**
     * @brief 软触发一次（触发模式下使用）
     * @return 是否成功
     */
    bool TriggerSoftware();
    
    /**
     * @brief 开始连续图像采集和显示
     * @return 是否成功
     */
    bool StartContinuousGrab();
    
    /**
     * @brief 停止连续图像采集和显示
     */
    void StopContinuousGrab();
    
    /**
     * @brief 检查是否正在连续采集
     */
    bool IsContinuousGrabbing() const;

    // ========== 相机参数设置 ==========
    /**
     * @brief 获取当前相机参数
     */
    CameraParameters GetParameters() const;
    
    /**
     * @brief 设置相机参数
     */
    bool SetParameters(const CameraParameters& params);
    
    /**
     * @brief 设置曝光时间（微秒）
     */
    bool SetExposureTime(float exposureTimeUs);
    
    /**
     * @brief 设置增益
     */
    bool SetGain(float gain);
    
    /**
     * @brief 设置触发模式
     */
    bool SetTriggerMode(bool enable);
    
    /**
     * @brief 获取图像尺寸
     */
    cv::Size GetImageSize() const;

    // ========== 图像保存 ==========
    /**
     * @brief 保存当前帧到文件
     * @param filename 文件路径
     * @return 是否成功
     */
    bool SaveImage(const cv::Mat& image, const std::string& filename);

    // ========== 错误处理 ==========
    /**
     * @brief 获取最后一次错误信息
     */
    std::string GetLastError() const;

signals:
    /**
     * @brief 新图像信号（用于实时显示）
     */
    void NewImageCaptured(const QImage& image);
    
    /**
     * @brief 错误信号
     */
    void ErrorOccurred(const QString& error);
    
    /**
     * @brief 设备连接状态变化
     */
    void ConnectionStatusChanged(bool connected);

private:
    /**
     * @brief 将海康SDK的图像格式转换为OpenCV Mat
     */
    cv::Mat ConvertToMat(MV_FRAME_OUT* pFrame);
    
    /**
     * @brief 将海康图像转换为QImage
     */
    QImage ConvertToQImage(MV_FRAME_OUT* pFrame);
    
    /**
     * @brief 图像采集线程函数
     */
    void GrabThreadProcess();
    
    /**
     * @brief 设置错误信息
     */
    void SetLastError(const std::string& error);
    
    /**
     * @brief 获取海康SDK错误描述
     */
    std::string GetMVErrorDescription(int errorCode);

private:
    void* m_hCamera;                        // 相机句柄
    bool m_isConnected;                     // 是否已连接
    bool m_isGrabbing;                      // 是否正在采集
    std::string m_lastError;                // 最后错误信息
    CameraParameters m_currentParams;       // 当前参数
    
    // 连续采集相关
    QThread* m_pGrabThread;                 // 图像采集线程
    bool m_bContinuousGrab;                 // 连续采集标志
    QMutex m_grabMutex;                     // 线程同步互斥锁
    
    // 用于设备枚举
    static MV_CC_DEVICE_INFO_LIST* m_pDeviceList;
};

} // namespace Hardware

