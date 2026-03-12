#ifndef RIVET_POSITIONING_MODULE_H
#define RIVET_POSITIONING_MODULE_H

#include <QObject>
#include <QImage>
#include <opencv2/opencv.hpp>
#include <memory>

#include "RedCircleDetector.h"
#include "rivet/IRivetDetector.h"
#include "RivetDetector.h"
#include "rivet/RivetDetectorDNN.h"
#include "hardware/CameraModule.h"
#include "hardware/TrackerModule.h"
#include "calibration/CalibrationModule.h"
#include "calibration/HandEyeCalibration.h"
#include "experiments/corner_positioning/include/PlaneCalibrator.h"
#include "detection/ILaserSpotDetector.h"
#include "detection/LaserSpotDetector.h"
#include "detection/LaserSpotDetectorDNN.h"
#include "servo/VisualServoModule.h"
#include "common/DiagnosticLogger.h"

namespace Rivet {

/**
 * @brief 铆钉定位模块（自动指向铆钉圆心）
 */
class RivetPositioningModule : public QObject {
    Q_OBJECT
    
public:
    RivetPositioningModule(
        Hardware::CameraModule* camera,
        Hardware::TrackerModule* tracker,
        Calibration::CalibrationModule* calibration,
        Calibration::HandEyeCalibration* handEye,
        QObject* parent = nullptr
    );
    ~RivetPositioningModule();
    
    /**
     * @brief 初始化模块（加载模型）
     * @return 是否成功
     */
    bool Initialize();
    
    /**
     * @brief 自动指向铆钉圆心（完整迭代流程）
     * @param maxIterations 最大迭代次数（默认 10）
     * @param pixelThreshold 收敛阈值（默认 2.0 像素）
     * @return 是否成功
     */
    bool AutoPointToRivet(
        int maxIterations = 10,
        float pixelThreshold = 2.0f
    );
    
    /**
     * @brief 停止当前定位流程
     */
    void Stop();
    
    /**
     * @brief 更新检测模式配置
     * @param detectionMode 检测模式（"Once" 或 "Multiple"）
     */
    void UpdateDetectionMode(const QString& detectionMode);
    
    /**
     * @brief 更新激光点检测方法配置
     * @param method 检测方法（"Traditional" 或 "DeepLearning"）
     */
    void UpdateLaserDetectionMethod(const QString& method);
    
    /**
     * @brief 更新铆钉检测方法配置
     * @param method 检测方法（"Traditional" 或 "DeepLearning"）
     */
    void UpdateRivetDetectionMethod(const QString& method);
    
signals:
    void LogMessage(const QString& message);
    void RivetDetectionUpdated(const cv::Rect& redCircleBBox, 
                               const cv::Point2f& rivetCenter, 
                               float rivetRadius,
                               const cv::Point2f& laserSpot);
    void IterationCompleted(int iteration, float pixelError);
    void PositioningFinished(bool success, const cv::Point3d& finalPoint3D);
    
    /**
     * @brief 请求用户确认检测结果（阻塞信号，需要在主线程中处理）
     * @param detectionInfo 检测结果信息（用于显示在对话框中）
     * @return 用户选择：0=确定，1=重新检测，2=取消
     */
    void RequestDetectionConfirmation(const QString& detectionInfo, int* userChoice);
    
private slots:
    /**
     * @brief 处理视觉伺服的图像更新
     */
    void onServoImageUpdated(const QImage& image, const cv::Point2f& laserPixel);
    
private:
    // 硬件模块
    Hardware::CameraModule* m_camera;
    Hardware::TrackerModule* m_tracker;
    Calibration::CalibrationModule* m_calibration;
    Calibration::HandEyeCalibration* m_handEye;
    
    // 检测模块
    std::unique_ptr<RedCircleDetector> m_redCircleDetector;
    std::unique_ptr<RivetDetector> m_rivetDetectorTraditional;
    std::unique_ptr<RivetDetectorDNN> m_rivetDetectorDNN;
    
    // 复用实验模块
    std::unique_ptr<Experiment::PlaneCalibrator> m_planeCalibrator;
    
    // 激光点检测器（两种方法）
    std::unique_ptr<Detection::LaserSpotDetector> m_laserDetectorTraditional;
    std::unique_ptr<Detection::LaserSpotDetectorDNN> m_laserDetectorDNN;
    
    // 视觉伺服模块
    std::unique_ptr<Servo::VisualServoModule> m_visualServoModule;
    
    // 诊断日志器
    std::unique_ptr<Common::DiagnosticLogger> m_diagnosticLogger;
    
    // 标定数据
    CalibData::CameraIntrinsics m_intrinsics;
    
    // 控制标志
    bool m_stopRequested;
    
    // ========== 检测模式相关 ==========
    
    /**
     * @brief 检测模式枚举
     */
    enum class DetectionMode {
        Once,      ///< 一次检测：首次检测后缓存结果
        Multiple   ///< 多次检测：每次迭代都重新检测
    };
    
    DetectionMode m_detectionMode;  ///< 当前检测模式
    
    /**
     * @brief 激光点检测方法枚举
     */
    enum class LaserDetectionMethod {
        Traditional,    ///< 传统方法（HSV + 亮度峰值）
        DeepLearning    ///< 深度学习方法（YOLOv8 ONNX）
    };
    
    LaserDetectionMethod m_laserDetectionMethod;  ///< 当前激光点检测方法
    
    /**
     * @brief 铆钉检测方法枚举
     */
    enum class RivetDetectionMethod {
        Traditional,    ///< 传统方法（Canny + 轮廓拟合）
        DeepLearning    ///< 深度学习方法（YOLOv8 ONNX）
    };
    
    RivetDetectionMethod m_rivetDetectionMethod;  ///< 当前铆钉检测方法
    
    // ========== 缓存的检测结果（仅在 Once 模式下使用） ==========
    
    bool m_detectionCached;           ///< 是否已缓存检测结果
    cv::Rect m_cachedRedCircleBBox;   ///< 缓存的红圈边界框
    cv::Point2f m_cachedRivetCenter;  ///< 缓存的铆钉圆心
    float m_cachedRivetRadius;        ///< 缓存的铆钉半径
    
    // ========== 阶段3视觉伺服时的缓存信息 ==========
    cv::Rect2f m_servoRedCircleBBox;   ///< 视觉伺服时的红圈边界框
    cv::Point2f m_servoRivetCenter;    ///< 视觉伺服时的铆钉圆心
    float m_servoRivetRadius;          ///< 视觉伺服时的铆钉半径
    
    // 私有方法
    bool LoadCalibrationData();
    bool CaptureImage(cv::Mat& image);
    bool DetectRedCircle(const cv::Mat& image, cv::Rect& bbox, QString& errorMsg);
    bool DetectRivetCenter(const cv::Mat& image, const cv::Rect& bbox, 
                           cv::Point2f& center, float& radius, QString& errorMsg);
    bool DetectLaserSpot(const cv::Mat& image, cv::Point2f& laserPixel, QString& errorMsg);
    bool MeasurePlanePoints(std::vector<cv::Point3d>& points3D, QString& errorMsg);
    bool FitPlane(const std::vector<cv::Point3d>& points3D, QString& errorMsg);
    bool CalculateRivetCenter3D(const cv::Point2f& rivetPixel, cv::Point3d& point3D, QString& errorMsg);
    bool PointLaserToTarget(const cv::Point3d& target3D, QString& errorMsg);
    
    /**
     * @brief 清除检测缓存
     */
    void ClearDetectionCache();
    
    /**
     * @brief 带缓存的红圈检测
     * @details 在 Once 模式下，如果已缓存则直接返回缓存结果；否则调用实际检测
     */
    bool DetectRedCircleWithCache(
        const cv::Mat& image,
        cv::Rect& bbox,
        QString& errorMsg);
    
    /**
     * @brief 带缓存的铆钉圆心检测
     * @details 在 Once 模式下，如果已缓存则直接返回缓存结果；否则调用实际检测
     */
    bool DetectRivetCenterWithCache(
        const cv::Mat& image,
        const cv::Rect& bbox,
        cv::Point2f& center,
        float& radius,
        QString& errorMsg);
    
    /**
     * @brief 获取当前激光点检测器
     * @return 当前使用的检测器指针
     */
    Detection::ILaserSpotDetector* GetCurrentLaserDetector();
    
    /**
     * @brief 获取当前铆钉检测器
     * @return 当前使用的检测器指针
     */
    IRivetDetector* GetCurrentRivetDetector();
    
    // 可视化
    QImage DrawDetectionResult(
        const cv::Mat& image,
        const cv::Rect& redCircleBBox,
        const cv::Point2f& rivetCenter,
        float rivetRadius,
        const cv::Point2f& laserSpot
    );
};

} // namespace Rivet

#endif // RIVET_POSITIONING_MODULE_H

