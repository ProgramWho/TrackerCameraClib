#pragma once
#pragma execution_character_set("utf-8")

#include "ExperimentDataTypes.h"
#include "detection/ILaserSpotDetector.h"
#include "detection/LaserSpotDetectorDNN.h"
#include "ChessboardDetector.h"
#include "PlaneCalibrator.h"
#include "hardware/CameraModule.h"
#include "hardware/TrackerModule.h"
#include "calibration/CalibrationModule.h"
#include <QObject>
#include <QElapsedTimer>
#include <memory>

namespace Experiment {

/**
 * @brief 角点定位实验主控制器
 * 
 * 实现完整的闭环迭代流程：
 * 1. 检测棋盘格和激光红点
 * 2. 在目标角点周围选择4个点
 * 3. 驱动激光测量这4个点
 * 4. 拟合平面
 * 5. 计算目标角点3D坐标
 * 6. 驱动激光指向目标角点
 * 7. 判断收敛，否则重复
 */
class CornerPositioningExperiment : public QObject
{
    Q_OBJECT
    
public:
    CornerPositioningExperiment(
        Hardware::CameraModule* camera,
        Hardware::TrackerModule* tracker,
        Calibration::CalibrationModule* calibration,
        QObject* parent = nullptr
    );
    ~CornerPositioningExperiment();
    
    /**
     * @brief 设置实验配置
     */
    void SetConfig(const ExperimentConfig& config);
    
    /**
     * @brief 获取实验配置
     */
    ExperimentConfig GetConfig() const { return m_config; }
    
    /**
     * @brief 设置手眼标定结果
     */
    void SetHandEyeResult(const CalibData::HandEyeResult& handEye);
    
    /**
     * @brief 开始实验
     */
    void StartExperiment();
    
    /**
     * @brief 停止实验
     */
    void StopExperiment();
    
    /**
     * @brief 是否正在运行
     */
    bool IsRunning() const { return m_isRunning; }
    
    /**
     * @brief 获取实验结果
     */
    ExperimentResult GetResult() const { return m_result; }
    
signals:
    void ExperimentStarted();
    void IterationStarted(int iteration);
    void IterationCompleted(int iteration, float pixelError);
    void ExperimentFinished(bool success);
    void LogMessage(const QString& message);
    void ImageUpdated(const QImage& image);
    void StatusUpdated(const QString& status);
    
private:
    /**
     * @brief 单次迭代
     * @return 是否成功
     */
    bool RunIteration(int iteration);
    
    /**
     * @brief 步骤1: 拍摄图像
     */
    bool CaptureImage(cv::Mat& image);
    
    /**
     * @brief 步骤2: 检测棋盘格和目标角点
     */
    bool DetectTargetCorner(const cv::Mat& image, cv::Point2f& targetPixel);
    
    /**
     * @brief 步骤3: 检测激光红点（如果存在）
     */
    bool DetectLaserSpot(const cv::Mat& image, cv::Point2f& laserPixel);
    
    /**
     * @brief 步骤4: 计算像素偏差并判断收敛
     */
    bool CheckConvergence(const cv::Point2f& targetPixel, 
                         const cv::Point2f& laserPixel,
                         float& pixelError);
    
    /**
     * @brief 步骤5: 测量平面点（围绕当前激光位置的局部平面）
     */
    bool MeasurePlanePoints(std::vector<cv::Point3d>& points3D);
    
    /**
     * @brief 步骤6: 拟合平面
     */
    bool FitPlane(const std::vector<cv::Point3d>& points3D);
    
    /**
     * @brief 步骤7: 计算目标角点3D坐标
     */
    bool CalculateTargetPoint3D(const cv::Point2f& targetPixel,
                               cv::Point3d& targetPoint3D);
    
    /**
     * @brief 步骤8: 驱动激光指向目标角点
     */
    bool PointLaserToTarget(const cv::Point3d& targetPoint3D);
    
    /**
     * @brief 保存实验结果
     */
    void SaveExperimentResult();
    
    /**
     * @brief 保存迭代图像
     */
    void SaveIterationImage(int iteration, const cv::Mat& image);
    
    /**
     * @brief 生成实验ID
     */
    QString GenerateExperimentId();
    
    /**
     * @brief 发送日志消息
     */
    void Log(const QString& message);
    
private:
    // 硬件模块
    Hardware::CameraModule* m_camera;
    Hardware::TrackerModule* m_tracker;
    Calibration::CalibrationModule* m_calibration;
    
    // 实验配置和结果
    ExperimentConfig m_config;
    ExperimentResult m_result;
    
    // 标定数据
    CalibData::CameraIntrinsics m_intrinsics;
    CalibData::HandEyeResult m_handEye;
    
    // 子模块
    std::unique_ptr<Detection::ILaserSpotDetector> m_laserDetector;
    std::unique_ptr<ChessboardDetector> m_chessboardDetector;
    std::unique_ptr<PlaneCalibrator> m_planeCalibrator;
    
    // 运行状态
    bool m_isRunning;
    QElapsedTimer m_timer;
};

} // namespace Experiment

