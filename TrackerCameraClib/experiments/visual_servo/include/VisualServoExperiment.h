#pragma once
#pragma execution_character_set("utf-8")

#include <QObject>
#include "VisualServoDataTypes.h"
#include "servo/VisualServoModule.h"
#include "hardware/CameraModule.h"
#include "hardware/TrackerModule.h"
#include "detection/ILaserSpotDetector.h"
#include "detection/LaserSpotDetectorDNN.h"

namespace VisualServo {

/**
 * @brief 视觉伺服实验
 */
class VisualServoExperiment : public QObject
{
    Q_OBJECT
    
public:
    VisualServoExperiment(
        Hardware::CameraModule* camera,
        Hardware::TrackerModule* tracker,
        QObject* parent = nullptr
    );
    
    ~VisualServoExperiment();
    
    /**
     * @brief 设置目标像素
     */
    void SetTargetPixel(const cv::Point2f& pixel);
    
    /**
     * @brief 开始伺服
     */
    void StartServo(int maxIterations = 10, float pixelThreshold = 2.0f);
    
    /**
     * @brief 停止伺服
     */
    void Stop();
    
    /**
     * @brief 获取实验结果
     */
    ExperimentResult GetResult() const { return m_result; }
    
    /**
     * @brief 是否正在运行
     */
    bool IsRunning() const { return m_isRunning; }
    
signals:
    /**
     * @brief 日志消息（转发到主窗口）
     */
    void LogMessage(const QString& message);
    
    /**
     * @brief 迭代完成（仅给实验窗口）
     */
    void IterationCompleted(int iteration, float pixelError);
    
    /**
     * @brief 实验完成
     */
    void ExperimentFinished(bool success);
    
    /**
     * @brief 请求在主窗口显示激光像素
     */
    void RequestShowLaserPixel(const cv::Point2f& pixel);
    
private slots:
    void onServoIterationCompleted(int iteration, float pixelError);
    void onServoFinished(bool success, float finalError);
    void onServoLogMessage(const QString& message);
    void onServoImageUpdated(const QImage& image, const cv::Point2f& laserPixel);
    
private:
    Hardware::CameraModule* m_camera;
    Hardware::TrackerModule* m_tracker;
    Servo::VisualServoModule* m_servoModule;
    Detection::ILaserSpotDetector* m_laserDetector;
    
    cv::Point2f m_targetPixel;
    bool m_hasTargetPixel;
    bool m_isRunning;
    
    ExperimentResult m_result;
    QDateTime m_startTime;
};

} // namespace VisualServo

