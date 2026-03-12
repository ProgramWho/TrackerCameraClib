#pragma execution_character_set("utf-8")

#include "../include/VisualServoExperiment.h"
#include <QThread>

namespace VisualServo {

VisualServoExperiment::VisualServoExperiment(
    Hardware::CameraModule* camera,
    Hardware::TrackerModule* tracker,
    QObject* parent)
    : QObject(parent)
    , m_camera(camera)
    , m_tracker(tracker)
    , m_hasTargetPixel(false)
    , m_isRunning(false)
{
    // 创建激光检测器
    m_laserDetector = new Detection::LaserSpotDetectorDNN();
    
    // 创建视觉伺服模块
    m_servoModule = new Servo::VisualServoModule(camera, tracker, m_laserDetector, this);
    
    // 连接信号
    connect(m_servoModule, &Servo::VisualServoModule::LogMessage,
            this, &VisualServoExperiment::onServoLogMessage);
    connect(m_servoModule, &Servo::VisualServoModule::IterationCompleted,
            this, &VisualServoExperiment::onServoIterationCompleted);
    connect(m_servoModule, &Servo::VisualServoModule::ServoFinished,
            this, &VisualServoExperiment::onServoFinished);
    connect(m_servoModule, &Servo::VisualServoModule::ImageUpdated,
            this, &VisualServoExperiment::onServoImageUpdated);
}

VisualServoExperiment::~VisualServoExperiment()
{
}

void VisualServoExperiment::SetTargetPixel(const cv::Point2f& pixel)
{
    m_targetPixel = pixel;
    m_hasTargetPixel = true;
}

void VisualServoExperiment::StartServo(int maxIterations, float pixelThreshold)
{
    if (!m_hasTargetPixel) {
        emit LogMessage("[ERROR] 未设置目标像素");
        return;
    }
    
    if (m_isRunning) {
        emit LogMessage("[WARN] 实验正在运行中");
        return;
    }
    
    m_isRunning = true;
    m_startTime = QDateTime::currentDateTime();
    
    // 初始化结果
    m_result = ExperimentResult();
    m_result.startTime = m_startTime;
    m_result.targetPixel = m_targetPixel;
    
    emit LogMessage("[INFO] ========== 开始视觉伺服实验 ==========");
    emit LogMessage(QString("[INFO] 目标像素: (%1, %2)")
                    .arg(m_targetPixel.x, 0, 'f', 2).arg(m_targetPixel.y, 0, 'f', 2));
    emit LogMessage(QString("[INFO] 最大迭代: %1, 像素阈值: %2 px")
                    .arg(maxIterations).arg(pixelThreshold));
    
    // 调用视觉伺服模块
    bool success = m_servoModule->ServoToPixel(m_targetPixel, maxIterations, pixelThreshold);
    
    // onServoFinished 会处理结果
}

void VisualServoExperiment::Stop()
{
    if (m_isRunning) {
        m_servoModule->Stop();
        emit LogMessage("[INFO] 停止实验");
    }
}

void VisualServoExperiment::onServoIterationCompleted(int iteration, float pixelError)
{
    // 记录迭代数据
    IterationData iterData;
    iterData.iteration = iteration;
    iterData.targetPixel = m_targetPixel;
    iterData.pixelError = pixelError;
    iterData.timestamp = m_startTime.msecsTo(QDateTime::currentDateTime()) / 1000.0;
    
    m_result.iterations.push_back(iterData);
    m_result.totalIterations = iteration;
    m_result.finalPixelError = pixelError;
    
    // 转发信号到插件窗口
    emit IterationCompleted(iteration, pixelError);
}

void VisualServoExperiment::onServoFinished(bool success, float finalError)
{
    m_isRunning = false;
    
    // 记录结果
    m_result.endTime = QDateTime::currentDateTime();
    m_result.totalTime = m_startTime.msecsTo(m_result.endTime) / 1000.0;
    m_result.success = success;
    m_result.finalPixelError = finalError;
    
    if (success) {
        emit LogMessage("");
        emit LogMessage("[INFO] ========================================");
        emit LogMessage(QString("[INFO] ✓✓✓ 实验成功！最终误差: %1 px").arg(finalError, 0, 'f', 2));
        emit LogMessage(QString("[INFO] 总耗时: %1 秒, 总迭代: %2 次")
                        .arg(m_result.totalTime, 0, 'f', 2).arg(m_result.totalIterations));
        emit LogMessage("[INFO] ========================================");
    } else {
        emit LogMessage("");
        emit LogMessage("[WARN] 实验未完全收敛");
        emit LogMessage(QString("[INFO] 总耗时: %1 秒, 总迭代: %2 次")
                        .arg(m_result.totalTime, 0, 'f', 2).arg(m_result.totalIterations));
    }
    
    emit ExperimentFinished(success);
}

void VisualServoExperiment::onServoLogMessage(const QString& message)
{
    // 转发日志到主窗口
    emit LogMessage(message);
}

void VisualServoExperiment::onServoImageUpdated(const QImage& image, const cv::Point2f& laserPixel)
{
    // 通知主窗口显示激光像素
    emit RequestShowLaserPixel(laserPixel);
}

} // namespace VisualServo

