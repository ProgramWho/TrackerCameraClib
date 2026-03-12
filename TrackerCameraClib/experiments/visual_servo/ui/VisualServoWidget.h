#pragma once
#pragma execution_character_set("utf-8")

#include <QWidget>
#include <QMessageBox>
#include "../include/VisualServoExperiment.h"
#include "hardware/CameraModule.h"
#include "hardware/TrackerModule.h"

namespace Ui {
    class VisualServoWidget;
}

namespace VisualServo {

/**
 * @brief 视觉伺服实验插件窗口（极简版）
 * 
 * 职责：
 * - 提供控制按钮（自动寻点、停止）
 * - 显示状态信息（目标像素、迭代次数、误差）
 * - 所有日志输出到主窗口
 * - 所有图像显示在主窗口
 */
class VisualServoWidget : public QWidget
{
    Q_OBJECT
    
public:
    explicit VisualServoWidget(
        Hardware::CameraModule* camera,
        Hardware::TrackerModule* tracker,
        QWidget* parent = nullptr
    );
    
    ~VisualServoWidget();
    
    /**
     * @brief 设置目标像素（由主窗口调用）
     */
    void SetTargetPixel(const cv::Point2f& pixel);
    
signals:
    /**
     * @brief 请求启用主窗口的点击模式
     */
    void RequestEnableClickMode(bool enable);
    
    /**
     * @brief 请求在主窗口显示目标像素
     */
    void RequestShowTargetPixel(const cv::Point2f& pixel);
    
    /**
     * @brief 转发日志到主窗口
     */
    void ForwardLogMessage(const QString& message);
    
    /**
     * @brief 请求在主窗口显示激光像素
     */
    void RequestShowLaserPixel(const cv::Point2f& pixel);
    
private slots:
    void on_btnAutoFind_clicked();
    void on_btnStop_clicked();
    
    void onIterationCompleted(int iteration, float pixelError);
    void onExperimentFinished(bool success);
    void onLogMessage(const QString& message);
    
private:
    void InitializeUI();
    void UpdateStatus();
    void StartServo();
    
private:
    Ui::VisualServoWidget* ui;
    
    Hardware::CameraModule* m_camera;
    Hardware::TrackerModule* m_tracker;
    VisualServoExperiment* m_experiment;
    
    bool m_waitingForClick;
    int m_maxIterations;
    float m_pixelThreshold;
};

} // namespace VisualServo

