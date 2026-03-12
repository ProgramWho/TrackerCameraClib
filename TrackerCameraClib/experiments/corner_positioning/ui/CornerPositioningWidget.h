#pragma once
#pragma execution_character_set("utf-8")

#include <QWidget>
#include <QTimer>
#include "../include/CornerPositioningExperiment.h"
#include "hardware/CameraModule.h"
#include "hardware/TrackerModule.h"
#include "calibration/CalibrationModule.h"

namespace Ui {
    class CornerPositioningWidget;
}

namespace Experiment {

/**
 * @brief 角点定位实验UI界面
 */
class CornerPositioningWidget : public QWidget
{
    Q_OBJECT
    
public:
    explicit CornerPositioningWidget(
        Hardware::CameraModule* camera,
        Hardware::TrackerModule* tracker,
        Calibration::CalibrationModule* calibration,
        QWidget* parent = nullptr
    );
    ~CornerPositioningWidget();
    
    /**
     * @brief 设置手眼标定结果
     */
    void SetHandEyeResult(const CalibData::HandEyeResult& handEye);
    
private slots:
    // 按钮槽函数
    void on_btnStart_clicked();
    void on_btnStop_clicked();
    void on_btnViewResult_clicked();
    void on_btnExportReport_clicked();
    
    // 实验信号槽函数
    void onExperimentStarted();
    void onIterationStarted(int iteration);
    void onIterationCompleted(int iteration, float pixelError);
    void onExperimentFinished(bool success);
    void onLogMessage(const QString& message);
    void onImageUpdated(const QImage& image);
    void onStatusUpdated(const QString& status);
    
    // 定时器槽函数
    void onTimerUpdate();
    
private:
    /**
     * @brief 初始化UI
     */
    void InitializeUI();
    
    /**
     * @brief 初始化目标角点下拉框
     */
    void InitializeCornerComboBox();
    
    /**
     * @brief 从UI获取实验配置
     */
    ExperimentConfig GetConfigFromUI();
    
    /**
     * @brief 更新UI状态
     */
    void UpdateUIState(bool isRunning);
    
    /**
     * @brief 添加日志
     */
    void AppendLog(const QString& message);
    
    /**
     * @brief 显示结果对话框
     */
    void ShowResultDialog();
    
    /**
     * @brief 导出实验报告
     */
    void ExportReport();
    
private:
    Ui::CornerPositioningWidget* ui;
    
    // 硬件模块
    Hardware::CameraModule* m_camera;
    Hardware::TrackerModule* m_tracker;
    Calibration::CalibrationModule* m_calibration;
    
    // 实验对象
    CornerPositioningExperiment* m_experiment;
    
    // 定时器（更新耗时）
    QTimer* m_updateTimer;
    QElapsedTimer m_elapsedTimer;
};

} // namespace Experiment

