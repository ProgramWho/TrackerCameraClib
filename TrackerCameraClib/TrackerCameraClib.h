#pragma once
#pragma execution_character_set("utf-8")

#include <QtWidgets/QMainWindow>
#include <QSettings>
#include <memory>
#include <opencv2/opencv.hpp>
#include "ui_TrackerCameraClib.h"

// 前置声明
namespace Hardware {
    class CameraModule;
    class TrackerModule;
}

namespace Calibration {
    class CalibrationModule;
    class HandEyeCalibration;
}

namespace PositioningModule {
    class PixelToTrackerModule;
}

namespace Experiment {
    class CornerPositioningWidget;
}

namespace Rivet {
    class RivetPositioningModule;
}

namespace VisualServo {
    class VisualServoWidget;
}

class TrackerCameraClib : public QMainWindow
{
    Q_OBJECT

public:
    TrackerCameraClib(QWidget *parent = nullptr);
    ~TrackerCameraClib();

private slots:
    // 相机操作
    void on_btnCameraConnect_clicked();
    void on_btnCameraDisconnect_clicked();
    void on_btnStartPreview_clicked();
    void on_btnStopPreview_clicked();
    void on_btnCameraCapture_clicked();
    
    // ME软件控制
    void on_btnEmbedME_clicked();
    void on_btnFloatME_clicked();
    
    // 左侧面板控制
    void on_btnToggleLeftPanel_clicked();
    
    // 图像显示
    void onNewImageCaptured(const QImage& image);
    
    // 跟踪仪操作
    void on_btnTrackerConnect_clicked();
    void on_btnTrackerDisconnect_clicked();
    void on_btnTrackerInit_clicked();
    void on_btnTrackerHome_clicked();
    
    // 靶球测量
    void on_btnMeasureBall1_clicked();
    void on_btnMeasureBall2_clicked();
    void on_btnMeasureBall3_clicked();
    void on_btnMeasureBall4_clicked();
    
    // 标定操作
    void on_btnCalibrateCamera_clicked();
    void on_btnCalibrateCameraStart_clicked();
    void on_btnCaptureCalibImage_clicked();
    void on_btnCalibrateHandEye_clicked();
    void on_btnCalibrateHandEyeStart_clicked();
    void on_btnAddCalibPair_clicked();
    
    // 数据管理
    void on_btnSaveResults_clicked();
    void on_btnLoadResults_clicked();
    
    // 手眼标定验证测试
    void on_btnHandEyeVerifyTest_clicked();
    
    // 平面标定
    void on_btnStartPlaneCalib_clicked();
    void on_btnAddPlanePoint_clicked();
    void on_btnFitPlane_clicked();
    void on_btnSavePlane_clicked();
    void on_btnLoadPlane_clicked();
    
    // 目标定位
    void on_btnSelectTarget_clicked();
    void on_btnPointLaser_clicked();
    void on_comboDetectionMode_currentIndexChanged(int index);

    // 图像点击
    void onImagePixelClicked(const QPoint& pixel);
    
    // 实验模块
    void on_btnOpenExperiment_clicked();
    
    // 铆钉圆心定位
    void on_btnAutoPointToRivet_clicked();
    
    // 菜单项
    void on_actionCornerPositioningExperiment_triggered();
    void on_actionPixelServoExperiment_triggered();
    void on_actionSettings_triggered();
    
    // 视觉伺服实验信号处理
    void onPixelServoRequestEnableClickMode(bool enable);
    void onPixelServoRequestShowTargetPixel(const cv::Point2f& pixel);
    void onPixelServoRequestShowLaserPixel(const cv::Point2f& pixel);
    void onPixelServoForwardLogMessage(const QString& message);
    
    // 铆钉定位信号处理
    void onRivetLogMessage(const QString& message);
    void onRivetDetectionUpdated(const cv::Rect& redCircleBBox, 
                                   const cv::Point2f& rivetCenter, 
                                   float rivetRadius,
                                   const cv::Point2f& laserSpot);
    void onRivetIterationCompleted(int iteration, float pixelError);
    void onRivetPositioningFinished(bool success, const cv::Point3d& finalPoint3D);
    void onRequestDetectionConfirmation(const QString& detectionInfo, int* userChoice);

protected:
    void closeEvent(QCloseEvent* event) override;

private:
    void connectSignals();
    void logMessage(const QString& message);
    void updateStatus(const QString& status);
    void AutoLoadCalibrationResults();  // 自动加载标定结果

private:
    Ui::TrackerCameraClibClass ui;
    
    // 核心模块
    std::shared_ptr<Hardware::CameraModule> m_camera;
    std::shared_ptr<Hardware::TrackerModule> m_tracker;
    std::shared_ptr<Calibration::CalibrationModule> m_calibration;
    std::shared_ptr<Calibration::HandEyeCalibration> m_handEye;
    std::shared_ptr<PositioningModule::PixelToTrackerModule> m_pixelToTracker;
    
    // 标定数据
    int m_calibImageCount;
    int m_calibPairCount;
    
    // 平面标定状态
    bool m_isPlaneCalibrating;          // 是否正在平面标定
    
    // 目标定位状态
    cv::Point2f m_selectedTargetPixel;  // 选中的目标像素
    bool m_hasTargetPixel;              // 是否已选择目标像素
    
    // 实验模块
    Experiment::CornerPositioningWidget* m_experimentWidget;
    VisualServo::VisualServoWidget* m_visualServoWidget;
    bool m_visualServoClickMode;
    
    // 铆钉定位模块
    std::shared_ptr<Rivet::RivetPositioningModule> m_rivetPositioning;
    
    // ========== 铆钉定位配置参数 ==========
    int m_rivetMaxIterations;        // 最大迭代次数
    double m_rivetPixelThreshold;    // 收敛阈值（像素）
    QString m_rivetDetectionMode;    // 检测模式（"Once" 或 "Multiple"）
    QString m_laserDetectionMethod;  // 激光点检测方法（"Traditional" 或 "DeepLearning"）
    QString m_rivetDetectionMethod;  // 铆钉检测方法（"Traditional" 或 "DeepLearning"）
    
    // ========== ME软件嵌入配置 ==========
    QString m_mePath;                // ME软件路径
    QString m_meWindowTitle;         // ME窗口标题关键字
    
    // ========== 界面状态 ==========
    bool m_leftPanelVisible;         // 左侧面板显示状态
    
    /**
     * @brief 加载配置文件
     */
    void LoadSettings();
    
    /**
     * @brief 保存配置文件
     */
    void SaveSettings();
};