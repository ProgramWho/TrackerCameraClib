#pragma once
#pragma execution_character_set("utf-8")

#include "TrackerCameraClib.h"
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QGroupBox>
#include <QPushButton>
#include <QLabel>
#include <QMessageBox>
#include <QFileDialog>
#include <QDateTime>
#include <QSettings>
#include <QRegularExpression>
#include <QCloseEvent>
#include <QDir>
#include <QThread>

#include "hardware/CameraModule.h"
#include "hardware/TrackerModule.h"
#include "calibration/CalibrationModule.h"
#include "calibration/HandEyeCalibration.h"
#include "common/DataManager.h"
#include "common/FileLogger.h"
#include "positioning/PixelToTrackerModule.h"
#include "experiments/corner_positioning/ui/CornerPositioningWidget.h"
#include "experiments/visual_servo/ui/VisualServoWidget.h"
#include "rivet/RivetPositioningModule.h"
#include "settings/SettingsDialog.h"

TrackerCameraClib::TrackerCameraClib(QWidget *parent)
    : QMainWindow(parent)
    , m_calibImageCount(0)
    , m_calibPairCount(0)
    , m_isPlaneCalibrating(false)
    , m_hasTargetPixel(false)
    , m_experimentWidget(nullptr)
    , m_visualServoWidget(nullptr)
    , m_visualServoClickMode(false)
    , m_rivetMaxIterations(20)        // 默认值
    , m_rivetPixelThreshold(0.5)      // 默认值
    , m_rivetDetectionMode("Once")    // 默认值
    , m_laserDetectionMethod("DeepLearning")  // 默认值
    , m_leftPanelVisible(true)        // 默认显示左侧面板
{
    // 设置UI（从.ui文件加载）
    ui.setupUi(this);
    
    // 创建核心模块
    m_camera = std::make_shared<Hardware::CameraModule>(this);
    m_tracker = std::make_shared<Hardware::TrackerModule>(this);
    m_calibration = std::make_shared<Calibration::CalibrationModule>(this);
    m_handEye = std::make_shared<Calibration::HandEyeCalibration>(this);
    m_pixelToTracker = std::make_shared<PositioningModule::PixelToTrackerModule>(this);
    
    // 注册 OpenCV 类型为 Qt 元类型（用于跨线程信号传递）
    qRegisterMetaType<cv::Rect>("cv::Rect");
    qRegisterMetaType<cv::Point2f>("cv::Point2f");
    
    // 读取配置文件
    QSettings settings("setting.ini", QSettings::IniFormat);
    QString trackerIP = settings.value("MESETTING/IP1", "192.168.0.1").toString();
    int trackerPort = settings.value("MESETTING/DefaultPort", 101).toInt();
    bool isSimulation = settings.value("MESETTING/IsRunSimulation", 1).toBool();
    QString mePath = settings.value("MEPATH/MEPATH", "").toString();
    
    // 显示跟踪仪IP和模拟模式到UI
    ui.lineEditTrackerIP->setText(trackerIP);
    ui.checkBoxSimulation->setChecked(isSimulation);
    
    // 配置TrackerModule
    Hardware::TrackerConfig config;
    config.rpcServerIP = "127.0.0.1";  // RPC服务器固定为本地
    config.rpcPort = 8080;              // RPC端口固定
    config.trackerIP = trackerIP.toStdString();
    config.trackerPort = trackerPort;
    config.isSimulator = isSimulation;
    config.collectionName = "A";
    config.trackerID = 1;
    m_tracker->SetConfig(config);
    
    logMessage("配置加载完成");
    logMessage(QString("跟踪仪IP: %1:%2 %3")
        .arg(trackerIP)
        .arg(trackerPort)
        .arg(isSimulation ? "(模拟模式)" : "(真实硬件)"));
    
    if (!mePath.isEmpty()) {
        logMessage(QString("ME软件路径: %1").arg(mePath));
    }
    
    // 初始化RPC连接
    logMessage("正在连接RPC服务器...");
    if (m_tracker->InitializeRPC()) {
        logMessage("✓ RPC服务器连接成功");
    } else {
        logMessage("✗ RPC服务器连接失败");
        logMessage("  请确保ME软件已启动");
        logMessage("  RPC将在后台继续尝试连接");
        
        // 可以在后台继续尝试连接
        // 这里不阻塞UI，让用户可以继续操作
    }
    
    // 初始化文件日志系统
    if (Common::FileLogger::Instance().Initialize("data/logs")) {
        logMessage("文件日志系统已初始化: " + Common::FileLogger::Instance().GetLogFilePath());
        Common::FileLogger::Instance().Info("System", "TrackerCameraClib application started");
    } else {
        logMessage("警告：文件日志系统初始化失败");
    }
    
    // 连接信号
    connectSignals();
    
    // 初始化铆钉定位模块
    m_rivetPositioning = std::make_shared<Rivet::RivetPositioningModule>(
        m_camera.get(),
        m_tracker.get(),
        m_calibration.get(),
        m_handEye.get(),
        this
    );
    
    // 连接铆钉定位信号（使用 Qt::QueuedConnection 确保跨线程安全）
    connect(m_rivetPositioning.get(), &Rivet::RivetPositioningModule::LogMessage,
            this, &TrackerCameraClib::onRivetLogMessage, Qt::QueuedConnection);
    connect(m_rivetPositioning.get(), &Rivet::RivetPositioningModule::RivetDetectionUpdated,
            this, &TrackerCameraClib::onRivetDetectionUpdated, Qt::QueuedConnection);
    connect(m_rivetPositioning.get(), &Rivet::RivetPositioningModule::IterationCompleted,
            this, &TrackerCameraClib::onRivetIterationCompleted, Qt::QueuedConnection);
    connect(m_rivetPositioning.get(), &Rivet::RivetPositioningModule::PositioningFinished,
            this, &TrackerCameraClib::onRivetPositioningFinished, Qt::QueuedConnection);
    connect(m_rivetPositioning.get(), &Rivet::RivetPositioningModule::RequestDetectionConfirmation,
            this, &TrackerCameraClib::onRequestDetectionConfirmation, Qt::BlockingQueuedConnection);

    // 自动加载已保存的标定结果
    AutoLoadCalibrationResults();

    // 初始化铆钉定位模块（加载模型）
    if (!m_rivetPositioning->Initialize()) {
        logMessage("[ERROR] 铆钉定位模块初始化失败");
    }    
    
    logMessage("系统初始化完成");
    
    // 加载配置
    LoadSettings();
    
    // 读取ME软件配置
    m_mePath = settings.value("MEPATH/MEPATH", "").toString();
    m_meWindowTitle = "测量执行";
    
    if (!m_mePath.isEmpty()) {
        logMessage(QString("ME软件路径: %1").arg(m_mePath));
    } else {
        logMessage("警告：未配置ME软件路径，请在setting.ini中配置MEPATH/MEPATH");
    }
    
    // 设置QSplitter初始比例
    // 主水平分隔器：ME区60% vs 右侧组合40%
    // 主窗口宽度1800px，左侧面板320px，剩余1480px
    // ME区域：1480 * 0.6 = 888px，右侧面板：1480 * 0.4 = 592px
    ui.mainHorizontalSplitter->setSizes(QList<int>() << 888 << 592);
    ui.mainHorizontalSplitter->setStretchFactor(0, 3);
    ui.mainHorizontalSplitter->setStretchFactor(1, 2);
    
    // 右侧垂直分隔器：相机80% vs 日志20%
    // 假设主窗口高度1000px（扣除菜单栏、状态栏等）
    // 相机区域：1000 * 0.8 = 800px，日志区域：1000 * 0.2 = 200px
    ui.rightVerticalSplitter->setSizes(QList<int>() << 800 << 200);
    ui.rightVerticalSplitter->setStretchFactor(0, 4);
    ui.rightVerticalSplitter->setStretchFactor(1, 1);
}

TrackerCameraClib::~TrackerCameraClib()
{
    // 关闭文件日志
    Common::FileLogger::Instance().Info("System", "TrackerCameraClib application closing");
    Common::FileLogger::Instance().Close();
}

void TrackerCameraClib::connectSignals()
{
    // 相机信号
    connect(m_camera.get(), &Hardware::CameraModule::ConnectionStatusChanged,
            this, [this](bool connected) {
        logMessage(connected ? "相机已连接" : "相机已断开");
    });
    
    connect(m_camera.get(), &Hardware::CameraModule::ErrorOccurred,
            this, [this](const QString& error) {
        logMessage("相机错误: " + error);
    });
    
    // 连接图像信号
    connect(m_camera.get(), &Hardware::CameraModule::NewImageCaptured,
            this, &TrackerCameraClib::onNewImageCaptured);
    
    // 连接图像点击信号
    connect(ui.labelImageDisplay, &InteractiveImageLabel::PixelClicked,
            this, &TrackerCameraClib::onImagePixelClicked);
    
    // 跟踪仪信号
    connect(m_tracker.get(), &Hardware::TrackerModule::ConnectionStatusChanged,
            this, [this](bool connected) {
        logMessage(connected ? "跟踪仪已连接" : "跟踪仪已断开");
    });
    
    connect(m_tracker.get(), &Hardware::TrackerModule::ErrorOccurred,
            this, [this](const QString& error) {
        logMessage("跟踪仪错误: " + error);
    });
    
    connect(m_tracker.get(), &Hardware::TrackerModule::LogMessage,
            this, &TrackerCameraClib::logMessage);
    
    // 标定信号
    connect(m_calibration.get(), &Calibration::CalibrationModule::CalibrationCompleted,
            this, [this](bool success, double error) {
        if (success) {
            logMessage(QString("✓ 相机内参标定完成，重投影误差: %1 像素").arg(error, 0, 'f', 4));
        } else {
            logMessage("✗ 相机内参标定失败");
        }
    });
    
    // 连接相机标定日志信号
    connect(m_calibration.get(), &Calibration::CalibrationModule::LogMessage,
            this, &TrackerCameraClib::logMessage);
    
    connect(m_handEye.get(), &Calibration::HandEyeCalibration::CalibrationCompleted,
            this, [this](bool success, double error) {
        if (success) {
            logMessage(QString("✓ 手眼标定完成，平均误差: %1 mm").arg(error));
        } else {
            logMessage("✗ 手眼标定失败");
        }
    });
    
    // 连接手眼标定日志信号
    connect(m_handEye.get(), &Calibration::HandEyeCalibration::LogMessage,
            this, &TrackerCameraClib::logMessage);
}

void TrackerCameraClib::logMessage(const QString& message)
{
    QString timestamp = QDateTime::currentDateTime().toString("hh:mm:ss");
    ui.logTextEdit->append(QString("[%1] %2").arg(timestamp).arg(message));
    
    // 同时写入文件日志
    Common::FileLogger::Instance().Info("UI", message);
}

void TrackerCameraClib::updateStatus(const QString& status)
{
    statusBar()->showMessage(status);
}

void TrackerCameraClib::AutoLoadCalibrationResults()
{
    logMessage("========== 自动加载标定结果 ==========");
    
    // 确保目录存在
    QDir calibDir;
    if (!calibDir.exists("data/calibration")) {
        calibDir.mkpath("data/calibration");
        logMessage("  创建标定数据目录: data/calibration/");
    }
    
    // 1. 加载相机内参
    QString intrinsicsFile = "data/calibration/camera_intrinsics.yml";
    CalibData::CameraIntrinsics intrinsics;
    if (Common::DataManager::LoadCameraIntrinsics(intrinsicsFile, intrinsics)) {
        m_calibration->SetCameraIntrinsics(intrinsics);
        logMessage("✓ 相机内参已自动加载");
        logMessage(QString("  重投影误差: %1 像素").arg(intrinsics.reprojectionError, 0, 'f', 4));
    } else {
        logMessage("  相机内参文件不存在（首次使用需标定）");
    }
    
    // 2. 加载手眼标定结果
    QString handEyeFile = "data/calibration/hand_eye_result.yml";
    CalibData::HandEyeResult result;
    if (Common::DataManager::LoadHandEyeResult(handEyeFile, result)) {
        m_handEye->SetHandEyeResult(result);
        logMessage("✓ 手眼标定结果已自动加载");
        logMessage(QString("  平均误差: %1 mm").arg(result.error, 0, 'f', 3));
        
        // 3. 如果两者都加载成功，配置PixelToTrackerModule
        if (m_calibration->IsIntrinsicsCalibrated() && m_handEye->IsCalibrated()) {
            m_pixelToTracker->SetCameraIntrinsics(intrinsics);
            m_pixelToTracker->SetHandEyeTransform(result);
            logMessage("✓ 目标定位模块已自动配置");
        }
    } else {
        logMessage("  手眼标定结果文件不存在（首次使用需标定）");
    }
    
    logMessage("==========================================");
}

// ========== 相机操作槽函数 ==========

void TrackerCameraClib::on_btnCameraConnect_clicked()
{
    logMessage("正在连接相机...");
    
    auto devices = m_camera->EnumerateDevices();
    if (devices.empty()) {
        QMessageBox::warning(this, "警告", "未找到相机设备");
        return;
    }
    
    if (m_camera->OpenDevice(0)) {
        // 注意：不在这里调用StartGrabbing()，而是在开始预览时调用
        QMessageBox::information(this, "成功", "相机连接成功\n请点击\"开始预览\"查看实时画面");
        logMessage("相机连接成功，可以开始预览");
        
        // 启用预览按钮
        ui.btnStartPreview->setEnabled(true);
        ui.btnStopPreview->setEnabled(false);
    } else {
        QMessageBox::critical(this, "错误", QString::fromStdString(m_camera->GetLastError()));
    }
}

void TrackerCameraClib::on_btnCameraDisconnect_clicked()
{
    // 如果正在预览，先停止
    if (m_camera->IsContinuousGrabbing()) {
        m_camera->StopContinuousGrab();
    }
    
    m_camera->CloseDevice();
    logMessage("相机已断开");
    
    // 禁用预览按钮
    ui.btnStartPreview->setEnabled(false);
    ui.btnStopPreview->setEnabled(false);
    ui.labelImageDisplay->clear();
    ui.labelImageDisplay->setText("图像显示区域");
}

void TrackerCameraClib::on_btnStartPreview_clicked()
{
    if (!m_camera->IsConnected()) {
        QMessageBox::warning(this, "警告", "相机未连接，请先连接相机");
        logMessage("无法开始预览：相机未连接");
        return;
    }
    
    if (m_camera->IsContinuousGrabbing()) {
        logMessage("相机已经在预览中");
        return;
    }
    
    if (m_camera->StartContinuousGrab()) {
        logMessage("相机预览已开始");
        ui.btnStartPreview->setEnabled(false);
        ui.btnStopPreview->setEnabled(true);
        ui.btnCameraDisconnect->setEnabled(false);  // 预览时不允许断开
    } else {
        QMessageBox::warning(this, "错误", 
            QString("启动预览失败：%1").arg(QString::fromStdString(m_camera->GetLastError())));
        logMessage("启动预览失败：" + QString::fromStdString(m_camera->GetLastError()));
    }
}

void TrackerCameraClib::on_btnStopPreview_clicked()
{
    if (!m_camera->IsContinuousGrabbing()) {
        return;
    }
    
    m_camera->StopContinuousGrab();
    logMessage("相机预览已停止");
    
    ui.btnStartPreview->setEnabled(true);
    ui.btnStopPreview->setEnabled(false);
    ui.btnCameraDisconnect->setEnabled(true);
    
    // 清空显示
    ui.labelImageDisplay->clear();
    ui.labelImageDisplay->setText("图像显示区域");
}

void TrackerCameraClib::onNewImageCaptured(const QImage& image)
{
    if (image.isNull()) {
        return;
    }
    
    // 使用InteractiveImageLabel的UpdateImage方法，这样点击功能才能正常工作
    ui.labelImageDisplay->UpdateImage(image);
}

void TrackerCameraClib::on_btnCameraCapture_clicked()
{
    if (!m_camera->IsConnected()) {
        QMessageBox::warning(this, "警告", "相机未连接");
        return;
    }
    
    // 如果相机未在采集，临时启动采集
    bool needStop = false;
    if (!m_camera->IsGrabbing()) {
        m_camera->StartGrabbing();
        needStop = true;
    }
    
    cv::Mat image = m_camera->GrabFrame();
    if (!image.empty()) {
        QString filename = QString("data/calibration/images/image_%1.png")
            .arg(QDateTime::currentDateTime().toString("yyyyMMdd_hhmmss"));
        m_camera->SaveImage(image, filename.toStdString());
        logMessage("图像已保存: " + filename);
    }
    
    // 如果是临时启动的，停止采集
    if (needStop) {
        m_camera->StopGrabbing();
    }
}

// ========== 跟踪仪操作槽函数 ==========

void TrackerCameraClib::on_btnTrackerConnect_clicked()
{
    // 1. 读取UI中的跟踪仪IP
    QString trackerIP = ui.lineEditTrackerIP->text().trimmed();
    
    // 2. 验证IP格式
    QRegularExpression ipRegex("^((25[0-5]|2[0-4][0-9]|[01]?[0-9][0-9]?)\\.){3}(25[0-5]|2[0-4][0-9]|[01]?[0-9][0-9]?)$");
    if (!ipRegex.match(trackerIP).hasMatch()) {
        QMessageBox::warning(this, "警告", 
            "IP地址格式不正确\n\n正确格式：xxx.xxx.xxx.xxx\n例如：192.168.0.1");
        logMessage("错误：IP地址格式不正确");
        return;
    }
    
    // 3. 读取配置文件中的其他参数和UI中的模拟模式
    QSettings settings("setting.ini", QSettings::IniFormat);
    int trackerPort = settings.value("MESETTING/DefaultPort", 101).toInt();
    bool isSimulation = ui.checkBoxSimulation->isChecked();  // 从UI复选框读取
    
    // 4. 更新TrackerModule配置
    Hardware::TrackerConfig config = m_tracker->GetConfig();
    config.trackerIP = trackerIP.toStdString();
    config.trackerPort = trackerPort;
    config.isSimulator = isSimulation;
    m_tracker->SetConfig(config);
    
    // 5. 连接跟踪仪
    logMessage(QString("正在连接跟踪仪 [%1:%2]%3...")
        .arg(trackerIP)
        .arg(trackerPort)
        .arg(isSimulation ? " (模拟模式)" : ""));
    
    if (m_tracker->Connect()) {
        logMessage("✓ 跟踪仪连接成功");
        
        // 保存IP到配置文件
        settings.setValue("MESETTING/IP1", trackerIP);
        settings.sync();
        
        // 更新按钮状态
        ui.btnTrackerConnect->setEnabled(false);
        ui.btnTrackerDisconnect->setEnabled(true);
    } else {
        QString errorMsg = QString::fromStdString(m_tracker->GetLastError());
        logMessage("✗ 跟踪仪连接失败：" + errorMsg);
        
        QMessageBox::warning(this, "错误", 
            QString("跟踪仪连接失败\n\n%1\n\n请检查：\n"
                    "1. ME软件是否已启动\n"
                    "2. 跟踪仪IP地址是否正确\n"
                    "3. 网络连接是否正常\n"
                    "4. 跟踪仪硬件是否已开机")
            .arg(errorMsg));
    }
}

void TrackerCameraClib::on_btnTrackerDisconnect_clicked()
{
    m_tracker->Disconnect();

    // 更新按钮状态
    ui.btnTrackerConnect->setEnabled(true);
}

void TrackerCameraClib::on_btnTrackerInit_clicked()
{
    if (!m_tracker->IsConnected()) {
        QMessageBox::warning(this, "警告", "跟踪仪未连接");
        return;
    }
    
    logMessage("正在初始化跟踪仪...");
    if (m_tracker->InitializeTracker()) {
        QMessageBox::information(this, "成功", "跟踪仪初始化成功");
    }
}

void TrackerCameraClib::on_btnTrackerHome_clicked()
{
    if (!m_tracker->IsConnected()) {
        QMessageBox::warning(this, "警告", "跟踪仪未连接");
        return;
    }
    
    logMessage("正在回鸟巢...");
    m_tracker->Home();
}

// ========== 靶球测量槽函数 ==========
// 注意：这些按钮通过RPC调用ME软件的manualMeasure触发单点测量

void TrackerCameraClib::on_btnMeasureBall1_clicked()
{
    if (!m_tracker->IsConnected()) {
        QMessageBox::warning(this, "警告", "跟踪仪未连接");
        return;
    }
    
    logMessage("正在测量靶球1...");
    
    Hardware::MeasurePoint point;
    if (m_tracker->MeasureSinglePoint("Ball1", point)) {
        logMessage(QString("✓ 靶球1测量完成: (%1, %2, %3)")
            .arg(point.position.x, 8, 'f', 3).arg(point.position.y, 8, 'f', 3).arg(point.position.z, 8, 'f', 3));
    } else {
        logMessage("✗ 靶球1测量失败: " + QString::fromStdString(m_tracker->GetLastError()));
        QMessageBox::warning(this, "失败", 
            QString("靶球1测量失败\n\n%1").arg(QString::fromStdString(m_tracker->GetLastError())));
    }
}

void TrackerCameraClib::on_btnMeasureBall2_clicked()
{
    if (!m_tracker->IsConnected()) {
        QMessageBox::warning(this, "警告", "跟踪仪未连接");
        return;
    }
    
    logMessage("正在测量靶球2...");
    
    Hardware::MeasurePoint point;
    if (m_tracker->MeasureSinglePoint("Ball2", point)) {
        logMessage(QString("✓ 靶球2测量完成: (%1, %2, %3)")
            .arg(point.position.x, 8, 'f', 3).arg(point.position.y, 8, 'f', 3).arg(point.position.z, 8, 'f', 3));
    } else {
        logMessage("✗ 靶球2测量失败: " + QString::fromStdString(m_tracker->GetLastError()));
        QMessageBox::warning(this, "失败", 
            QString("靶球2测量失败\n\n%1").arg(QString::fromStdString(m_tracker->GetLastError())));
    }
}

void TrackerCameraClib::on_btnMeasureBall3_clicked()
{
    if (!m_tracker->IsConnected()) {
        QMessageBox::warning(this, "警告", "跟踪仪未连接");
        return;
    }
    
    logMessage("正在测量靶球3...");
    
    Hardware::MeasurePoint point;
    if (m_tracker->MeasureSinglePoint("Ball3", point)) {
        logMessage(QString("✓ 靶球3测量完成: (%1, %2, %3)")
            .arg(point.position.x, 8, 'f', 3).arg(point.position.y, 8, 'f', 3).arg(point.position.z, 8, 'f', 3));
    } else {
        logMessage("✗ 靶球3测量失败: " + QString::fromStdString(m_tracker->GetLastError()));
        QMessageBox::warning(this, "失败", 
            QString("靶球3测量失败\n\n%1").arg(QString::fromStdString(m_tracker->GetLastError())));
    }
}

void TrackerCameraClib::on_btnMeasureBall4_clicked()
{
    if (!m_tracker->IsConnected()) {
        QMessageBox::warning(this, "警告", "跟踪仪未连接");
        return;
    }
    
    logMessage("正在测量靶球4...");
    
    Hardware::MeasurePoint point;
    if (m_tracker->MeasureSinglePoint("Ball4", point)) {
        logMessage(QString("✓ 靶球4测量完成: (%1, %2, %3)")
            .arg(point.position.x, 8, 'f', 3).arg(point.position.y, 8, 'f', 3).arg(point.position.z, 8, 'f', 3));
    } else {
        logMessage("✗ 靶球4测量失败: " + QString::fromStdString(m_tracker->GetLastError()));
        QMessageBox::warning(this, "失败", 
            QString("靶球4测量失败\n\n%1").arg(QString::fromStdString(m_tracker->GetLastError())));
    }
}

// ========== 标定操作槽函数 ==========

void TrackerCameraClib::on_btnCalibrateCameraStart_clicked()
{
    if (!m_camera->IsConnected()) {
        QMessageBox::warning(this, "警告", "请先连接相机");
        return;
    }
    
    m_calibImageCount = 0;
    m_calibration->ClearCalibrationImages();
    
    logMessage("========== 开始相机内参标定 ==========");
    
    QMessageBox::information(this, "提示", 
        "开始相机内参标定流程\n\n"
        "请按以下步骤操作：\n"
        "1. 移动标定板到不同位置和角度\n"
        "2. 每个位置点击“采集标定图像”按钮\n"
        "3. 建议采集15-20张图像\n"
        "4. 采集完成后点击“执行相机内参标定”按钮");
}

void TrackerCameraClib::on_btnCaptureCalibImage_clicked()
{
    if (!m_camera->IsConnected()) {
        QMessageBox::warning(this, "警告", "相机未连接");
        return;
    }
    
    // 如果相机未在采集，临时启动采集
    bool needStop = false;
    if (!m_camera->IsGrabbing()) {
        m_camera->StartGrabbing();
        needStop = true;
    }
    
    // 采集图像
    cv::Mat image = m_camera->GrabFrame();
    
    // 如果是临时启动的，停止采集
    if (needStop) {
        m_camera->StopGrabbing();
    }
    
    if (image.empty()) {
        QMessageBox::warning(this, "警告", "图像采集失败");
        return;
    }
    
    // 保存图像到文件
    QString filename = QString("data/calibration/images/calib_%1.png")
        .arg(QDateTime::currentDateTime().toString("yyyyMMdd_hhmmss"));
    m_camera->SaveImage(image, filename.toStdString());
    
    // 添加到标定模块
    std::string imageId = filename.toStdString();
    if (m_calibration->AddCalibrationImage(image, imageId)) {
        m_calibImageCount++;
        int totalCount = m_calibration->GetCalibrationImageCount();
        logMessage(QString("标定图像已添加 [%1/%2] - 角点检测成功")
            .arg(totalCount).arg("15-20"));
        
        QMessageBox::information(this, "成功", 
            QString("已采集 %1 张标定图像\n角点检测成功！\n\n"
                    "建议采集15-20张图像。").arg(totalCount));
    } else {
        logMessage("角点检测失败，请确保标定板完整且清晰可见");
        QMessageBox::warning(this, "警告", 
            "角点检测失败！\n\n"
            "请确保：\n"
            "1. 标定板完整在视野内\n"
            "2. 标定板清晰对焦\n"
            "3. 光照充足均匀\n"
            "4. 标定板没有遮挡或变形");
    }
}

void TrackerCameraClib::on_btnCalibrateCamera_clicked()
{
    int count = m_calibration->GetCalibrationImageCount();
    if (count < 3) {
        QMessageBox::warning(this, "警告", 
            QString("标定图像数量不足！\n\n"
                    "当前：%1 张\n"
                    "最少：3 张\n"
                    "建议：15-20 张\n\n"
                    "请先点击'开始采集标定图像'，然后点击'采集标定图像'采集更多图像。").arg(count));
        return;
    }
    
    if (count < 10) {
        auto reply = QMessageBox::question(this, "确认", 
            QString("当前只有 %1 张标定图像，建议采集15-20张以获得更好的标定精度。\n\n"
                    "是否继续标定？").arg(count),
            QMessageBox::Yes | QMessageBox::No);
        if (reply == QMessageBox::No) {
            return;
        }
    }
    
    logMessage(QString("========== 开始相机内参标定 =========="));
    logMessage(QString("标定图像数量: %1 张").arg(count));
    
    auto intrinsics = m_calibration->CalibrateCamera();
    if (!intrinsics.K.empty()) {
        logMessage(QString("相机内参标定完成！重投影误差: %1 像素").arg(intrinsics.reprojectionError));
        logMessage("========== 标定完成 ==========");
        
        QMessageBox::information(this, "成功", 
            QString("相机内参标定完成！\n\n"
                    "重投影误差: %1 像素\n"
                    "标定图像数量: %2 张\n\n"
                    "建议保存标定结果。").arg(intrinsics.reprojectionError).arg(count));
    } else {
        logMessage("相机内参标定失败: " + QString::fromStdString(m_calibration->GetLastError()));
        QMessageBox::critical(this, "错误", 
            QString("相机内参标定失败！\n\n错误: %1")
                .arg(QString::fromStdString(m_calibration->GetLastError())));
    }
}

void TrackerCameraClib::on_btnCalibrateHandEye_clicked()
{
    if (!m_calibration->IsIntrinsicsCalibrated()) {
        QMessageBox::warning(this, "警告", 
            "请先完成相机内参标定！\n\n"
            "手眼标定需要使用相机内参。");
        return;
    }
    
    m_calibPairCount = 0;
    m_handEye->ClearCalibrationPairs();
    
    logMessage("========== 开始手眼标定数据采集 ==========");
    
    QMessageBox::information(this, "提示",
        "开始手眼标定流程\n\n"
        "请按以下步骤操作：\n"
        "1. 将标定板放置在不同位置\n"
        "2. 点击'采集图像'获取相机图像\n"
        "3. 依次点击'测量靶球1/2/3/4'\n"
        "4. 点击'添加标定数据对'\n"
        "5. 重复步骤1-4，至少采集10组数据\n"
        "6. 点击'执行手眼标定'");
}

void TrackerCameraClib::on_btnAddCalibPair_clicked()
{
    // 1. 检查连接状态
    if (!m_camera->IsConnected() || !m_tracker->IsConnected()) {
        QMessageBox::warning(this, "警告", "请先连接相机和跟踪仪");
        return;
    }
    
    // 2. 检查相机内参是否已标定
    if (!m_calibration->IsIntrinsicsCalibrated()) {
        QMessageBox::warning(this, "警告", "请先完成相机内参标定");
        return;
    }
    
    logMessage("正在添加标定数据对...");
    
    // 3. 从ME软件读取已测量的靶球坐标
    std::vector<std::string> ballNames = {"Ball1", "Ball2", "Ball3", "Ball4"};
    std::vector<Hardware::MeasurePoint> measuredBalls;
    
    try {
        // 使用getAllPointInfo获取所有点
        std::vector<Hardware::MeasurePoint> allPoints = m_tracker->GetAllPointsInfo();
        
        logMessage(QString("从ME软件读取到%1个点").arg(allPoints.size()));
        
        // 查找Ball1-Ball4
        for (const auto& ballName : ballNames) {
            bool found = false;
            for (const auto& point : allPoints) {
                if (point.pointName == ballName && point.isValid) {
                    measuredBalls.push_back(point);
                    logMessage(QString("✓ %1: (%.2f, %.2f, %.2f)")
                        .arg(QString::fromStdString(ballName))
                        .arg(point.position.x)
                        .arg(point.position.y)
                        .arg(point.position.z));
                    found = true;
                    break;
                }
            }
            
            if (!found) {
                logMessage(QString("✗ 未找到靶球：%1").arg(QString::fromStdString(ballName)));
                QMessageBox::warning(this, "警告", 
                    QString("未找到靶球：%1\n\n请先在ME软件中测量所有4个靶球\n\n"
                            "操作步骤：\n"
                            "1. 在ME软件中依次点击Ball1, Ball2, Ball3, Ball4\n"
                            "2. 手动测量每个靶球\n"
                            "3. 返回本软件点击'添加标定数据对'")
                    .arg(QString::fromStdString(ballName)));
                return;
            }
        }
        
        // 验证是否有4个球
        if (measuredBalls.size() != 4) {
            QMessageBox::warning(this, "警告", 
                QString("只找到%1个靶球，需要4个\n\n请确保在ME软件中测量了Ball1, Ball2, Ball3, Ball4")
                .arg(measuredBalls.size()));
            return;
        }
        
        logMessage("✓ 已获取4个靶球坐标");
        
    } catch (const std::exception& e) {
        logMessage(QString("获取靶球坐标失败：%1").arg(e.what()));
        QMessageBox::warning(this, "错误", 
            QString("获取靶球坐标失败：%1\n\n请确保跟踪仪已连接且ME软件正常运行").arg(e.what()));
        return;
    }
    
    // 4. 相机采集图像并估计位姿
    cv::Mat image = m_camera->GrabFrame();
    if (image.empty()) {
        QMessageBox::warning(this, "警告", "图像采集失败");
        return;
    }
    
    CalibData::BoardPose cameraPose;
    if (!m_calibration->EstimateBoardPose(image, cameraPose)) {
        QMessageBox::warning(this, "警告", 
            "相机位姿估计失败\n\n请确保：\n"
            "1. 标定板完整在相机视野内\n"
            "2. 标定板清晰对焦\n"
            "3. 光照充足均匀");
        return;
    }
    
    logMessage("✓ 相机位姿估计成功");
    
    // 5. 从靶球坐标计算标定板位姿
    CalibData::BoardPose trackerPose;
    std::vector<cv::Point3d> ballPositions;
    for (const auto& ball : measuredBalls) {
        ballPositions.push_back(ball.position);
    }
    
    // 获取靶球在标定板坐标系下的位置
    CalibData::TargetBallPositions ballConfig;
    std::vector<cv::Point3f> ballPositionsInBoard = ballConfig.toVector();
    
    // 计算标定板位姿
    if (!m_tracker->CalculateBoardPoseFromBalls(ballPositions, ballPositionsInBoard, trackerPose)) {
        QMessageBox::warning(this, "警告", "标定板位姿计算失败");
        return;
    }
    
    logMessage("✓ 跟踪仪位姿计算成功");
    
    // 6. 显示本组数据对的位姿信息
    logMessage(QString("\n========== 第%1组标定数据对 ==========").arg(m_calibPairCount + 1));
    
    // 显示相机系下标定板位姿 (T_C_B)
    logMessage("【相机坐标系 → 标定板坐标系】变换矩阵 T_C_B:");
    logMessage(QString("  [%1, %2, %3, %4]")
        .arg(cameraPose.T.at<double>(0, 0), 10, 'f', 6)
        .arg(cameraPose.T.at<double>(0, 1), 10, 'f', 6)
        .arg(cameraPose.T.at<double>(0, 2), 10, 'f', 6)
        .arg(cameraPose.T.at<double>(0, 3), 10, 'f', 6));
    logMessage(QString("  [%1, %2, %3, %4]")
        .arg(cameraPose.T.at<double>(1, 0), 10, 'f', 6)
        .arg(cameraPose.T.at<double>(1, 1), 10, 'f', 6)
        .arg(cameraPose.T.at<double>(1, 2), 10, 'f', 6)
        .arg(cameraPose.T.at<double>(1, 3), 10, 'f', 6));
    logMessage(QString("  [%1, %2, %3, %4]")
        .arg(cameraPose.T.at<double>(2, 0), 10, 'f', 6)
        .arg(cameraPose.T.at<double>(2, 1), 10, 'f', 6)
        .arg(cameraPose.T.at<double>(2, 2), 10, 'f', 6)
        .arg(cameraPose.T.at<double>(2, 3), 10, 'f', 6));
    logMessage(QString("  [%1, %2, %3, %4]")
        .arg(cameraPose.T.at<double>(3, 0), 10, 'f', 6)
        .arg(cameraPose.T.at<double>(3, 1), 10, 'f', 6)
        .arg(cameraPose.T.at<double>(3, 2), 10, 'f', 6)
        .arg(cameraPose.T.at<double>(3, 3), 10, 'f', 6));
    
    logMessage(QString("  平移向量 t (mm): [%1, %2, %3]")
        .arg(cameraPose.tvec.at<double>(0), 8, 'f', 3)
        .arg(cameraPose.tvec.at<double>(1), 8, 'f', 3)
        .arg(cameraPose.tvec.at<double>(2), 8, 'f', 3));
    
    // 显示跟踪仪系下标定板位姿 (T_T_B)
    logMessage("\n【跟踪仪坐标系 → 标定板坐标系】变换矩阵 T_T_B:");
    logMessage(QString("  [%1, %2, %3, %4]")
        .arg(trackerPose.T.at<double>(0, 0), 10, 'f', 6)
        .arg(trackerPose.T.at<double>(0, 1), 10, 'f', 6)
        .arg(trackerPose.T.at<double>(0, 2), 10, 'f', 6)
        .arg(trackerPose.T.at<double>(0, 3), 10, 'f', 6));
    logMessage(QString("  [%1, %2, %3, %4]")
        .arg(trackerPose.T.at<double>(1, 0), 10, 'f', 6)
        .arg(trackerPose.T.at<double>(1, 1), 10, 'f', 6)
        .arg(trackerPose.T.at<double>(1, 2), 10, 'f', 6)
        .arg(trackerPose.T.at<double>(1, 3), 10, 'f', 6));
    logMessage(QString("  [%1, %2, %3, %4]")
        .arg(trackerPose.T.at<double>(2, 0), 10, 'f', 6)
        .arg(trackerPose.T.at<double>(2, 1), 10, 'f', 6)
        .arg(trackerPose.T.at<double>(2, 2), 10, 'f', 6)
        .arg(trackerPose.T.at<double>(2, 3), 10, 'f', 6));
    logMessage(QString("  [%1, %2, %3, %4]")
        .arg(trackerPose.T.at<double>(3, 0), 10, 'f', 6)
        .arg(trackerPose.T.at<double>(3, 1), 10, 'f', 6)
        .arg(trackerPose.T.at<double>(3, 2), 10, 'f', 6)
        .arg(trackerPose.T.at<double>(3, 3), 10, 'f', 6));
    
    logMessage(QString("  平移向量 t (mm): [%1, %2, %3]")
        .arg(trackerPose.tvec.at<double>(0), 8, 'f', 3)
        .arg(trackerPose.tvec.at<double>(1), 8, 'f', 3)
        .arg(trackerPose.tvec.at<double>(2), 8, 'f', 3));
    
    logMessage("==========================================\n");
    
    // 7. 添加数据对
    m_handEye->AddCalibrationPair(cameraPose, trackerPose, m_calibPairCount);
    m_calibPairCount++;
    
    logMessage(QString("✓ 已添加第%1组标定数据对").arg(m_calibPairCount));
    
    // 7. 提示用户
    if (m_calibPairCount < 3) {
        QMessageBox::information(this, "提示", 
            QString("已添加第%1组数据对\n\n"
                    "至少需要3组，建议采集10-15组以获得更好精度\n\n"
                    "下一步操作：\n"
                    "1. 改变标定板姿态（旋转或移动）\n"
                    "2. 在ME软件中重新测量4个靶球\n"
                    "3. 返回本软件点击'添加标定数据对'")
            .arg(m_calibPairCount));
    } else {
        QMessageBox::information(this, "提示", 
            QString("已添加第%1组数据对\n\n"
                    "可以继续添加更多数据对（建议10-15组），\n"
                    "或点击'执行手眼标定'开始标定")
            .arg(m_calibPairCount));
    }
}

void TrackerCameraClib::on_btnCalibrateHandEyeStart_clicked()
{
    // 1. 检查连接状态
    if (!m_camera->IsConnected() || !m_tracker->IsConnected()) {
        QMessageBox::warning(this, "警告", "请先连接相机和跟踪仪");
        return;
    }
    
    // 2. 检查相机内参是否已标定
    if (!m_calibration->IsIntrinsicsCalibrated()) {
        QMessageBox::warning(this, "警告", "请先完成相机内参标定");
        return;
    }
    
    // 3. 检查数据对数量
    int count = m_handEye->GetPairCount();
    if (count < 3) {
        QMessageBox::warning(this, "警告",
            QString("标定数据对数量不足（当前%1组，至少需要3组）\n\n"
                    "请继续采集标定数据对：\n"
                    "1. 改变标定板姿态\n"
                    "2. 在ME软件中测量4个靶球\n"
                    "3. 点击'添加标定数据对'")
            .arg(count));
        return;
    }
    
    // 4. 确认开始标定
    QMessageBox::StandardButton reply = QMessageBox::question(this, "确认", 
        QString("即将开始手眼标定\n\n"
                "数据对数量：%1组\n"
                "标定方法：Tsai-Lenz\n\n"
                "是否继续？")
        .arg(count),
        QMessageBox::Yes | QMessageBox::No);
    
    if (reply != QMessageBox::Yes) {
        return;
    }
    
    logMessage(QString("开始手眼标定，共%1组数据对...").arg(count));
    
    // 5. 执行标定
    auto result = m_handEye->CalibrateHandEye(cv::CALIB_HAND_EYE_TSAI);
    
    // 6. 显示结果
    if (!result.R_TC.empty()) {
        logMessage("✓ 手眼标定成功");
        
        // 7. 自动配置PixelToTrackerModule（用于目标定位功能）
        m_pixelToTracker->SetCameraIntrinsics(m_calibration->GetCameraIntrinsics());
        m_pixelToTracker->SetHandEyeTransform(result);
        logMessage("✓ 目标定位模块已配置");
        logMessage(QString("  平均误差: %1 mm").arg(result.error, 8, 'f', 3));
        
        // 8. 自动保存手眼标定结果
        // 确保目录存在
        QDir calibDir;
        if (!calibDir.exists("data/calibration")) {
            calibDir.mkpath("data/calibration");
        }
        
        QString handEyeFile = "data/calibration/hand_eye_result.yml";
        if (Common::DataManager::SaveHandEyeResult(result, handEyeFile)) {
            logMessage("✓ 手眼标定结果已自动保存: " + handEyeFile);
        } else {
            logMessage("✗ 手眼标定结果保存失败");
        }
        
        QMessageBox::information(this, "成功",
            QString("手眼标定完成！\n\n"
                    "平均误差: %1 mm\n"
                    "数据对数量: %2组\n\n"
                    "标定结果已自动保存")
            .arg(result.error, 8, 'f', 3)
            .arg(count));
    } else {
        logMessage("✗ 手眼标定失败");
        QMessageBox::warning(this, "失败",
            "手眼标定失败\n\n"
            "可能原因：\n"
            "1. 数据对质量不佳\n"
            "2. 标定板姿态变化不够多样\n"
            "3. 测量误差过大\n\n"
            "建议：\n"
            "1. 增加数据对数量（10-15组）\n"
            "2. 确保标定板姿态变化充分\n"
            "3. 检查测量精度");
    }
}

// ========== 数据管理槽函数 ==========

void TrackerCameraClib::on_btnSaveResults_clicked()
{
    QString dir = QFileDialog::getExistingDirectory(this, "选择保存目录", 
        "data/calibration");
    if (dir.isEmpty()) return;
    
    // 保存相机内参
    if (m_calibration->IsIntrinsicsCalibrated()) {
        QString filename = dir + "/camera_intrinsics.yml";
        if (Common::DataManager::SaveCameraIntrinsics(
            m_calibration->GetCameraIntrinsics(), filename)) {
            logMessage("相机内参已保存: " + filename);
        }
    }
    
    // 保存手眼标定结果
    if (m_handEye->IsCalibrated()) {
        QString filename = dir + "/hand_eye_result.yml";
        if (Common::DataManager::SaveHandEyeResult(
            m_handEye->GetHandEyeResult(), filename)) {
            logMessage("手眼标定结果已保存: " + filename);
        }
    }
    
    QMessageBox::information(this, "成功", "标定结果已保存");
}

void TrackerCameraClib::on_btnLoadResults_clicked()
{
    QString dir = QFileDialog::getExistingDirectory(this, "选择加载目录",
        "data/calibration");
    if (dir.isEmpty()) return;
    
    // 加载相机内参
    QString intrinsicsFile = dir + "/camera_intrinsics.yml";
    CalibData::CameraIntrinsics intrinsics;
    if (Common::DataManager::LoadCameraIntrinsics(intrinsicsFile, intrinsics)) {
        m_calibration->SetCameraIntrinsics(intrinsics);
        logMessage("相机内参已加载: " + intrinsicsFile);
    }
    
    // 加载手眼标定结果
    QString handEyeFile = dir + "/hand_eye_result.yml";
    CalibData::HandEyeResult result;
    if (Common::DataManager::LoadHandEyeResult(handEyeFile, result)) {
        m_handEye->SetHandEyeResult(result);
        logMessage("手眼标定结果已加载: " + handEyeFile);
    }
    
    QMessageBox::information(this, "成功", "标定结果已加载");
}

// ========== 窗口事件 ==========

// ========== 平面标定槽函数 ==========

void TrackerCameraClib::on_btnStartPlaneCalib_clicked()
{
    logMessage("========== 开始平面标定 ==========");
    
    // 检查前置条件
    if (!m_camera || !m_camera->IsConnected()) {
        QMessageBox::warning(this, "警告", "请先连接相机！");
        return;
    }
    
    if (!m_tracker || !m_tracker->IsConnected()) {
        QMessageBox::warning(this, "警告", "请先连接跟踪仪！");
        return;
    }
    
    if (!m_calibration->IsIntrinsicsCalibrated()) {
        QMessageBox::warning(this, "警告", "请先完成相机内参标定！");
        return;
    }
    
    if (!m_handEye->IsCalibrated()) {
        QMessageBox::warning(this, "警告", "请先完成手眼标定！");
        return;
    }
    
    // 配置PixelToTrackerModule
    m_pixelToTracker->SetCameraIntrinsics(m_calibration->GetCameraIntrinsics());
    m_pixelToTracker->SetHandEyeTransform(m_handEye->GetHandEyeResult());
    
    // 清空之前的平面点
    m_pixelToTracker->ClearPlanePoints();
    ui.labelImageDisplay->ClearPlanePoints();
    
    // 启用平面标定模式
    m_isPlaneCalibrating = true;
    ui.btnAddPlanePoint->setEnabled(true);
    ui.btnFitPlane->setEnabled(false);
    ui.btnSavePlane->setEnabled(false);
    
    // 更新显示
    ui.labelPlaneInfo->setText("平面点数: 0\nRMS误差: -- mm");
    ui.labelImageDisplay->SetOverlayItems(InteractiveImageLabel::PLANE_POINTS);
    ui.labelImageDisplay->ResetZoom();  // 重置缩放
    
    logMessage("✓ 平面标定模式已启动");
    logMessage("  请在图像上点击平面上的点，跟踪仪将测量其3D坐标");
    logMessage("  至少需要3个点，建议5-10个点");
    logMessage("  💡 提示：使用鼠标滚轮可以放大/缩小图像，方便查看激光点");
    logMessage("  📌 注意：使用表面测量模式，激光可以打到任意物体表面，无需靶球");
    
    QMessageBox::information(this, "平面标定说明",
        "平面标定操作流程：\n\n"
        "1. 点击\"添加平面点\"按钮\n"
        "2. 在图像上点击一个点（像素坐标）\n"
        "3. 手动控制激光跟踪仪，让激光打到该点对应的物体表面\n"
        "4. 在ME软件中确认测量（表面测量模式）\n"
        "5. 重复步骤1-4，至少添加3个点（建议5-10个点）\n\n");
}

void TrackerCameraClib::on_btnAddPlanePoint_clicked()
{
    if (!m_isPlaneCalibrating) {
        return;
    }
    
    logMessage("请在图像上点击平面上的一个点...");
    
    // 启用图像点击模式
    ui.labelImageDisplay->EnableClickMode(true);
    
    // 临时禁用按钮，等待点击
    ui.btnAddPlanePoint->setEnabled(false);
}

void TrackerCameraClib::on_btnFitPlane_clicked()
{
    logMessage("正在拟合平面...");
    
    if (m_pixelToTracker->FitPlane()) {
        auto plane = m_pixelToTracker->GetFittedPlane();
        
        logMessage(QString("✓ 平面拟合成功"));
        logMessage(QString("  法向量: (%1, %2, %3)")
            .arg(plane.normal[0], 8, 'f', 3).arg(plane.normal[1], 8, 'f', 3).arg(plane.normal[2], 8, 'f', 3));
        logMessage(QString("  常数项 d: %1 mm").arg(plane.d, 8, 'f', 3));
        logMessage(QString("  RMS误差: %1 mm").arg(plane.rmsError, 8, 'f', 3));
        
        // 更新显示
        ui.labelPlaneInfo->setText(QString("平面点数: %1\nRMS误差: %2 mm")
            .arg(plane.pointCount).arg(plane.rmsError, 0, 'f', 3));
        
        // 启用保存按钮
        ui.btnSavePlane->setEnabled(true);
        ui.btnSelectTarget->setEnabled(true);
        
        // 结束平面标定模式
        m_isPlaneCalibrating = false;
        ui.btnAddPlanePoint->setEnabled(false);
        ui.btnFitPlane->setEnabled(false);
        
        QMessageBox::information(this, "成功", 
            QString("平面拟合成功！\nRMS误差: %1 mm").arg(plane.rmsError, 0, 'f', 3));
    } else {
        logMessage("✗ 平面拟合失败: " + QString::fromStdString(m_pixelToTracker->GetLastError()));
        QMessageBox::warning(this, "失败", "平面拟合失败！\n" + 
            QString::fromStdString(m_pixelToTracker->GetLastError()));
    }
}

void TrackerCameraClib::on_btnSavePlane_clicked()
{
    QString filename = QFileDialog::getSaveFileName(this, "保存平面参数", 
        "./calibration_data/plane_params.json", "JSON Files (*.json)");
    
    if (filename.isEmpty()) {
        return;
    }
    
    if (m_pixelToTracker->SavePlaneToFile(filename.toStdString())) {
        logMessage("✓ 平面参数已保存: " + filename);
        QMessageBox::information(this, "成功", "平面参数已保存！");
    } else {
        logMessage("✗ 保存平面参数失败");
        QMessageBox::warning(this, "失败", "保存平面参数失败！");
    }
}

void TrackerCameraClib::on_btnLoadPlane_clicked()
{
    QString filename = QFileDialog::getOpenFileName(this, "加载平面参数", 
        "./calibration_data", "JSON Files (*.json)");
    
    if (filename.isEmpty()) {
        return;
    }
    
    if (m_pixelToTracker->LoadPlaneFromFile(filename.toStdString())) {
        auto plane = m_pixelToTracker->GetFittedPlane();
        
        logMessage("✓ 平面参数已加载: " + filename);
        logMessage(QString("  法向量: (%1, %2, %3)")
            .arg(plane.normal[0], 8, 'f', 3).arg(plane.normal[1], 8, 'f', 3).arg(plane.normal[2], 8, 'f', 3));
        logMessage(QString("  RMS误差: %1 mm").arg(plane.rmsError, 8, 'f', 3));
        
        // 更新显示
        ui.labelPlaneInfo->setText(QString("平面点数: %1\nRMS误差: %2 mm")
            .arg(plane.pointCount).arg(plane.rmsError, 0, 'f', 3));
        
        // 启用目标选择
        ui.btnSelectTarget->setEnabled(true);
        
        QMessageBox::information(this, "成功", "平面参数已加载！");
    } else {
        logMessage("✗ 加载平面参数失败");
        QMessageBox::warning(this, "失败", "加载平面参数失败！");
    }
}

// ========== 目标定位槽函数 ==========

void TrackerCameraClib::on_btnSelectTarget_clicked()
{
    logMessage("请在图像上点击目标像素...");
    
    // 启用图像点击模式
    ui.labelImageDisplay->EnableClickMode(true);
    ui.labelImageDisplay->SetOverlayItems(InteractiveImageLabel::TARGET_PIXEL);
    
    // 临时禁用按钮
    ui.btnSelectTarget->setEnabled(false);
}

void TrackerCameraClib::on_btnPointLaser_clicked()
{
    if (!m_hasTargetPixel) {
        QMessageBox::warning(this, "警告", "请先选择目标像素！");
        return;
    }
    
    logMessage("正在计算目标3D坐标...");
    
    // 像素到跟踪仪坐标转换
    auto result = m_pixelToTracker->PixelToTrackerCoordinate(m_selectedTargetPixel);
    
    if (!result.success) {
        logMessage("✗ 坐标转换失败: " + QString::fromStdString(result.errorMessage));
        QMessageBox::warning(this, "失败", "坐标转换失败！\n" + 
            QString::fromStdString(result.errorMessage));
        return;
    }
    
    logMessage(QString("✓ 目标3D坐标: (%1, %2, %3) mm")
        .arg(result.point3D_Tracker.x, 8, 'f', 3)
        .arg(result.point3D_Tracker.y, 8, 'f', 3)
        .arg(result.point3D_Tracker.z, 8, 'f', 3));
    
    // 更新显示
    ui.labelTargetInfo->setText(QString("目标像素: (%1, %2)\n3D坐标: (%3, %4, %5) mm")
        .arg(m_selectedTargetPixel.x, 8, 'f', 1).arg(m_selectedTargetPixel.y, 8, 'f', 1)
        .arg(result.point3D_Tracker.x, 8, 'f', 2)
        .arg(result.point3D_Tracker.y, 8, 'f', 2)
        .arg(result.point3D_Tracker.z, 8, 'f', 2));
    
    // 控制激光指向目标
    logMessage("正在控制激光指向目标...");
    
    if (m_tracker->PointAt(result.point3D_Tracker)) {
        logMessage("✓ 激光已指向目标");
        QMessageBox::information(this, "成功", "激光已指向目标！");
    } else {
        logMessage("✗ 激光指向失败: " + QString::fromStdString(m_tracker->GetLastError()));
        QMessageBox::warning(this, "失败", "激光指向失败！\n" + 
            QString::fromStdString(m_tracker->GetLastError()));
    }
}

void TrackerCameraClib::on_comboDetectionMode_currentIndexChanged(int index)
{
    if (index == 0) {
        // 手动点击模式
        logMessage("检测模式: 手动点击");
    } else if (index == 1) {
        // 十字检测模式（未实现）
        logMessage("检测模式: 十字检测（未实现）");
        QMessageBox::information(this, "提示", "十字检测功能尚未实现，请使用手动点击模式。");
        ui.comboDetectionMode->setCurrentIndex(0);
    }
}

// ========== 图像点击处理 ==========

void TrackerCameraClib::onImagePixelClicked(const QPoint& pixel)
{
    logMessage(QString("图像点击: (%1, %2)").arg(pixel.x()).arg(pixel.y()));
    
    cv::Point2f cvPixel(pixel.x(), pixel.y());
    
    // ========== 判断当前模式 ==========
    
    // 1. 视觉伺服实验模式
    if (m_visualServoClickMode && m_visualServoWidget) {
        m_visualServoWidget->SetTargetPixel(cvPixel);
        return;
    }
    
    // 2. 平面标定模式
    if (m_isPlaneCalibrating) {
        // 平面标定模式：添加平面点
        logMessage("正在测量平面点...");
        
        // 暂停相机预览（避免线程竞争导致RPC超时）
        bool wasPreviewRunning = m_camera->IsContinuousGrabbing();
        if (wasPreviewRunning) {
            logMessage("  暂停相机预览以进行测量...");
            m_camera->StopContinuousGrab();
            QThread::msleep(100);  // 等待线程完全停止
        }
        
        // 使用跟踪仪测量该点（表面测量，无需靶球）
        Hardware::MeasurePoint measuredPoint;
        QString pointName = QString("PlanePoint_%1").arg(m_pixelToTracker->GetPlanePointCount() + 1);
        
        // 使用MeasureSurfacePoint进行表面测量（可以测量任意物体表面）
        if (m_tracker->MeasureSinglePoint(pointName.toStdString(), measuredPoint)) {
            cv::Point3d point3D(measuredPoint.position.x, measuredPoint.position.y, measuredPoint.position.z);
            
            // 添加到PixelToTrackerModule
            m_pixelToTracker->AddPlanePoint(cvPixel, point3D);
            
            // 添加到图像显示
            int pointId = m_pixelToTracker->GetPlanePointCount();
            ui.labelImageDisplay->AddPlanePoint(cvPixel, pointId);
            
            logMessage(QString("✓ 平面点 %1: 像素(%2, %3) -> 3D(%4, %5, %6)")
                .arg(pointId)
                .arg(cvPixel.x, 0, 'f', 3).arg(cvPixel.y, 0, 'f', 3)
                .arg(point3D.x, 0, 'f', 3).arg(point3D.y, 0, 'f', 3).arg(point3D.z, 0, 'f', 3));
            
            // 更新显示
            ui.labelPlaneInfo->setText(QString("平面点数: %1\nRMS误差: -- mm").arg(pointId));
            
            // 重新启用添加按钮
            ui.btnAddPlanePoint->setEnabled(true);
            
            // 如果点数>=3，启用拟合按钮
            if (pointId >= 3) {
                ui.btnFitPlane->setEnabled(true);
            }
        } else {
            logMessage("✗ 测量失败: " + QString::fromStdString(m_tracker->GetLastError()));
            QMessageBox::warning(this, "失败", "测量失败！\n" + 
                QString::fromStdString(m_tracker->GetLastError()));
            
            // 重新启用添加按钮
            ui.btnAddPlanePoint->setEnabled(true);
        }
        
        // 恢复相机预览
        if (wasPreviewRunning) {
            logMessage("  恢复相机预览...");
            m_camera->StartContinuousGrab();
        }
        
        // 禁用点击模式
        ui.labelImageDisplay->EnableClickMode(false);
        
    } else {
        // 目标定位模式：选择目标像素
        m_selectedTargetPixel = cvPixel;
        m_hasTargetPixel = true;
        
        // 显示在图像上
        ui.labelImageDisplay->SetTargetPixel(cvPixel);
        
        logMessage(QString("✓ 已选择目标像素: (%1, %2)").arg(cvPixel.x, 0, 'f', 3).arg(cvPixel.y, 0, 'f', 3));
        
        // 更新显示
        ui.labelTargetInfo->setText(QString("目标像素: (%1, %2)\n3D坐标: -- mm")
            .arg(cvPixel.x, 0, 'f', 3).arg(cvPixel.y, 0, 'f', 3));
        
        // 启用激光指向按钮
        ui.btnPointLaser->setEnabled(true);
        
        // 重新启用选择按钮
        ui.btnSelectTarget->setEnabled(true);
        
        // 禁用点击模式
        ui.labelImageDisplay->EnableClickMode(false);
    }
}

// ========== 手眼标定验证测试 ==========

void TrackerCameraClib::on_btnHandEyeVerifyTest_clicked()
{
    logMessage("========== 手眼标定验证测试 ==========");
    
    // 检查前置条件
    if (!m_calibration->IsIntrinsicsCalibrated()) {
        QMessageBox::warning(this, "错误", "相机未标定！");
        return;
    }
    
    if (!m_handEye->IsCalibrated()) {
        QMessageBox::warning(this, "错误", "手眼标定未完成！");
        return;
    }
    
    if (!m_tracker->IsConnected()) {
        QMessageBox::warning(this, "错误", "跟踪仪未连接！");
        return;
    }
    
    logMessage("验证方法：让激光指向标定板的第1个内角点 (0,0,0)");
    logMessage("请确保标定板可见且稳定");
    
    // 拍摄图像
    logMessage("正在拍摄图像...");
    cv::Mat image = m_camera->GrabFrame(3000);
    if (image.empty()) {
        logMessage("✗ 图像采集失败");
        QMessageBox::warning(this, "失败", "图像采集失败！");
        return;
    }
    
    logMessage(QString("✓ 图像采集成功 (%1x%2)").arg(image.cols).arg(image.rows));
    
    // 检测标定板并计算相机看到的标定板位姿 T_C_B
    CalibData::BoardPose T_C_B_pose;
    if (!m_calibration->EstimateBoardPose(image, T_C_B_pose)) {
        logMessage("✗ 标定板检测失败");
        QMessageBox::warning(this, "失败", "标定板检测失败！\n请确保标定板完整且清晰可见。");
        return;
    }
    
    logMessage("✓ 标定板检测成功");
    logMessage(QString("  T_C_B 平移: [%1, %2, %3] mm")
        .arg(T_C_B_pose.T.at<double>(0,3), 0, 'f', 2)
        .arg(T_C_B_pose.T.at<double>(1,3), 0, 'f', 2)
        .arg(T_C_B_pose.T.at<double>(2,3), 0, 'f', 2));
    
    // 测量4个靶球，计算跟踪仪看到的标定板位姿 T_T_B
    logMessage("\n正在测量4个靶球...");
    
    QMessageBox::information(this, "准备测量", 
        "接下来需要测量4个靶球\n\n"
        "每个靶球测量前都会弹出提示\n"
        "请在ME中完成测量后点击[确定]");
    
    std::vector<cv::Point3d> ballPositions_T;
    for (int i = 1; i <= 4; i++) {
        QMessageBox msgBox(this);
        msgBox.setWindowTitle("准备测量靶球");
        msgBox.setText(QString::fromUtf8("靶球%1\n\n"
                              "请执行以下操作：\n"
                              "1. 在ME软件中瞄准靶球%1\n"
                              "2. 在ME中点击测量按钮\n"
                              "3. 测量完成后，点击下方[确定]按钮")
                      .arg(i));
        msgBox.setIcon(QMessageBox::Information);
        msgBox.setStandardButtons(QMessageBox::Ok | QMessageBox::Cancel);
        
        if (msgBox.exec() == QMessageBox::Cancel) {
            logMessage("用户取消测量");
            return;
        }
        
        QString ballName = QString("Ball%1").arg(i);
        Hardware::MeasurePoint measuredPoint;
        
        if (!m_tracker->MeasureSinglePoint(ballName.toStdString(), measuredPoint)) {
            logMessage(QString("✗ 靶球%1测量失败").arg(i));
            QMessageBox::warning(this, "失败", QString("靶球%1测量失败！").arg(i));
            return;
        }
        
        ballPositions_T.push_back(measuredPoint.position);
        logMessage(QString("✓ 靶球%1: (%2, %3, %4)")
            .arg(i)
            .arg(measuredPoint.position.x, 0, 'f', 3)
            .arg(measuredPoint.position.y, 0, 'f', 3)
            .arg(measuredPoint.position.z, 0, 'f', 3));
    }
    
    // 计算 T_T_B - 需要靶球在标定板坐标系下的坐标
    CalibData::TargetBallPositions ballConfig;
    std::vector<cv::Point3f> ballPositionsInBoard = ballConfig.toVector();
    
    CalibData::BoardPose T_T_B_pose;
    if (!m_tracker->CalculateBoardPoseFromBalls(ballPositions_T, ballPositionsInBoard, T_T_B_pose)) {
        logMessage("✗ 跟踪仪位姿计算失败");
        QMessageBox::warning(this, "失败", "跟踪仪位姿计算失败！");
        return;
    }
    
    logMessage("✓ 跟踪仪位姿计算成功");
    logMessage(QString("  T_T_B 平移: [%1, %2, %3] mm")
        .arg(T_T_B_pose.T.at<double>(0,3), 0, 'f', 2)
        .arg(T_T_B_pose.T.at<double>(1,3), 0, 'f', 2)
        .arg(T_T_B_pose.T.at<double>(2,3), 0, 'f', 2));
    
    // 计算标定板原点在跟踪仪坐标系下的坐标
    // 通过T_T_B变换：P_T = T_T_B * [0,0,0,1]^T
    cv::Point3d testPoint_B(0, 0, 0);
    logMessage("\n【验证点】标定板原点 (0, 0, 0) mm");
    
    cv::Mat P_B_homogeneous = (cv::Mat_<double>(4, 1) << 0.0, 0.0, 0.0, 1.0);
    cv::Mat P_T_homogeneous = T_T_B_pose.T * P_B_homogeneous;
    cv::Point3d testPoint_T(
        P_T_homogeneous.at<double>(0),
        P_T_homogeneous.at<double>(1),
        P_T_homogeneous.at<double>(2)
    );
    
    logMessage(QString("  跟踪仪坐标: (%1, %2, %3) mm")
        .arg(testPoint_T.x, 0, 'f', 2)
        .arg(testPoint_T.y, 0, 'f', 2)
        .arg(testPoint_T.z, 0, 'f', 2));
    
    // 让激光指向这个点
    logMessage("\n正在控制激光指向测试点...");
    
    if (!m_tracker->PointAt(testPoint_T)) {
        logMessage("✗ 激光指向失败: " + QString::fromStdString(m_tracker->GetLastError()));
        QMessageBox::warning(this, "失败", "激光指向失败！\n" + 
            QString::fromStdString(m_tracker->GetLastError()));
        return;
    }
    
    logMessage("✓ 激光指向命令已发送");
    
    // 询问用户是否继续测试靶球
    QMessageBox msgBox(this);
    msgBox.setWindowTitle("验证测试");
    msgBox.setText(QString("步骤1：指向标定板原点\n\n"
                   "激光已指向标定板原点 (%1, %2, %3) mm\n\n"
                   "请观察：\n"
                   "- 激光是否指向标定板的第1个内角点（左上角）？\n\n"
                   "接下来可以测试指向靶球（已知位置）来进一步验证")
        .arg(testPoint_T.x, 0, 'f', 1)
        .arg(testPoint_T.y, 0, 'f', 1)
        .arg(testPoint_T.z, 0, 'f', 1));
    msgBox.setStandardButtons(QMessageBox::Yes | QMessageBox::No);
    msgBox.setButtonText(QMessageBox::Yes, "继续测试靶球");
    msgBox.setButtonText(QMessageBox::No, "结束测试");
    
    int ret = msgBox.exec();
    
    if (ret == QMessageBox::Yes) {
        // 测试指向靶球1（已知坐标）
        logMessage("\n========== 第2步：指向靶球1 ==========");
        
        cv::Point3d ball1_T = ballPositions_T[0]; // Ball1在跟踪仪坐标系下的坐标
        logMessage(QString("Ball1 跟踪仪坐标: (%1, %2, %3) mm")
            .arg(ball1_T.x, 0, 'f', 2)
            .arg(ball1_T.y, 0, 'f', 2)
            .arg(ball1_T.z, 0, 'f', 2));
        
        logMessage("正在控制激光指向Ball1...");
        
        if (m_tracker->PointAt(ball1_T)) {
            logMessage("✓ 激光指向Ball1命令已发送");
            
            QMessageBox::information(this, "验证测试", 
                QString("激光应该指向Ball1（左上靶球）\n\n"
                       "跟踪仪坐标：(%1, %2, %3) mm\n\n"
                       "请观察：\n"
                       "- 激光光斑是否在Ball1靶球中心？\n"
                       "- 如果准确指向，说明坐标转换正确！\n"
                       "- 如果偏差较大，说明存在系统性误差。")
                .arg(ball1_T.x, 0, 'f', 2)
                .arg(ball1_T.y, 0, 'f', 2)
                .arg(ball1_T.z, 0, 'f', 2));
        } else {
            logMessage("✗ 激光指向Ball1失败: " + QString::fromStdString(m_tracker->GetLastError()));
        }
    }
    
    logMessage("========== 测试完成 ==========\n");
}

// ========== 实验模块 ==========

void TrackerCameraClib::on_btnOpenExperiment_clicked()
{
    // 检查标定状态
    if (!m_calibration || !m_calibration->IsIntrinsicsCalibrated()) {
        QMessageBox::warning(this, "警告", "请先完成相机内参标定！");
        return;
    }
    
    if (!m_handEye || !m_handEye->IsCalibrated()) {
        QMessageBox::warning(this, "警告", "请先完成手眼标定！");
        return;
    }
    
    // 创建或显示实验窗口
    if (!m_experimentWidget) {
        logMessage("正在打开角点定位实验窗口...");
        
        m_experimentWidget = new Experiment::CornerPositioningWidget(
            m_camera.get(),
            m_tracker.get(),
            m_calibration.get(),
            this
        );
        
        // 设置手眼标定结果
        m_experimentWidget->SetHandEyeResult(m_handEye->GetHandEyeResult());
        
        // 设置窗口属性
        m_experimentWidget->setWindowFlags(Qt::Window);
        m_experimentWidget->setAttribute(Qt::WA_DeleteOnClose);
        
        // 连接关闭信号
        connect(m_experimentWidget, &QWidget::destroyed, this, [this]() {
            m_experimentWidget = nullptr;
            logMessage("实验窗口已关闭");
        });
        
        logMessage("实验窗口已创建");
    }
    
    // 显示窗口
    m_experimentWidget->show();
    m_experimentWidget->raise();
    m_experimentWidget->activateWindow();
    
    logMessage("实验窗口已打开");
}

// ==================== 铆钉圆心定位槽函数 ====================

void TrackerCameraClib::on_btnAutoPointToRivet_clicked()
{
    // 检查前置条件
    if (!m_camera->IsConnected()) {
        logMessage("[ERROR] 相机未连接");
        QMessageBox::warning(this, "错误", "请先连接相机");
        return;
    }
    
    if (!m_tracker->IsConnected()) {
        logMessage("[ERROR] 跟踪仪未连接");
        QMessageBox::warning(this, "错误", "请先连接跟踪仪");
        return;
    }
    
    if (!m_calibration->IsIntrinsicsCalibrated() || !m_handEye->IsCalibrated()) {
        logMessage("[ERROR] 未完成标定");
        QMessageBox::warning(this, "错误", "请先完成相机内参标定和手眼标定");
        return;
    }
    
    // 确保相机处于采集状态
    if (!m_camera->IsGrabbing()) {
        if (!m_camera->StartContinuousGrab()) {
            logMessage("[ERROR] 无法启动相机采集");
            QMessageBox::warning(this, "错误", "无法启动相机采集");
            return;
        }
        logMessage("[INFO] 已启动相机采集");
    }
    
    // 启用铆钉检测叠加层（相机预览保持实时更新）
    ui.labelImageDisplay->SetOverlayItems(InteractiveImageLabel::RIVET_DETECTION);
    logMessage("[INFO] 已启用铆钉检测叠加层");
    
    // 更新 UI
    ui.btnAutoPointToRivet->setEnabled(false);
    ui.labelRivetStatus->setText("状态: 运行中...");
    ui.labelRivetIteration->setText("迭代: 0/10");
    ui.labelRivetError->setText("误差: -- px");
    
    logMessage("[INFO] 启动铆钉圆心自动指向流程");
    
    // 在新线程中运行（避免阻塞 UI）
    QThread* workerThread = QThread::create([this]() {
        try {
            m_rivetPositioning->AutoPointToRivet(m_rivetMaxIterations, 
                                                 static_cast<float>(m_rivetPixelThreshold));
        }
        catch (const cv::Exception& e) {
            // 捕获 OpenCV 异常
            QString errorMsg = QString("[FATAL] 工作线程中发生 OpenCV 异常: %1").arg(e.what());
            QString detailMsg = QString("[FATAL] 异常详情: 文件=%1, 行=%2, 函数=%3")
                                .arg(e.file.c_str()).arg(e.line).arg(e.func.c_str());
            
            QMetaObject::invokeMethod(this, [this, errorMsg, detailMsg]() {
                logMessage(errorMsg);
                logMessage(detailMsg);
            }, Qt::QueuedConnection);
            
            // 确保发出完成信号以恢复按钮状态
            emit m_rivetPositioning->PositioningFinished(false, cv::Point3d());
        }
        catch (const std::exception& e) {
            // 捕获标准异常
            QString errorMsg = QString("[FATAL] 工作线程中发生标准异常: %1").arg(e.what());
            QMetaObject::invokeMethod(this, [this, errorMsg]() {
                logMessage(errorMsg);
            }, Qt::QueuedConnection);
            
            // 确保发出完成信号以恢复按钮状态
            emit m_rivetPositioning->PositioningFinished(false, cv::Point3d());
        }
        catch (...) {
            // 捕获所有其他异常
            QMetaObject::invokeMethod(this, [this]() {
                logMessage("[FATAL] 工作线程中发生未知异常");
            }, Qt::QueuedConnection);
            
            // 确保发出完成信号以恢复按钮状态
            emit m_rivetPositioning->PositioningFinished(false, cv::Point3d());
        }
        
        // 确保所有排队的信号都被主线程处理（给主线程事件循环一些时间）
        QThread::msleep(100);
    });
    
    // 工作线程结束时，无条件恢复UI状态（作为安全网）
    connect(workerThread, &QThread::finished, this, [this]() {
        logMessage("[DEBUG] 工作线程已结束，检查UI状态...");
        
        // 无条件恢复按钮状态和清除叠加层（如果尚未恢复）
        if (!ui.btnAutoPointToRivet->isEnabled()) {
            logMessage("[DEBUG] 检测到按钮未恢复，强制恢复UI状态");
            ui.btnAutoPointToRivet->setEnabled(true);
            ui.labelImageDisplay->SetOverlayItems(InteractiveImageLabel::NONE);
            logMessage("[INFO] 已强制恢复按钮状态并清除叠加层");
        }
    });
    
    connect(workerThread, &QThread::finished, workerThread, &QThread::deleteLater);
    workerThread->start();
}

void TrackerCameraClib::on_actionCornerPositioningExperiment_triggered()
{
    // 打开角点定位实验窗口（复用现有逻辑）
    on_btnOpenExperiment_clicked();
}

void TrackerCameraClib::onRivetLogMessage(const QString& message)
{
    logMessage(message);
}

void TrackerCameraClib::onRivetDetectionUpdated(const cv::Rect& redCircleBBox,
                                                  const cv::Point2f& rivetCenter,
                                                  float rivetRadius,
                                                  const cv::Point2f& laserSpot)
{
    // 设置铆钉检测结果到叠加层
    ui.labelImageDisplay->SetRivetDetection(redCircleBBox, rivetCenter, rivetRadius, laserSpot);
}

void TrackerCameraClib::onRivetIterationCompleted(int iteration, float pixelError)
{
    ui.labelRivetIteration->setText(QString("迭代: %1/10").arg(iteration));
    ui.labelRivetError->setText(QString("误差: %1 px").arg(pixelError, 0, 'f', 6));
}

void TrackerCameraClib::onRivetPositioningFinished(bool success, const cv::Point3d& finalPoint3D)
{
    logMessage(QString("[DEBUG] onRivetPositioningFinished 被调用，success=%1").arg(success));
    
    // 确保按钮状态恢复（即使多次调用也安全）
    ui.btnAutoPointToRivet->setEnabled(true);
    
    // 清除铆钉检测叠加层，恢复纯净的相机预览
    ui.labelImageDisplay->SetOverlayItems(InteractiveImageLabel::NONE);
    
    if (success) {
        ui.labelRivetStatus->setText("状态: 成功");
        logMessage(QString("[SUCCESS] 铆钉定位成功！最终坐标: (%.3f, %.3f, %.3f)")
                   .arg(finalPoint3D.x).arg(finalPoint3D.y).arg(finalPoint3D.z));
        QMessageBox::information(this, "成功", 
            QString("铆钉定位成功！\n最终坐标: (%.3f, %.3f, %.3f)")
            .arg(finalPoint3D.x).arg(finalPoint3D.y).arg(finalPoint3D.z));
    } else {
        ui.labelRivetStatus->setText("状态: 失败");
        logMessage("[ERROR] 铆钉定位失败，请查看详细日志");
        QMessageBox::warning(this, "失败", "铆钉定位失败，请查看日志文件获取详细信息");
    }
}

void TrackerCameraClib::onRequestDetectionConfirmation(const QString& detectionInfo, int* userChoice)
{
    logMessage("[DEBUG] 收到检测确认请求，在主线程中显示对话框");
    
    // 创建并显示确认对话框（在主线程中）
    QMessageBox msgBox(this);
    msgBox.setWindowTitle("检测结果确认");
    msgBox.setText("是否以当前检测结果开始迭代？");
    msgBox.setInformativeText(detectionInfo);
    msgBox.setStandardButtons(QMessageBox::Ok | QMessageBox::Retry | QMessageBox::Cancel);
    msgBox.setDefaultButton(QMessageBox::Ok);
    msgBox.button(QMessageBox::Retry)->setText("重新检测");
    msgBox.setIcon(QMessageBox::Question);
    
    int ret = msgBox.exec();
    
    // 将用户选择写入指针
    if (ret == QMessageBox::Ok) {
        *userChoice = 0;  // 确定
        logMessage("[DEBUG] 用户选择：确定");
    } else if (ret == QMessageBox::Retry) {
        *userChoice = 1;  // 重新检测
        logMessage("[DEBUG] 用户选择：重新检测");
    } else {
        *userChoice = 2;  // 取消
        logMessage("[DEBUG] 用户选择：取消");
    }
}

// ==================== 视觉伺服实验槽函数 ====================

void TrackerCameraClib::on_actionPixelServoExperiment_triggered()
{
    // 检查标定状态
    if (!m_calibration || !m_calibration->IsIntrinsicsCalibrated()) {
        QMessageBox::warning(this, "警告", "请先完成相机内参标定！");
        return;
    }
    
    if (!m_handEye || !m_handEye->IsCalibrated()) {
        QMessageBox::warning(this, "警告", "请先完成手眼标定！");
        return;
    }
    
    // 创建或显示实验窗口
    if (!m_visualServoWidget) {
        logMessage("正在打开视觉伺服实验插件...");
        
        m_visualServoWidget = new VisualServo::VisualServoWidget(
            m_camera.get(),
            m_tracker.get(),
            this
        );
        
        // 连接信号：点击模式请求
        connect(m_visualServoWidget, 
                &VisualServo::VisualServoWidget::RequestEnableClickMode,
                this, 
                &TrackerCameraClib::onPixelServoRequestEnableClickMode);
        
        // 连接信号：显示目标像素
        connect(m_visualServoWidget,
                &VisualServo::VisualServoWidget::RequestShowTargetPixel,
                this,
                &TrackerCameraClib::onPixelServoRequestShowTargetPixel);
        
        // 连接信号：显示激光像素
        connect(m_visualServoWidget,
                &VisualServo::VisualServoWidget::RequestShowLaserPixel,
                this,
                &TrackerCameraClib::onPixelServoRequestShowLaserPixel);
        
        // 连接信号：日志转发
        connect(m_visualServoWidget,
                &VisualServo::VisualServoWidget::ForwardLogMessage,
                this,
                &TrackerCameraClib::onPixelServoForwardLogMessage);
        
        // 设置窗口属性（插件式）
        m_visualServoWidget->setWindowFlags(
            Qt::Tool |                  // 工具窗口（小标题栏）
            Qt::WindowStaysOnTopHint    // 保持在主窗口上方
        );
        m_visualServoWidget->setAttribute(Qt::WA_DeleteOnClose);
        
        // 连接关闭信号
        connect(m_visualServoWidget, &QWidget::destroyed, this, [this]() {
            m_visualServoWidget = nullptr;
            m_visualServoClickMode = false;
            // 清除主窗口的显示
            ui.labelImageDisplay->SetOverlayItems(InteractiveImageLabel::NONE);
            logMessage("视觉伺服实验插件已关闭");
        });
        
        logMessage("实验插件已创建");
    }
    
    // 显示窗口（插件式，紧贴主窗口右侧）
    QPoint mainWindowPos = this->pos();
    int mainWindowWidth = this->width();
    m_visualServoWidget->move(
        mainWindowPos.x() + mainWindowWidth + 10,  // 主窗口右侧 + 10px 间距
        mainWindowPos.y()
    );
    
    m_visualServoWidget->show();
    m_visualServoWidget->raise();
    
    logMessage("视觉伺服实验插件已打开");
}

void TrackerCameraClib::onPixelServoRequestEnableClickMode(bool enable)
{
    m_visualServoClickMode = enable;
    
    if (enable) {
        // 启用主窗口的点击模式
        ui.labelImageDisplay->EnableClickMode(true);
        ui.labelImageDisplay->SetOverlayItems(InteractiveImageLabel::TARGET_PIXEL);
        logMessage("[实验] 请在图像上点击目标位置...");
    } else {
        // 禁用主窗口的点击模式
        ui.labelImageDisplay->EnableClickMode(false);
        logMessage("[实验] 点击模式已禁用");
    }
}

void TrackerCameraClib::onPixelServoRequestShowTargetPixel(const cv::Point2f& pixel)
{
    ui.labelImageDisplay->SetTargetPixel(pixel);
    ui.labelImageDisplay->SetOverlayItems(
        InteractiveImageLabel::TARGET_PIXEL | InteractiveImageLabel::LASER_SPOT
    );
    logMessage(QString("[实验] 目标像素: (%.1f, %.1f)")
        .arg(pixel.x).arg(pixel.y));
}

void TrackerCameraClib::onPixelServoRequestShowLaserPixel(const cv::Point2f& pixel)
{
    ui.labelImageDisplay->SetLaserSpot(pixel);
    // 不需要额外日志，实验模块会输出
}

void TrackerCameraClib::onPixelServoForwardLogMessage(const QString& message)
{
    // 直接输出到主窗口日志
    logMessage(message);
}

// ==================== ME软件控制槽函数 ====================

void TrackerCameraClib::on_btnEmbedME_clicked()
{
    if (m_mePath.isEmpty()) {
        QMessageBox::warning(this, "错误", 
            "未配置ME软件路径！\n\n"
            "请在setting.ini文件中配置：\n"
            "[MEPATH]\n"
            "MEPATH=D:/path/to/MeasurementExecution.exe");
        logMessage("[ERROR] ME软件路径未配置");
        return;
    }
    
    logMessage("[INFO] 正在嵌入ME软件...");
    
    bool success = ui.widgetMEEmbed->embedExternalWindow(m_mePath, m_meWindowTitle);
    
    if (success) {
        logMessage("[INFO] ✓ ME软件嵌入成功");
        ui.labelMEStatus->setText("状态: 已嵌入");
        ui.labelMEStatus->setStyleSheet("color: #10B981; font-weight: bold;");
        ui.btnEmbedME->setEnabled(false);
        ui.btnFloatME->setEnabled(true);
    } else {
        logMessage("[WARN] ME软件嵌入失败或正在启动中，请稍候...");
        ui.labelMEStatus->setText("状态: 启动中...");
        ui.labelMEStatus->setStyleSheet("color: #F59E0B; font-weight: bold;");
    }
}

void TrackerCameraClib::on_btnFloatME_clicked()
{
    logMessage("[INFO] 正在悬浮ME软件...");

    ui.widgetMEEmbed->floatWindow();

    logMessage("[INFO] ✓ ME软件已悬浮");
    ui.labelMEStatus->setText("状态: 已悬浮");
    ui.labelMEStatus->setStyleSheet("color: #60A5FA; font-weight: bold;");
    ui.btnEmbedME->setEnabled(true);
    ui.btnFloatME->setEnabled(false);
}

// ==================== 左侧面板控制 ====================

void TrackerCameraClib::on_btnToggleLeftPanel_clicked()
{
    m_leftPanelVisible = !m_leftPanelVisible;
    
    if (m_leftPanelVisible) {
        // 显示面板
        ui.leftScrollArea->show();
        ui.leftPanelContainer->setMinimumWidth(320);
        ui.leftPanelContainer->setMaximumWidth(320);
        ui.btnToggleLeftPanel->setText("◀ 隐藏面板");
        logMessage("[INFO] 左侧面板已展开");
    } else {
        // 隐藏面板
        ui.leftScrollArea->hide();
        ui.leftPanelContainer->setMinimumWidth(80);
        ui.leftPanelContainer->setMaximumWidth(80);
        ui.btnToggleLeftPanel->setText("▶ 展开面板");
        logMessage("[INFO] 左侧面板已隐藏");
    }
}

// ==================== 窗口关闭事件 ====================

void TrackerCameraClib::closeEvent(QCloseEvent* event)
{
    logMessage("正在保存配置并关闭程序...");
    
    // 1. 悬浮ME软件（避免隐藏在后台）
    if (ui.widgetMEEmbed->isHasSubWindow()) {
        logMessage("正在悬浮ME软件...");
        ui.widgetMEEmbed->floatWindow();
    }
    
    // 2. 保存跟踪仪IP和模拟模式到配置文件
    QSettings settings("setting.ini", QSettings::IniFormat);
    settings.setValue("MESETTING/IP1", ui.lineEditTrackerIP->text());
    settings.setValue("MESETTING/IsRunSimulation", ui.checkBoxSimulation->isChecked() ? 1 : 0);
    settings.sync();
    
    logMessage("配置已保存");
    
    // 2. 断开跟踪仪连接
    if (m_tracker && m_tracker->IsConnected()) {
        logMessage("正在断开跟踪仪...");
        m_tracker->Disconnect();
    }
    
    // 3. 断开相机连接
    if (m_camera) {
        // 停止预览
        if (m_camera->IsContinuousGrabbing()) {
            logMessage("正在停止相机预览...");
            m_camera->StopContinuousGrab();
        }
        
        // 断开相机
        if (m_camera->IsConnected()) {
            logMessage("正在断开相机...");
            m_camera->CloseDevice();
        }
    }
    
    logMessage("程序已安全关闭");
    
    // 接受关闭事件
    event->accept();
}

// ========== 配置管理 ==========

void TrackerCameraClib::LoadSettings()
{
    QSettings settings("setting.ini", QSettings::IniFormat);
    settings.setIniCodec("UTF-8");  // 支持中文注释
    
    // 加载铆钉定位参数
    settings.beginGroup("RivetPositioning");
    m_rivetMaxIterations = settings.value("MaxIterations", 20).toInt();
    m_rivetPixelThreshold = settings.value("PixelThreshold", 0.5).toDouble();
    m_rivetDetectionMode = settings.value("DetectionMode", "Once").toString();
    m_laserDetectionMethod = settings.value("LaserDetectionMethod", "DeepLearning").toString();
    m_rivetDetectionMethod = settings.value("RivetDetectionMethod", "DeepLearning").toString();
    settings.endGroup();
    
    // 参数范围验证
    if (m_rivetMaxIterations < 5 || m_rivetMaxIterations > 50) {
        logMessage("[WARN] 配置文件中的最大迭代次数超出范围，使用默认值20");
        m_rivetMaxIterations = 20;
    }
    
    if (m_rivetPixelThreshold < 0.1 || m_rivetPixelThreshold > 5.0) {
        logMessage("[WARN] 配置文件中的收敛阈值超出范围，使用默认值0.5");
        m_rivetPixelThreshold = 0.5;
    }
    
    if (m_rivetDetectionMode != "Once" && m_rivetDetectionMode != "Multiple") {
        logMessage("[WARN] 配置文件中的检测模式无效，使用默认值Once");
        m_rivetDetectionMode = "Once";
    }
    
    if (m_laserDetectionMethod != "Traditional" && m_laserDetectionMethod != "DeepLearning") {
        logMessage("[WARN] 配置文件中的激光点检测方法无效，使用默认值DeepLearning");
        m_laserDetectionMethod = "DeepLearning";
    }
    
    if (m_rivetDetectionMethod != "Traditional" && m_rivetDetectionMethod != "DeepLearning") {
        logMessage("[WARN] 配置文件中的铆钉检测方法无效，使用默认值DeepLearning");
        m_rivetDetectionMethod = "DeepLearning";
    }
    
    logMessage(QString("[INFO] 配置加载完成 - 铆钉定位参数：迭代次数=%1, 阈值=%2px, 检测模式=%3, 激光点检测=%4, 铆钉检测=%5")
               .arg(m_rivetMaxIterations).arg(m_rivetPixelThreshold)
               .arg(m_rivetDetectionMode == "Once" ? "一次检测" : "多次检测")
               .arg(m_laserDetectionMethod == "Traditional" ? "传统方法" : "深度学习方法"));
}

void TrackerCameraClib::SaveSettings()
{
    QSettings settings("setting.ini", QSettings::IniFormat);
    settings.setIniCodec("UTF-8");
    
    // 保存铆钉定位参数
    settings.beginGroup("RivetPositioning");
    settings.setValue("MaxIterations", m_rivetMaxIterations);
    settings.setValue("PixelThreshold", m_rivetPixelThreshold);
    settings.setValue("DetectionMode", m_rivetDetectionMode);
    settings.setValue("LaserDetectionMethod", m_laserDetectionMethod);
    settings.setValue("RivetDetectionMethod", m_rivetDetectionMethod);
    settings.endGroup();
    
    settings.sync();  // 立即写入文件
    
    logMessage("[INFO] 配置已保存");
}

void TrackerCameraClib::on_actionSettings_triggered()
{
    logMessage("[INFO] 打开系统设置对话框");
    
    // 创建设置对话框
    SettingsDialog dialog(this);
    
    // 加载当前设置到对话框
    dialog.SetRivetMaxIterations(m_rivetMaxIterations);
    dialog.SetRivetPixelThreshold(m_rivetPixelThreshold);
    dialog.SetDetectionMode(m_rivetDetectionMode);
    dialog.SetLaserDetectionMethod(m_laserDetectionMethod);
    dialog.SetRivetDetectionMethod(m_rivetDetectionMethod);
    
    // 显示对话框（模态）
    if (dialog.exec() == QDialog::Accepted) {
        // 用户点击"确定"，获取新设置
        int newMaxIter = dialog.GetRivetMaxIterations();
        double newThreshold = dialog.GetRivetPixelThreshold();
        QString newDetectionMode = dialog.GetDetectionMode();
        QString newLaserMethod = dialog.GetLaserDetectionMethod();
        QString newRivetMethod = dialog.GetRivetDetectionMethod();
        
        // 检查是否有变化
        bool changed = false;
        if (newMaxIter != m_rivetMaxIterations) {
            logMessage(QString("[INFO] 最大迭代次数：%1 → %2")
                       .arg(m_rivetMaxIterations).arg(newMaxIter));
            m_rivetMaxIterations = newMaxIter;
            changed = true;
        }
        
        if (std::abs(newThreshold - m_rivetPixelThreshold) > 0.001) {
            logMessage(QString("[INFO] 收敛阈值：%1 → %2 px")
                       .arg(m_rivetPixelThreshold).arg(newThreshold));
            m_rivetPixelThreshold = newThreshold;
            changed = true;
        }
        
        if (newDetectionMode != m_rivetDetectionMode) {
            logMessage(QString("[INFO] 检测模式：%1 → %2")
                       .arg(m_rivetDetectionMode == "Once" ? "一次检测" : "多次检测")
                       .arg(newDetectionMode == "Once" ? "一次检测" : "多次检测"));
            m_rivetDetectionMode = newDetectionMode;
            changed = true;
            
            // 动态更新铆钉定位模块配置
            if (m_rivetPositioning) {
                m_rivetPositioning->UpdateDetectionMode(m_rivetDetectionMode);
            }
        }
        
        if (newLaserMethod != m_laserDetectionMethod) {
            logMessage(QString("[INFO] 激光点检测方法：%1 → %2")
                       .arg(m_laserDetectionMethod == "Traditional" ? "传统方法" : "深度学习方法")
                       .arg(newLaserMethod == "Traditional" ? "传统方法" : "深度学习方法"));
            m_laserDetectionMethod = newLaserMethod;
            changed = true;
            
            // 动态更新铆钉定位模块配置
            if (m_rivetPositioning) {
                m_rivetPositioning->UpdateLaserDetectionMethod(m_laserDetectionMethod);
            }
        }
        
        if (newRivetMethod != m_rivetDetectionMethod) {
            logMessage(QString("[INFO] 铆钉检测方法：%1 → %2")
                       .arg(m_rivetDetectionMethod == "Traditional" ? "传统方法" : "深度学习方法")
                       .arg(newRivetMethod == "Traditional" ? "传统方法" : "深度学习方法"));
            m_rivetDetectionMethod = newRivetMethod;
            changed = true;
            
            // 动态更新铆钉定位模块配置
            if (m_rivetPositioning) {
                m_rivetPositioning->UpdateRivetDetectionMethod(m_rivetDetectionMethod);
            }
        }
        
        if (changed) {
            // 保存到配置文件
            SaveSettings();
            logMessage("[INFO] ✓ 设置已更新并保存");
            
            QMessageBox::information(this, "设置已保存", 
                "新的参数将在下次执行铆钉定位时生效。");
        } else {
            logMessage("[INFO] 设置未改变");
        }
    } else {
        logMessage("[INFO] 用户取消设置");
    }
}

