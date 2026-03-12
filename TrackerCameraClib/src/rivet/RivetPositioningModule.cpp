#include "rivet/RivetPositioningModule.h"
#include <QCoreApplication>
#include <QThread>
#include <QSettings>
#include <QMessageBox>
#include <QPushButton>
#include <cmath>
#include "experiments/corner_positioning/include/ExperimentDataTypes.h"

namespace Rivet {

RivetPositioningModule::RivetPositioningModule(
    Hardware::CameraModule* camera,
    Hardware::TrackerModule* tracker,
    Calibration::CalibrationModule* calibration,
    Calibration::HandEyeCalibration* handEye,
    QObject* parent)
    : QObject(parent)
    , m_camera(camera)
    , m_tracker(tracker)
    , m_calibration(calibration)
    , m_handEye(handEye)
    , m_stopRequested(false)
    , m_detectionMode(DetectionMode::Once)
    , m_detectionCached(false)
    , m_cachedRivetRadius(0.0f)
    , m_laserDetectionMethod(LaserDetectionMethod::DeepLearning)
    , m_rivetDetectionMethod(RivetDetectionMethod::DeepLearning)
{
    m_redCircleDetector = std::make_unique<RedCircleDetector>();
    m_rivetDetectorTraditional = std::make_unique<RivetDetector>();
    m_rivetDetectorDNN = std::make_unique<RivetDetectorDNN>();
    m_planeCalibrator = std::make_unique<Experiment::PlaneCalibrator>();
    
    // 创建两个激光点检测器实例
    m_laserDetectorTraditional = std::make_unique<Detection::LaserSpotDetector>();
    m_laserDetectorDNN = std::make_unique<Detection::LaserSpotDetectorDNN>();
    
    // 创建诊断日志器
    m_diagnosticLogger = std::make_unique<Common::DiagnosticLogger>();
    
    // 创建视觉伺服模块
    m_visualServoModule = std::make_unique<Servo::VisualServoModule>(
        m_camera,
        m_tracker,
        GetCurrentLaserDetector(),
        this
    );
    
    // 连接视觉伺服模块的信号
    connect(m_visualServoModule.get(), &Servo::VisualServoModule::LogMessage,
            this, &RivetPositioningModule::LogMessage);
    connect(m_visualServoModule.get(), &Servo::VisualServoModule::IterationCompleted,
            this, &RivetPositioningModule::IterationCompleted);
    connect(m_visualServoModule.get(), &Servo::VisualServoModule::ImageUpdated,
            this, &RivetPositioningModule::onServoImageUpdated);
    
    // 读取配置
    QSettings settings("setting.ini", QSettings::IniFormat);
    settings.beginGroup("RivetPositioning");
    QString detectionModeStr = settings.value("DetectionMode", "Once").toString();
    QString laserMethodStr = settings.value("LaserDetectionMethod", "DeepLearning").toString();
    QString rivetMethodStr = settings.value("RivetDetectionMethod", "DeepLearning").toString();
    settings.endGroup();
    
    // 检测模式
    if (detectionModeStr == "Multiple") {
        m_detectionMode = DetectionMode::Multiple;
        emit LogMessage("[INFO] 检测模式: 多次检测");
    } else {
        m_detectionMode = DetectionMode::Once;
        emit LogMessage("[INFO] 检测模式: 一次检测");
    }
    
    // 激光点检测方法
    if (laserMethodStr == "Traditional") {
        m_laserDetectionMethod = LaserDetectionMethod::Traditional;
        emit LogMessage("[INFO] 激光点检测方法: 传统方法");
    } else {
        m_laserDetectionMethod = LaserDetectionMethod::DeepLearning;
        emit LogMessage("[INFO] 激光点检测方法: 深度学习方法");
    }
    
    // 铆钉检测方法
    if (rivetMethodStr == "Traditional") {
        m_rivetDetectionMethod = RivetDetectionMethod::Traditional;
        emit LogMessage("[INFO] 铆钉检测方法: 传统方法");
    } else {
        m_rivetDetectionMethod = RivetDetectionMethod::DeepLearning;
        emit LogMessage("[INFO] 铆钉检测方法: 深度学习方法");
    }
}

RivetPositioningModule::~RivetPositioningModule()
{
}

bool RivetPositioningModule::Initialize()
{
    // 1. 加载红圈检测 ONNX 模型（单类别模型）
    QString exePath = QCoreApplication::applicationDirPath();
    QString redCircleModelPath = exePath + "/data/models/red_circle_detection/best.onnx";
    
    if (!m_redCircleDetector->LoadModel(redCircleModelPath.toStdString())) {
        emit LogMessage("[ERROR] 无法加载红圈检测模型: " + redCircleModelPath);
        return false;
    }
    
    emit LogMessage("[INFO] 红圈检测模型加载成功");
    
    // 2. 加载激光点检测模型（单类别模型）
    if (m_laserDetectionMethod == LaserDetectionMethod::DeepLearning) {
        QString laserModelPath = exePath + "/data/models/laser_detection/laser.onnx";
        
        if (!m_laserDetectorDNN->LoadModel(laserModelPath.toStdString())) {
            emit LogMessage("[ERROR] 无法加载激光点检测模型: " + laserModelPath);
            return false;
        }
        
        emit LogMessage("[INFO] 激光点检测模型加载成功");
    } else {
        emit LogMessage("[INFO] 激光点检测使用传统方法，无需加载模型");
    }
    
    // 3. 加载铆钉检测模型（根据配置）
    if (m_rivetDetectionMethod == RivetDetectionMethod::DeepLearning) {
        QString rivetModelPath = exePath + "/data/models/all_detection/best.onnx";
        
        if (!m_rivetDetectorDNN->LoadModel(rivetModelPath.toStdString())) {
            emit LogMessage("[ERROR] 无法加载铆钉检测DNN模型: " + rivetModelPath);
            emit LogMessage("[WARN] 将回退到传统方法");
            m_rivetDetectionMethod = RivetDetectionMethod::Traditional;
        } else {
            emit LogMessage("[INFO] 铆钉检测DNN模型加载成功");
        }
    } else {
        emit LogMessage("[INFO] 铆钉检测使用传统方法，无需加载模型");
    }
    
    // 4. 加载标定数据
    if (!LoadCalibrationData()) {
        emit LogMessage("[ERROR] 无法加载标定数据");
        return false;
    }
    
    emit LogMessage("[INFO] 铆钉定位模块初始化成功");
    return true;
}

bool RivetPositioningModule::LoadCalibrationData()
{
    // 检查标定状态
    if (!m_calibration->IsIntrinsicsCalibrated()) {
        return false;
    }
    
    if (!m_handEye->IsCalibrated()) {
        return false;
    }
    
    // 从 CalibrationModule 获取相机内参
    m_intrinsics = m_calibration->GetCameraIntrinsics();
    
    // 从 HandEyeCalibration 获取手眼标定结果
    CalibData::HandEyeResult handEyeResult = m_handEye->GetHandEyeResult();
    
    // 检查标定数据有效性
    if (m_intrinsics.K.empty() || handEyeResult.R_TC.empty()) {
        return false;
    }
    
    // 设置标定数据到 PlaneCalibrator
    m_planeCalibrator->SetCalibrationData(m_intrinsics, handEyeResult);
    
    return true;
}

bool RivetPositioningModule::AutoPointToRivet(int maxIterations, float pixelThreshold)
{
    m_stopRequested = false;
    
    // 启动诊断会话
    m_diagnosticLogger->StartSession();
    
    // 清除之前的检测缓存
    ClearDetectionCache();
    
    emit LogMessage("");
    emit LogMessage("[INFO] ========================================");
    emit LogMessage("[INFO] 开始三阶段铆钉定位流程");
    emit LogMessage(QString("[INFO] 最大迭代次数: %1, 收敛阈值: %2 px").arg(maxIterations).arg(pixelThreshold));
    emit LogMessage("[INFO] ========================================");
    
    // ========== 阶段1：粗定位（一次性平面测量+指向理论位置）==========
    emit LogMessage("");
    emit LogMessage("[INFO] ========== 阶段1：粗定位 ==========");
    
    QString errorMsg;
    cv::Mat image;
    cv::Rect redCircleBBox;
    cv::Point2f rivetCenter;
    float rivetRadius;
    cv::Point2f laserSpot;
    float pixelError = 0.0f;
    
    // 1. 拍摄图像
    if (!CaptureImage(image)) {
        emit LogMessage("[ERROR] 拍摄图像失败");
        emit LogMessage("[DEBUG] 正在发出 PositioningFinished(false) 信号...");
        emit PositioningFinished(false, cv::Point3d());
        emit LogMessage("[DEBUG] PositioningFinished 信号已发出");
        return false;
    }
    
    // 2. 检测红圈
    if (!DetectRedCircle(image, redCircleBBox, errorMsg)) {
        emit LogMessage("[ERROR] 检测红圈失败: " + errorMsg);
        emit LogMessage("[DEBUG] 正在发出 PositioningFinished(false) 信号...");
        emit PositioningFinished(false, cv::Point3d());
        emit LogMessage("[DEBUG] PositioningFinished 信号已发出");
        return false;
    }
    
    emit LogMessage(QString("[INFO] 检测到红圈: (x=%1, y=%2, w=%3, h=%4)")
                    .arg(redCircleBBox.x).arg(redCircleBBox.y)
                    .arg(redCircleBBox.width).arg(redCircleBBox.height));
    
    // 3. 检测铆钉圆心
    if (!DetectRivetCenter(image, redCircleBBox, rivetCenter, rivetRadius, errorMsg)) {
        emit LogMessage("[ERROR] 检测铆钉圆心失败: " + errorMsg);
        emit PositioningFinished(false, cv::Point3d());
        return false;
    }
    
    emit LogMessage(QString("[INFO] 铆钉圆心: (%1, %2), 半径: %3")
                    .arg(rivetCenter.x, 0, 'f', 2).arg(rivetCenter.y, 0, 'f', 2).arg(rivetRadius, 0, 'f', 2));
    
    // 4. 检测激光红点
    if (!DetectLaserSpot(image, laserSpot, errorMsg)) {
        emit LogMessage("[ERROR] 检测激光红点失败: " + errorMsg);
        emit PositioningFinished(false, cv::Point3d());
        return false;
    }
    
    emit LogMessage(QString("[INFO] 激光红点: (%1, %2)")
                    .arg(laserSpot.x, 0, 'f', 2).arg(laserSpot.y, 0, 'f', 2));
    
    // 5. 计算初始像素误差
    float dx = rivetCenter.x - laserSpot.x;
    float dy = rivetCenter.y - laserSpot.y;
    pixelError = std::sqrt(dx * dx + dy * dy);
    emit LogMessage(QString("[INFO] 初始像素误差: %1 px").arg(pixelError, 0, 'f', 2));
    emit IterationCompleted(1, pixelError);
    
    // 6. 发送检测结果到叠加层（不发送图像，保持实时预览）
    emit RivetDetectionUpdated(redCircleBBox, rivetCenter, rivetRadius, laserSpot);
    
    // 7. 如果是"一次检测"模式，请求用户确认
    if (m_detectionMode == DetectionMode::Once) {
        emit LogMessage("[INFO] 进入检测结果确认流程...");
        
        bool userConfirmed = false;
        
        while (!userConfirmed) {
            // 准备检测信息
            QString detectionInfo = QString("红圈: (%1, %2, %3×%4)\n"
                                           "铆钉圆心: (%5, %6), 半径: %7\n"
                                           "激光点: (%8, %9)\n"
                                           "初始误差: %10 px")
                                   .arg(redCircleBBox.x).arg(redCircleBBox.y)
                                   .arg(redCircleBBox.width).arg(redCircleBBox.height)
                                   .arg(rivetCenter.x, 0, 'f', 1).arg(rivetCenter.y, 0, 'f', 1)
                                   .arg(rivetRadius, 0, 'f', 1)
                                   .arg(laserSpot.x, 0, 'f', 1).arg(laserSpot.y, 0, 'f', 1)
                                   .arg(pixelError, 0, 'f', 2);
            
            // 使用阻塞信号请求用户确认（在主线程中显示对话框）
            int userChoice = -1;
            emit RequestDetectionConfirmation(detectionInfo, &userChoice);
            
            // 等待主线程处理完成
            while (userChoice == -1) {
                QThread::msleep(50);
                QCoreApplication::processEvents();
            }
            
            if (userChoice == 0) {
                // 用户确认，缓存检测结果
                m_cachedRedCircleBBox = redCircleBBox;
                m_cachedRivetCenter = rivetCenter;
                m_cachedRivetRadius = rivetRadius;
                m_detectionCached = true;
                
                emit LogMessage("[INFO] ✓ 用户确认检测结果，已缓存");
                emit LogMessage(QString("[INFO] 缓存内容: 红圈=(%1,%2,%3,%4), 铆钉=(%5,%6,r=%7)")
                                .arg(redCircleBBox.x).arg(redCircleBBox.y)
                                .arg(redCircleBBox.width).arg(redCircleBBox.height)
                                .arg(rivetCenter.x, 0, 'f', 2).arg(rivetCenter.y, 0, 'f', 2)
                                .arg(rivetRadius, 0, 'f', 2));
                
                userConfirmed = true;
                break;
            }
            else if (userChoice == 1) {
                // 用户选择重新检测
                emit LogMessage("[INFO] 用户选择重新检测...");
                
                // 重新拍摄和检测
                if (!CaptureImage(image)) {
                    emit LogMessage("[ERROR] 重新检测：图像采集失败");
                    continue;  // 继续循环，让用户再次选择
                }
                
                if (!DetectRedCircle(image, redCircleBBox, errorMsg)) {
                    emit LogMessage("[ERROR] 重新检测：红圈检测失败 - " + errorMsg);
                    continue;
                }
                
                if (!DetectRivetCenter(image, redCircleBBox, rivetCenter, rivetRadius, errorMsg)) {
                    emit LogMessage("[ERROR] 重新检测：铆钉检测失败 - " + errorMsg);
                    continue;
                }
                
                if (!DetectLaserSpot(image, laserSpot, errorMsg)) {
                    emit LogMessage("[ERROR] 重新检测：激光点检测失败 - " + errorMsg);
                    continue;
                }
                
                // 重新计算误差
                dx = rivetCenter.x - laserSpot.x;
                dy = rivetCenter.y - laserSpot.y;
                pixelError = std::sqrt(dx * dx + dy * dy);
                
                emit LogMessage(QString("[INFO] 重新检测完成，像素误差: %1 px").arg(pixelError, 0, 'f', 2));
                
                // 更新叠加层
                emit RivetDetectionUpdated(redCircleBBox, rivetCenter, rivetRadius, laserSpot);
                
                // 继续循环，再次请求确认
            }
            else {
                // 用户取消（userChoice == 2）
                emit LogMessage("[INFO] 用户取消检测确认，退出实验");
                emit LogMessage("[DEBUG] 正在发出 PositioningFinished(false) 信号...");
                emit PositioningFinished(false, cv::Point3d());
                emit LogMessage("[DEBUG] PositioningFinished 信号已发出");
                return false;
            }
        }
    }
    
    // 8. 测量平面点并拟合平面（带重试机制）
    const int MAX_PLANE_RETRIES = 3;  // 最多重试3次
    bool planeSuccess = false;
    std::vector<cv::Point3d> planePoints;
    
    for (int retry = 0; retry < MAX_PLANE_RETRIES; ++retry) {
        if (retry > 0) {
            emit LogMessage(QString("[INFO] 平面测量重试 %1/%2").arg(retry).arg(MAX_PLANE_RETRIES - 1));
        }
        
        // 测量平面点
        if (!MeasurePlanePoints(planePoints, errorMsg)) {
            emit LogMessage(QString("[WARN] 测量平面点失败: %1").arg(errorMsg));
            if (retry < MAX_PLANE_RETRIES - 1) {
                QThread::msleep(200);  // 短暂延迟后重试
                continue;
            } else {
                emit LogMessage("[ERROR] 平面测量失败（已达最大重试次数）");
                emit LogMessage("[DEBUG] 正在发出 PositioningFinished(false) 信号...");
                emit PositioningFinished(false, cv::Point3d());
                emit LogMessage("[DEBUG] PositioningFinished 信号已发出");
                return false;
            }
        }
        
        emit LogMessage(QString("[INFO] 测量了 %1 个平面点").arg(planePoints.size()));
        
        // 拟合平面
        if (!FitPlane(planePoints, errorMsg)) {
            emit LogMessage(QString("[WARN] 拟合平面失败: %1").arg(errorMsg));
            if (retry < MAX_PLANE_RETRIES - 1) {
                QThread::msleep(200);  // 短暂延迟后重试
                continue;
            } else {
                emit LogMessage("[ERROR] 平面拟合失败（已达最大重试次数）");
                emit LogMessage("[DEBUG] 正在发出 PositioningFinished(false) 信号...");
                emit PositioningFinished(false, cv::Point3d());
                emit LogMessage("[DEBUG] PositioningFinished 信号已发出");
                return false;
            }
        }
        
        // 成功！
        planeSuccess = true;
        break;
    }
    
    if (!planeSuccess) {
        emit LogMessage("[ERROR] 平面构建失败");
        emit LogMessage("[DEBUG] 正在发出 PositioningFinished(false) 信号...");
        emit PositioningFinished(false, cv::Point3d());
        emit LogMessage("[DEBUG] PositioningFinished 信号已发出");
        return false;
    }
    
    // 9. 计算铆钉圆心 3D 坐标
    cv::Point3d rivetCenter3D;
    if (!CalculateRivetCenter3D(rivetCenter, rivetCenter3D, errorMsg)) {
        emit LogMessage("[ERROR] 计算铆钉圆心 3D 坐标失败: " + errorMsg);
        emit LogMessage("[DEBUG] 正在发出 PositioningFinished(false) 信号...");
        emit PositioningFinished(false, cv::Point3d());
        emit LogMessage("[DEBUG] PositioningFinished 信号已发出");
        return false;
    }
    
    emit LogMessage(QString("[INFO] 铆钉圆心 3D 坐标: (%1, %2, %3)")
                    .arg(rivetCenter3D.x, 0, 'f', 3).arg(rivetCenter3D.y, 0, 'f', 3).arg(rivetCenter3D.z, 0, 'f', 3));
    
    // 10. 驱动激光指向理论位置
    if (!PointLaserToTarget(rivetCenter3D, errorMsg)) {
        emit LogMessage("[ERROR] 驱动激光失败: " + errorMsg);
        emit LogMessage("[DEBUG] 正在发出 PositioningFinished(false) 信号...");
        emit PositioningFinished(false, cv::Point3d());
        emit LogMessage("[DEBUG] PositioningFinished 信号已发出");
        return false;
    }
    
    emit LogMessage("[INFO] ✓ 激光已指向理论铆钉圆心位置");
    QThread::msleep(1000);
    
    // 11. 重新检测，计算粗定位后的实际误差
    if (!CaptureImage(image)) {
        emit LogMessage("[WARN] 粗定位验证：图像采集失败，继续下一阶段");
    } else if (!DetectRedCircleWithCache(image, redCircleBBox, errorMsg)) {
        emit LogMessage("[WARN] 粗定位验证：红圈检测失败，继续下一阶段");
    } else if (!DetectRivetCenterWithCache(image, redCircleBBox, rivetCenter, rivetRadius, errorMsg)) {
        emit LogMessage("[WARN] 粗定位验证：铆钉检测失败，继续下一阶段");
    } else if (!DetectLaserSpot(image, laserSpot, errorMsg)) {
        emit LogMessage("[WARN] 粗定位验证：激光点检测失败，继续下一阶段");
    } else {
        dx = rivetCenter.x - laserSpot.x;
        dy = rivetCenter.y - laserSpot.y;
        pixelError = std::sqrt(dx * dx + dy * dy);
        emit LogMessage(QString("[INFO] 粗定位后像素误差: %1 px").arg(pixelError, 0, 'f', 2));
        
        // 发送检测结果到叠加层（不发送图像，保持实时预览）
        emit RivetDetectionUpdated(redCircleBBox, rivetCenter, rivetRadius, laserSpot);
        
        // 判断是否已收敛
        if (pixelError < pixelThreshold) {
            emit LogMessage(QString("[SUCCESS] 粗定位即已收敛！最终误差: %1 px").arg(pixelError, 0, 'f', 2));
            emit PositioningFinished(true, rivetCenter3D);
            return true;
        }
    }
    
    emit LogMessage(QString("[INFO] ✓ 粗定位完成，像素误差: %1 px").arg(pixelError, 0, 'f', 2));
    
    // ========== 阶段2：基于Jacobian的直接指向（误差>10px）==========
    if (pixelError > 10.0f) {
        emit LogMessage("");
        emit LogMessage("[INFO] ========== 阶段2：基于Jacobian的直接指向 ==========");
        emit LogMessage(QString("[INFO] 当前误差 %1 px > 10 px，启动Jacobian定位").arg(pixelError, 0, 'f', 2));
        
        // 估计Jacobian矩阵
        emit LogMessage("[INFO] 开始估计Jacobian矩阵...");
        
        Hardware::MeasurePoint currentPoint;
        if (!m_tracker->MeasureSurfacePoint("JacobianRefPoint", currentPoint)) {
            emit LogMessage("[ERROR] 当前位置测量失败");
            emit LogMessage("[DEBUG] 正在发出 PositioningFinished(false) 信号...");
            emit PositioningFinished(false, cv::Point3d());
            emit LogMessage("[DEBUG] PositioningFinished 信号已发出");
            return false;
        }
        
        cv::Point3d P_current = currentPoint.position;
        
        if (!CaptureImage(image) || !DetectLaserSpot(image, laserSpot, errorMsg)) {
            emit LogMessage("[ERROR] Jacobian估计：激光点检测失败");
            emit LogMessage("[DEBUG] 正在发出 PositioningFinished(false) 信号...");
            emit PositioningFinished(false, cv::Point3d());
            emit LogMessage("[DEBUG] PositioningFinished 信号已发出");
            return false;
        }
        
        emit LogMessage(QString("[DEBUG] Jacobian估计 - 初始激光点: (%1, %2)")
                        .arg(laserSpot.x, 0, 'f', 2)
                        .arg(laserSpot.y, 0, 'f', 2));
        
        // 估计Jacobian
        double delta = 2.0;
        cv::Mat jacobian;
        
        // X方向扰动
        cv::Point3d P_X(P_current.x + delta, P_current.y, P_current.z);
        if (!m_tracker->PointAt(P_X)) {
            emit LogMessage("[ERROR] X方向指向失败");
            emit LogMessage("[DEBUG] 正在发出 PositioningFinished(false) 信号...");
            emit PositioningFinished(false, cv::Point3d());
            emit LogMessage("[DEBUG] PositioningFinished 信号已发出");
            return false;
        }
        QThread::msleep(1000);
        
        cv::Point2f pixelX;
        if (!CaptureImage(image) || !DetectLaserSpot(image, pixelX, errorMsg)) {
            emit LogMessage("[ERROR] X方向激光点检测失败");
            emit LogMessage("[DEBUG] 正在发出 PositioningFinished(false) 信号...");
            emit PositioningFinished(false, cv::Point3d());
            emit LogMessage("[DEBUG] PositioningFinished 信号已发出");
            return false;
        }
        
        // 输出X方向扰动后的激光点位置
        emit LogMessage(QString("[DEBUG] X方向扰动后激光点: (%1, %2)")
                        .arg(pixelX.x, 0, 'f', 2)
                        .arg(pixelX.y, 0, 'f', 2));
        // 更新UI图层显示X方向扰动后的激光点位置
        emit RivetDetectionUpdated(redCircleBBox, rivetCenter, rivetRadius, pixelX);
        
        // Y方向扰动
        cv::Point3d P_Y(P_current.x, P_current.y + delta, P_current.z);
        if (!m_tracker->PointAt(P_Y)) {
            emit LogMessage("[ERROR] Y方向指向失败");
            emit LogMessage("[DEBUG] 正在发出 PositioningFinished(false) 信号...");
            emit PositioningFinished(false, cv::Point3d());
            emit LogMessage("[DEBUG] PositioningFinished 信号已发出");
            return false;
        }
        QThread::msleep(1000);
        
        cv::Point2f pixelY;
        if (!CaptureImage(image) || !DetectLaserSpot(image, pixelY, errorMsg)) {
            emit LogMessage("[ERROR] Y方向激光点检测失败");
            emit LogMessage("[DEBUG] 正在发出 PositioningFinished(false) 信号...");
            emit PositioningFinished(false, cv::Point3d());
            emit LogMessage("[DEBUG] PositioningFinished 信号已发出");
            return false;
        }
        
        // 输出Y方向扰动后的激光点位置
        emit LogMessage(QString("[DEBUG] Y方向扰动后激光点: (%1, %2)")
                        .arg(pixelY.x, 0, 'f', 2)
                        .arg(pixelY.y, 0, 'f', 2));
        // 更新UI图层显示Y方向扰动后的激光点位置
        emit RivetDetectionUpdated(redCircleBBox, rivetCenter, rivetRadius, pixelY);
        
        // 返回原位置
        if (!m_tracker->PointAt(P_current)) {
            emit LogMessage("[ERROR] 返回原位置失败");
            emit LogMessage("[DEBUG] 正在发出 PositioningFinished(false) 信号...");
            emit PositioningFinished(false, cv::Point3d());
            emit LogMessage("[DEBUG] PositioningFinished 信号已发出");
            return false;
        }
        QThread::msleep(1000);
        
        emit LogMessage(QString("[DEBUG] 返回原位置，参考激光点: (%1, %2)")
                        .arg(laserSpot.x, 0, 'f', 2)
                        .arg(laserSpot.y, 0, 'f', 2));
        // 更新UI图层显示返回原位置后的激光点位置
        emit RivetDetectionUpdated(redCircleBBox, rivetCenter, rivetRadius, laserSpot);
        
        // 计算Jacobian
        double du_dx = (pixelX.x - laserSpot.x) / delta;
        double dv_dx = (pixelX.y - laserSpot.y) / delta;
        double du_dy = (pixelY.x - laserSpot.x) / delta;
        double dv_dy = (pixelY.y - laserSpot.y) / delta;
        
        jacobian = (cv::Mat_<double>(2, 2) << du_dx, du_dy, dv_dx, dv_dy);
        
        emit LogMessage("[INFO] ✓ Jacobian估计完成");
        emit LogMessage(QString("[INFO] Jacobian矩阵:\n  [%1, %2]\n  [%3, %4]")
                        .arg(jacobian.at<double>(0, 0), 8, 'f', 4)
                        .arg(jacobian.at<double>(0, 1), 8, 'f', 4)
                        .arg(jacobian.at<double>(1, 0), 8, 'f', 4)
                        .arg(jacobian.at<double>(1, 1), 8, 'f', 4));
        
        // 在开始迭代前，先检测当前状态（Jacobian估计后激光已返回原位）
        if (!CaptureImage(image) ||
            !DetectRedCircleWithCache(image, redCircleBBox, errorMsg) ||
            !DetectRivetCenterWithCache(image, redCircleBBox, rivetCenter, rivetRadius, errorMsg) ||
            !DetectLaserSpot(image, laserSpot, errorMsg)) {
            emit LogMessage("[ERROR] Jacobian估计后检测失败: " + errorMsg);
            emit LogMessage("[DEBUG] 正在发出 PositioningFinished(false) 信号...");
            emit PositioningFinished(false, cv::Point3d());
            emit LogMessage("[DEBUG] PositioningFinished 信号已发出");
            return false;
        }
        
        dx = rivetCenter.x - laserSpot.x;
        dy = rivetCenter.y - laserSpot.y;
        pixelError = std::sqrt(dx * dx + dy * dy);
        
        emit LogMessage(QString("[DEBUG] 铆钉圆心: (%1, %2), 激光点: (%3, %4), 偏差: dx=%5, dy=%6")
                        .arg(rivetCenter.x, 0, 'f', 2)
                        .arg(rivetCenter.y, 0, 'f', 2)
                        .arg(laserSpot.x, 0, 'f', 2)
                        .arg(laserSpot.y, 0, 'f', 2)
                        .arg(dx, 0, 'f', 2)
                        .arg(dy, 0, 'f', 2));
        emit LogMessage(QString("[INFO] Jacobian估计后当前误差: %1 px").arg(pixelError, 0, 'f', 2));
        emit RivetDetectionUpdated(redCircleBBox, rivetCenter, rivetRadius, laserSpot);
        
        // 如果误差已经 <= 10px，直接跳过迭代
        if (pixelError <= 10.0f) {
            emit LogMessage(QString("[INFO] ✓ 当前误差 %1 px <= 10 px，无需Jacobian迭代，直接进入精细伺服").arg(pixelError, 0, 'f', 2));
        }
        
        // 基于Jacobian直接计算并指向（无步长限制）
        int jacobianIter = 0;
        while (pixelError > 10.0f && jacobianIter < maxIterations - 1) {
            if (m_stopRequested) {
                emit LogMessage("[WARN] 用户中止");
                emit LogMessage("[DEBUG] 正在发出 PositioningFinished(false) 信号...");
                emit PositioningFinished(false, cv::Point3d());
                emit LogMessage("[DEBUG] PositioningFinished 信号已发出");
                return false;
            }
            
            jacobianIter++;
            emit LogMessage(QString("[INFO] --- Jacobian迭代 %1 ---").arg(jacobianIter));
            
            // 计算控制量（无步长限制）
            cv::Mat deltaU = (cv::Mat_<double>(2, 1) << dx, dy);
            cv::Mat jacobianInv = jacobian.inv();
            cv::Mat deltaP_mat = jacobianInv * deltaU;
            
            cv::Point3d deltaP(deltaP_mat.at<double>(0), deltaP_mat.at<double>(1), 0.0);
            double stepNorm = std::sqrt(deltaP.x * deltaP.x + deltaP.y * deltaP.y);
            emit LogMessage(QString("[INFO] 计算步长: %1 mm（无限制）").arg(stepNorm, 0, 'f', 3));
            
            // 测量当前位置并移动
            Hardware::MeasurePoint currentPointIter;
            if (!m_tracker->MeasureSurfacePoint("JacobianCurrent", currentPointIter)) {
                emit LogMessage("[ERROR] 当前位置测量失败");
                emit LogMessage("[DEBUG] 正在发出 PositioningFinished(false) 信号...");
                emit PositioningFinished(false, cv::Point3d());
                emit LogMessage("[DEBUG] PositioningFinished 信号已发出");
                return false;
            }
            
            cv::Point3d P_target(
                currentPointIter.position.x + deltaP.x,
                currentPointIter.position.y + deltaP.y,
                currentPointIter.position.z
            );
            
            if (!PointLaserToTarget(P_target, errorMsg)) {
                emit LogMessage("[ERROR] 驱动激光失败: " + errorMsg);
                emit LogMessage("[DEBUG] 正在发出 PositioningFinished(false) 信号...");
                emit PositioningFinished(false, cv::Point3d());
                emit LogMessage("[DEBUG] PositioningFinished 信号已发出");
                return false;
            }
            
            QThread::msleep(1000);
            
            // 指向后重新检测，验证误差
            if (!CaptureImage(image) ||
                !DetectRedCircleWithCache(image, redCircleBBox, errorMsg) ||
                !DetectRivetCenterWithCache(image, redCircleBBox, rivetCenter, rivetRadius, errorMsg) ||
                !DetectLaserSpot(image, laserSpot, errorMsg)) {
                emit LogMessage("[ERROR] 检测失败: " + errorMsg);
                emit LogMessage("[DEBUG] 正在发出 PositioningFinished(false) 信号...");
                emit PositioningFinished(false, cv::Point3d());
                emit LogMessage("[DEBUG] PositioningFinished 信号已发出");
                return false;
            }
            
            dx = rivetCenter.x - laserSpot.x;
            dy = rivetCenter.y - laserSpot.y;
            pixelError = std::sqrt(dx * dx + dy * dy);
            
            emit LogMessage(QString("[DEBUG] 铆钉圆心: (%1, %2), 激光点: (%3, %4), 偏差: dx=%5, dy=%6")
                            .arg(rivetCenter.x, 0, 'f', 2)
                            .arg(rivetCenter.y, 0, 'f', 2)
                            .arg(laserSpot.x, 0, 'f', 2)
                            .arg(laserSpot.y, 0, 'f', 2)
                            .arg(dx, 0, 'f', 2)
                            .arg(dy, 0, 'f', 2));
            emit LogMessage(QString("[INFO] 指向后像素误差: %1 px").arg(pixelError, 0, 'f', 2));
            emit IterationCompleted(jacobianIter + 1, pixelError);
            
            // 发送检测结果到叠加层（不发送图像，保持实时预览）
            emit RivetDetectionUpdated(redCircleBBox, rivetCenter, rivetRadius, laserSpot);
            
            if (pixelError <= 10.0f) {
                emit LogMessage(QString("[INFO] ✓ 误差已降至 %1 px <= 10 px，Jacobian定位完成").arg(pixelError, 0, 'f', 2));
                break;
            }
        }
        
        emit LogMessage(QString("[INFO] ✓ Jacobian定位完成，像素误差: %1 px").arg(pixelError, 0, 'f', 2));
    }
    
    // ========== 阶段3：精细视觉伺服（误差<=10px）==========
    emit LogMessage("");
    emit LogMessage("[INFO] ========== 阶段3：精细视觉伺服 ==========");
    emit LogMessage(QString("[INFO] 当前误差 %1 px <= 10 px，启动视觉伺服").arg(pixelError, 0, 'f', 2));
    
    // 重新检测铆钉位置（确保最新）
    if (!CaptureImage(image)) {
        emit LogMessage("[ERROR] 精细伺服：图像采集失败");
        emit LogMessage("[DEBUG] 正在发出 PositioningFinished(false) 信号...");
        emit PositioningFinished(false, cv::Point3d());
        emit LogMessage("[DEBUG] PositioningFinished 信号已发出");
        return false;
    }
    
    if (!DetectRedCircleWithCache(image, redCircleBBox, errorMsg)) {
        emit LogMessage("[WARN] 精细伺服：红圈检测失败，使用当前结果");
    } else if (!DetectRivetCenterWithCache(image, redCircleBBox, rivetCenter, rivetRadius, errorMsg)) {
        emit LogMessage("[WARN] 精细伺服：铆钉检测失败，使用当前结果");
    } else {
        emit LogMessage(QString("[INFO] ✓ 铆钉圆心更新: (%1, %2)")
                        .arg(rivetCenter.x, 0, 'f', 2).arg(rivetCenter.y, 0, 'f', 2));
    }
    
    // 保存当前检测结果，用于阶段3的UI更新
    m_servoRedCircleBBox = redCircleBBox;
    m_servoRivetCenter = rivetCenter;
    m_servoRivetRadius = rivetRadius;
    
    // 执行视觉伺服
    bool servoSuccess = m_visualServoModule->ServoToPixel(rivetCenter, 20, pixelThreshold);
    
    if (servoSuccess) {
        emit LogMessage("");
        emit LogMessage("[INFO] ========================================");
        emit LogMessage("[INFO] ✓✓✓ 三阶段定位成功！已精确收敛到铆钉圆心");
        emit LogMessage("[INFO] ========================================");
        
        cv::Point3d finalPoint3D;
        if (CalculateRivetCenter3D(rivetCenter, finalPoint3D, errorMsg)) {
            emit LogMessage(QString("[INFO] 铆钉圆心 3D 坐标: (%1, %2, %3)")
                            .arg(finalPoint3D.x, 0, 'f', 3).arg(finalPoint3D.y, 0, 'f', 3).arg(finalPoint3D.z, 0, 'f', 3));
            emit PositioningFinished(true, finalPoint3D);
        } else {
            emit PositioningFinished(true, cv::Point3d());
        }
        
        // 生成诊断报告
        m_diagnosticLogger->SetResult(true);
        m_diagnosticLogger->AnalyzeConvergence();
        QString diagFilename = QString("data/logs/diagnosis_%1_success.txt")
            .arg(QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss"));
        m_diagnosticLogger->WriteDiagnosticReport(diagFilename);
        emit LogMessage(QString("[INFO] 诊断报告已生成: %1").arg(diagFilename));
        
        return true;
    } else {
        emit LogMessage("[WARN] 视觉伺服未完全收敛");
        emit LogMessage("[DEBUG] 正在发出 PositioningFinished(false) 信号...");
        emit PositioningFinished(false, cv::Point3d());
        emit LogMessage("[DEBUG] PositioningFinished 信号已发出");
        
        // 生成诊断报告
        m_diagnosticLogger->SetResult(false, "视觉伺服未完全收敛");
        m_diagnosticLogger->AnalyzeConvergence();
        QString diagFilename = QString("data/logs/diagnosis_%1_failure.txt")
            .arg(QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss"));
        m_diagnosticLogger->WriteDiagnosticReport(diagFilename);
        emit LogMessage(QString("[INFO] 诊断报告已生成: %1").arg(diagFilename));
        
        return false;
    }
}

void RivetPositioningModule::Stop()
{
    m_stopRequested = true;
    m_visualServoModule->Stop();
}

// ==================== 私有方法实现 ====================

bool RivetPositioningModule::CaptureImage(cv::Mat& image)
{
    // 使用 GrabFrame 获取图像
    image = m_camera->GrabFrame(1000);
    return !image.empty();
}

bool RivetPositioningModule::DetectRedCircle(
    const cv::Mat& image,
    cv::Rect& bbox,
    QString& errorMsg)
{
    try {
        emit LogMessage("[DEBUG] 开始检测红圈...");
        
        auto detections = m_redCircleDetector->Detect(image);
        
        if (detections.empty()) {
            errorMsg = "未检测到红圈（可能原因：光照不足、红圈不在视野内、模型精度不足）";
            emit LogMessage("[ERROR] " + errorMsg);
            return false;
        }
        
        auto best = RedCircleDetector::SelectBest(detections);
        if (!best.isValid()) {
            errorMsg = "检测到的红圈无效";
            emit LogMessage("[ERROR] " + errorMsg);
            return false;
        }
        
        bbox = best.bbox;
        emit LogMessage(QString("[DEBUG] 红圈检测成功: bbox=(%1,%2,%3,%4), confidence=%5")
                        .arg(bbox.x).arg(bbox.y).arg(bbox.width).arg(bbox.height)
                        .arg(best.confidence, 0, 'f', 6));
        return true;
    }
    catch (const cv::Exception& e) {
        errorMsg = QString("OpenCV 异常: %1").arg(e.what());
        emit LogMessage("[ERROR] [DetectRedCircle] " + errorMsg);
        emit LogMessage(QString("[ERROR] 异常详情: 文件=%1, 行=%2, 函数=%3")
                        .arg(e.file.c_str()).arg(e.line).arg(e.func.c_str()));
        return false;
    }
    catch (const std::exception& e) {
        errorMsg = QString("标准异常: %1").arg(e.what());
        emit LogMessage("[ERROR] [DetectRedCircle] " + errorMsg);
        return false;
    }
    catch (...) {
        errorMsg = "未知异常";
        emit LogMessage("[ERROR] [DetectRedCircle] 发生未知异常");
        return false;
    }
}

bool RivetPositioningModule::DetectRivetCenter(
    const cv::Mat& image,
    const cv::Rect& bbox,
    cv::Point2f& center,
    float& radius,
    QString& errorMsg)
{
    IRivetDetector* detector = GetCurrentRivetDetector();
    RivetResult result = detector->DetectInROI(image, bbox);
    
    if (!result.detected) {
        errorMsg = "未检测到铆钉（可能原因：ROI 内无明显圆形、边缘不清晰）";
        return false;
    }
    
    center = result.center;
    radius = result.radius;
    return true;
}

bool RivetPositioningModule::DetectLaserSpot(
    const cv::Mat& image,
    cv::Point2f& laserPixel,
    QString& errorMsg)
{
    // 使用当前选择的检测器
    auto result = GetCurrentLaserDetector()->Detect(image, false);
    
    if (!result.success) {
        errorMsg = "未检测到激光红点（可能原因：激光未开启、亮度不足）";
        return false;
    }
    
    laserPixel = result.center;
    return true;
}

bool RivetPositioningModule::MeasurePlanePoints(
    std::vector<cv::Point3d>& points3D,
    QString& errorMsg)
{
    // 实现与 CornerPositioningExperiment 相同的测量逻辑
    points3D.clear();
    
    // 步骤1：测量当前激光位置作为参考点
    Hardware::MeasurePoint refPoint;
    if (!m_tracker->MeasureSurfacePoint("RivetRefPoint", refPoint)) {
        errorMsg = "参考点测量失败";
        return false;
    }
    
    cv::Point3d P_ref = refPoint.position;
    points3D.push_back(P_ref);
    
    // 输出参考点坐标
    emit LogMessage(QString("[DEBUG] 平面测量 - 参考点P0 (实测): (%1, %2, %3)")
                    .arg(P_ref.x, 0, 'f', 3)
                    .arg(P_ref.y, 0, 'f', 3)
                    .arg(P_ref.z, 0, 'f', 3));
    
    // 步骤2：计算4个偏移点（十字分布，6mm间距 - 增大间距以提高平面拟合精度）
    double offset = 6.0;  // mm（从3mm增加到6mm）
    std::vector<cv::Point3d> targetPoints = {
        cv::Point3d(P_ref.x + offset, P_ref.y, P_ref.z),  // 右
        cv::Point3d(P_ref.x - offset, P_ref.y, P_ref.z),  // 左
        cv::Point3d(P_ref.x, P_ref.y + offset, P_ref.z),  // 上
        cv::Point3d(P_ref.x, P_ref.y - offset, P_ref.z)   // 下
    };
    
    // 输出理论目标点坐标
    emit LogMessage(QString("[DEBUG] 平面测量 - 理论目标点 (假设Z相同):"));
    for (size_t i = 0; i < targetPoints.size(); ++i) {
        emit LogMessage(QString("[DEBUG]   P%1_target: (%2, %3, %4)")
                        .arg(i + 1)
                        .arg(targetPoints[i].x, 0, 'f', 3)
                        .arg(targetPoints[i].y, 0, 'f', 3)
                        .arg(targetPoints[i].z, 0, 'f', 3));
    }
    
    // 步骤3：逐个指向并测量
    for (size_t i = 0; i < targetPoints.size(); ++i) {
        // 驱动激光到目标位置
        if (!m_tracker->PointAt(targetPoints[i])) {
            errorMsg = QString("点 %1 指向失败").arg(i + 1);
            return false;
        }
        
        QThread::msleep(500);  // 等待稳定
        
        // 测量实际3D坐标
        Hardware::MeasurePoint measuredPoint;
        QString pointName = QString("RivetPlanePoint_%1").arg(i + 1);
        
        if (!m_tracker->MeasureSurfacePoint(pointName.toStdString(), measuredPoint)) {
            errorMsg = QString("点 %1 测量失败").arg(i + 1);
            return false;
        }
        
        // 输出实际测量的点坐标
        emit LogMessage(QString("[DEBUG] 平面测量 - P%1 (实测): (%2, %3, %4)")
                        .arg(i + 1)
                        .arg(measuredPoint.position.x, 0, 'f', 3)
                        .arg(measuredPoint.position.y, 0, 'f', 3)
                        .arg(measuredPoint.position.z, 0, 'f', 3));
        
        // 计算与目标点的偏差
        cv::Point3d deviation = measuredPoint.position - targetPoints[i];
        double deviationNorm = cv::norm(deviation);
        emit LogMessage(QString("[DEBUG]   偏差: ΔX=%1, ΔY=%2, ΔZ=%3, |Δ|=%4 mm")
                        .arg(deviation.x, 0, 'f', 3)
                        .arg(deviation.y, 0, 'f', 3)
                        .arg(deviation.z, 0, 'f', 3)
                        .arg(deviationNorm, 0, 'f', 3));
        
        points3D.push_back(measuredPoint.position);
    }
    
    // 输出所有测量点的总结
    emit LogMessage(QString("[DEBUG] 平面测量完成 - 共测量 %1 个点").arg(points3D.size()));
    
    return true;
}

bool RivetPositioningModule::FitPlane(
    const std::vector<cv::Point3d>& points3D,
    QString& errorMsg)
{
    if (points3D.size() < 3) {
        errorMsg = "点数不足（至少需要3个点）";
        return false;
    }
    
    // 清除之前的平面数据
    m_planeCalibrator->Clear();
    
    // 为每个3D点添加一个虚拟像素坐标（平面拟合实际上只使用3D点）
    for (size_t i = 0; i < points3D.size(); i++) {
        cv::Point2f dummyPixel(0, 0);
        m_planeCalibrator->AddPoint(dummyPixel, points3D[i]);
    }
    
    // 拟合平面
    Experiment::PlaneResult planeResult = m_planeCalibrator->FitPlane();
    
    if (!planeResult.success) {
        errorMsg = "平面拟合失败";
        return false;
    }
    
    // ========== 平面质量评估 ==========
    emit LogMessage(QString("[INFO] 平面拟合质量评估:"));
    emit LogMessage(QString("[INFO]   - 点数: %1").arg(planeResult.numPoints));
    emit LogMessage(QString("[INFO]   - RMS误差: %1 mm").arg(planeResult.rmsError, 0, 'f', 3));
    emit LogMessage(QString("[INFO]   - 法向量: (%1, %2, %3)")
                    .arg(planeResult.normal[0], 0, 'f', 4)
                    .arg(planeResult.normal[1], 0, 'f', 4)
                    .arg(planeResult.normal[2], 0, 'f', 4));
    
    // 计算平面倾斜角度
    double normalZ_abs = std::abs(planeResult.normal[2]);
    double tiltAngle_deg = std::acos(normalZ_abs) * 180.0 / 3.14159265359;
    emit LogMessage(QString("[INFO]   - 平面倾斜角: %1° (相对于水平面)")
                    .arg(tiltAngle_deg, 0, 'f', 2));
    
    // 计算5个点的Z坐标范围
    double minZ = points3D[0].z, maxZ = points3D[0].z;
    for (const auto& pt : points3D) {
        minZ = std::min(minZ, pt.z);
        maxZ = std::max(maxZ, pt.z);
    }
    double zRange = maxZ - minZ;
    emit LogMessage(QString("[DEBUG] 测量点Z坐标范围: [%1, %2], 极差=%3 mm")
                    .arg(minZ, 0, 'f', 3)
                    .arg(maxZ, 0, 'f', 3)
                    .arg(zRange, 0, 'f', 3));
    
    // 质量检查1：RMS误差阈值（5mm）
    const double MAX_RMS_ERROR = 5.0;  // mm
    if (planeResult.rmsError > MAX_RMS_ERROR) {
        errorMsg = QString("平面拟合质量不佳：RMS误差 %1 mm > 阈值 %2 mm")
                   .arg(planeResult.rmsError, 0, 'f', 3)
                   .arg(MAX_RMS_ERROR, 0, 'f', 1);
        emit LogMessage(QString("[WARN] %1").arg(errorMsg));
        return false;
    }
    
    // 质量检查2：法向量合理性（应大致垂直于XY平面，即Z分量应接近±1）
    double normalZ = std::abs(planeResult.normal[2]);
    const double MIN_NORMAL_Z = 0.7;  // cos(45°) ≈ 0.707
    if (normalZ < MIN_NORMAL_Z) {
        errorMsg = QString("平面法向量异常：Z分量 %1 < 阈值 %2（平面过于倾斜）")
                   .arg(normalZ, 0, 'f', 3)
                   .arg(MIN_NORMAL_Z, 0, 'f', 2);
        emit LogMessage(QString("[WARN] %1").arg(errorMsg));
        return false;
    }
    
    emit LogMessage("[INFO] ✓ 平面拟合成功");
    return true;
}

bool RivetPositioningModule::CalculateRivetCenter3D(
    const cv::Point2f& rivetPixel,
    cv::Point3d& point3D,
    QString& errorMsg)
{
    if (!m_planeCalibrator->PixelToPoint3D(rivetPixel, point3D)) {
        errorMsg = "3D 坐标计算失败（可能原因：射线与平面不相交）";
        return false;
    }
    return true;
}

bool RivetPositioningModule::PointLaserToTarget(
    const cv::Point3d& target3D,
    QString& errorMsg)
{
    if (!m_tracker->PointAt(target3D)) {
        errorMsg = "跟踪仪控制失败（可能原因：通信失败、坐标超出范围）";
        return false;
    }
    return true;
}

// ==================== 检测缓存相关方法 ====================

void RivetPositioningModule::ClearDetectionCache()
{
    m_detectionCached = false;
    m_cachedRedCircleBBox = cv::Rect();
    m_cachedRivetCenter = cv::Point2f();
    m_cachedRivetRadius = 0.0f;
    
    emit LogMessage("[DEBUG] 检测缓存已清除");
}

bool RivetPositioningModule::DetectRedCircleWithCache(
    const cv::Mat& image,
    cv::Rect& bbox,
    QString& errorMsg)
{
    // 多次检测模式：直接调用实际检测
    if (m_detectionMode == DetectionMode::Multiple) {
        return DetectRedCircle(image, bbox, errorMsg);
    }
    
    // 一次检测模式：检查缓存
    if (m_detectionCached) {
        bbox = m_cachedRedCircleBBox;
        emit LogMessage("[DEBUG] 使用缓存的红圈检测结果");
        return true;
    }
    
    // 缓存未命中，调用实际检测
    return DetectRedCircle(image, bbox, errorMsg);
}

bool RivetPositioningModule::DetectRivetCenterWithCache(
    const cv::Mat& image,
    const cv::Rect& bbox,
    cv::Point2f& center,
    float& radius,
    QString& errorMsg)
{
    // 多次检测模式：直接调用实际检测
    if (m_detectionMode == DetectionMode::Multiple) {
        return DetectRivetCenter(image, bbox, center, radius, errorMsg);
    }
    
    // 一次检测模式：检查缓存
    if (m_detectionCached) {
        center = m_cachedRivetCenter;
        radius = m_cachedRivetRadius;
        emit LogMessage("[DEBUG] 使用缓存的铆钉圆心检测结果");
        return true;
    }
    
    // 缓存未命中，调用实际检测
    return DetectRivetCenter(image, bbox, center, radius, errorMsg);
}

void RivetPositioningModule::UpdateDetectionMode(const QString& detectionMode)
{
    if (detectionMode == "Multiple") {
        m_detectionMode = DetectionMode::Multiple;
        emit LogMessage("[INFO] 检测模式已更新: 多次检测");
    } else {
        m_detectionMode = DetectionMode::Once;
        emit LogMessage("[INFO] 检测模式已更新: 一次检测");
    }
    
    // 清除旧的缓存
    ClearDetectionCache();
}

Detection::ILaserSpotDetector* RivetPositioningModule::GetCurrentLaserDetector()
{
    if (m_laserDetectionMethod == LaserDetectionMethod::Traditional) {
        return m_laserDetectorTraditional.get();
    } else {
        return m_laserDetectorDNN.get();
    }
}

void RivetPositioningModule::UpdateLaserDetectionMethod(const QString& method)
{
    if (method == "Traditional") {
        m_laserDetectionMethod = LaserDetectionMethod::Traditional;
        emit LogMessage("[INFO] 激光点检测方法已切换为：传统方法");
    } else {
        m_laserDetectionMethod = LaserDetectionMethod::DeepLearning;
        emit LogMessage("[INFO] 激光点检测方法已切换为：深度学习方法");
    }
}

IRivetDetector* RivetPositioningModule::GetCurrentRivetDetector()
{
    if (m_rivetDetectionMethod == RivetDetectionMethod::Traditional) {
        return m_rivetDetectorTraditional.get();
    } else {
        return m_rivetDetectorDNN.get();
    }
}

void RivetPositioningModule::UpdateRivetDetectionMethod(const QString& method)
{
    RivetDetectionMethod oldMethod = m_rivetDetectionMethod;
    
    if (method == "Traditional") {
        m_rivetDetectionMethod = RivetDetectionMethod::Traditional;
        emit LogMessage("[INFO] 铆钉检测方法已切换为：传统方法");
    } else {
        m_rivetDetectionMethod = RivetDetectionMethod::DeepLearning;
        
        // 如果DNN模型未加载，动态加载
        if (!m_rivetDetectorDNN->IsLoaded()) {
            QString exePath = QCoreApplication::applicationDirPath();
            QString modelPath = exePath + "/data/models/all_detection/best.onnx";
            
            if (!m_rivetDetectorDNN->LoadModel(modelPath.toStdString())) {
                emit LogMessage("[ERROR] 切换失败：无法加载铆钉DNN模型");
                m_rivetDetectionMethod = oldMethod;  // 回滚
                return;
            }
            emit LogMessage("[INFO] 铆钉DNN模型加载成功");
        }
        
        emit LogMessage("[INFO] 铆钉检测方法已切换为：深度学习方法");
    }
    
    // 清除缓存
    ClearDetectionCache();
}

void RivetPositioningModule::onServoImageUpdated(const QImage& image, const cv::Point2f& laserPixel)
{
    // 转发为 RivetDetectionUpdated 信号，使用缓存的红圈和铆钉信息
    emit RivetDetectionUpdated(m_servoRedCircleBBox, m_servoRivetCenter, m_servoRivetRadius, laserPixel);
}

} // namespace Rivet

