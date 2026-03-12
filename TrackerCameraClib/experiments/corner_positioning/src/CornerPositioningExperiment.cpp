#pragma once
#pragma execution_character_set("utf-8")

#include "../include/CornerPositioningExperiment.h"
#include <QThread>
#include <QDir>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonArray>
#include <QFile>

namespace Experiment {

CornerPositioningExperiment::CornerPositioningExperiment(
    Hardware::CameraModule* camera,
    Hardware::TrackerModule* tracker,
    Calibration::CalibrationModule* calibration,
    QObject* parent)
    : QObject(parent)
    , m_camera(camera)
    , m_tracker(tracker)
    , m_calibration(calibration)
    , m_isRunning(false)
{
    // 创建子模块
    m_laserDetector = std::make_unique<Detection::LaserSpotDetectorDNN>();
    m_chessboardDetector = std::make_unique<ChessboardDetector>(m_calibration);
    m_planeCalibrator = std::make_unique<PlaneCalibrator>();
    
    qDebug() << "[CornerPositioningExperiment] Experiment created";
}

CornerPositioningExperiment::~CornerPositioningExperiment()
{
    if (m_isRunning) {
        StopExperiment();
    }
    qDebug() << "[CornerPositioningExperiment] Experiment destroyed";
}

void CornerPositioningExperiment::SetConfig(const ExperimentConfig& config)
{
    m_config = config;
    Log(QString("实验配置已更新: 目标角点=%1, 阈值=%2px, 最大迭代=%3")
        .arg(m_config.targetCornerName)
        .arg(m_config.pixelThreshold)
        .arg(m_config.maxIterations));
}

void CornerPositioningExperiment::SetHandEyeResult(const CalibData::HandEyeResult& handEye)
{
    m_handEye = handEye;
    
    // 获取相机内参
    m_intrinsics = m_calibration->GetCameraIntrinsics();
    
    // 配置平面标定器
    m_planeCalibrator->SetCalibrationData(m_intrinsics, m_handEye);
    
    Log("手眼标定结果已设置");
}

void CornerPositioningExperiment::StartExperiment()
{
    if (m_isRunning) {
        Log("实验已在运行中");
        return;
    }
    
    // 初始化结果
    m_result = ExperimentResult();
    m_result.experimentId = GenerateExperimentId();
    m_result.startTime = QDateTime::currentDateTime();
    
    m_isRunning = true;
    m_timer.start();
    
    emit ExperimentStarted();
    emit StatusUpdated("实验开始");
    Log("========== 角点定位实验开始 ==========");
    Log(QString("实验ID: %1").arg(m_result.experimentId));
    Log(QString("目标角点: %1 (索引=%2)")
        .arg(m_config.targetCornerName)
        .arg(m_config.targetCornerIndex));
    Log(QString("收敛阈值: %1 px").arg(m_config.pixelThreshold));
    Log(QString("最大迭代: %1 次").arg(m_config.maxIterations));
    
    // 开始迭代
    for (int iter = 0; iter < m_config.maxIterations; iter++) {
        if (!m_isRunning) {
            Log("实验被用户停止");
            m_result.success = false;
            m_result.errorMessage = "用户停止";
            break;
        }
        
        emit IterationStarted(iter);
        emit StatusUpdated(QString("迭代 %1/%2").arg(iter + 1).arg(m_config.maxIterations));
        Log(QString("\n---------- 迭代 %1 ----------").arg(iter));
        
        if (!RunIteration(iter)) {
            Log(QString("✗ 迭代 %1 失败").arg(iter));
            m_result.success = false;
            break;
        }
        
        // 检查是否收敛
        if (iter > 0 && m_result.finalPixelError < m_config.pixelThreshold) {
            Log(QString("✓ 收敛成功！最终误差: %1 px").arg(m_result.finalPixelError));
            m_result.success = true;
            break;
        }
    }
    
    // 结束实验
    m_result.endTime = QDateTime::currentDateTime();
    m_result.totalTime = m_timer.elapsed() / 1000.0;  // 转换为秒
    m_result.totalIterations = static_cast<int>(m_result.iterations.size());
    
    if (m_result.totalIterations > 0) {
        m_result.averageIterationTime = m_result.totalTime / m_result.totalIterations;
        
        // 计算平均平面RMS
        double sumRMS = 0;
        for (const auto& iter : m_result.iterations) {
            sumRMS += iter.planeResult.rmsError;
        }
        m_result.averagePlaneRMS = static_cast<float>(sumRMS / m_result.totalIterations);
    }
    
    m_isRunning = false;
    
    Log("\n========== 实验结束 ==========");
    Log(QString("总耗时: %1 秒").arg(m_result.totalTime, 0, 'f', 2));
    Log(QString("总迭代: %1 次").arg(m_result.totalIterations));
    Log(QString("最终误差: %1 px").arg(m_result.finalPixelError, 0, 'f', 2));
    Log(QString("结果: %1").arg(m_result.success ? "✓ 成功" : "✗ 失败"));
    
    if (m_config.saveDebugInfo) {
        SaveExperimentResult();
    }
    
    emit ExperimentFinished(m_result.success);
    emit StatusUpdated(m_result.success ? "实验成功" : "实验失败");
}

void CornerPositioningExperiment::StopExperiment()
{
    if (m_isRunning) {
        m_isRunning = false;
        Log("实验停止请求已发送");
    }
}

bool CornerPositioningExperiment::RunIteration(int iteration)
{
    IterationData iterData;
    iterData.iteration = iteration;
    iterData.timestamp = m_timer.elapsed() / 1000.0;
    
    // 步骤1: 拍摄图像
    cv::Mat image;
    if (!CaptureImage(image)) {
        iterData.statusMessage = "图像采集失败";
        m_result.iterations.push_back(iterData);
        return false;
    }
    
    // 步骤2: 检测目标角点
    cv::Point2f targetPixel;
    if (!DetectTargetCorner(image, targetPixel)) {
        iterData.statusMessage = "角点检测失败";
        m_result.iterations.push_back(iterData);
        return false;
    }
    iterData.targetPixel = targetPixel;
    m_result.targetPixel = targetPixel;
    
    // 步骤3: 检测激光红点（首次迭代可能没有）
    cv::Point2f laserPixel;
    bool laserDetected = DetectLaserSpot(image, laserPixel);
    if (laserDetected) {
        iterData.laserPixel = laserPixel;
        m_result.finalLaserPixel = laserPixel;
        
        // 步骤4: 计算偏差并判断收敛
        float pixelError;
        if (CheckConvergence(targetPixel, laserPixel, pixelError)) {
            iterData.pixelError = targetPixel - laserPixel;
            iterData.pixelErrorNorm = pixelError;
            m_result.finalPixelError = pixelError;
            m_result.errorHistory.push_back(pixelError);
            
            Log(QString("  像素偏差: Δp = (%1, %2), |Δp| = %3 px")
                .arg(iterData.pixelError.x, 8, 'f', 3)
                .arg(iterData.pixelError.y, 8, 'f', 3)
                .arg(pixelError, 8, 'f', 3));
            
            emit IterationCompleted(iteration, pixelError);
            
            // 首次迭代后判断收敛
            if (iteration > 0 && pixelError < m_config.pixelThreshold) {
                iterData.statusMessage = "收敛成功";
                m_result.iterations.push_back(iterData);
                return true;
            }
        }
    } else {
        Log("  未检测到激光红点（首次迭代正常）");
    }
    
    // 步骤5: 测量平面点
    std::vector<cv::Point3d> planePoints3D;
    if (!MeasurePlanePoints(planePoints3D)) {
        iterData.statusMessage = "平面点测量失败";
        m_result.iterations.push_back(iterData);
        return false;
    }
    
    // 步骤6: 拟合平面
    if (!FitPlane(planePoints3D)) {
        iterData.statusMessage = "平面拟合失败";
        m_result.iterations.push_back(iterData);
        return false;
    }
    
    // 获取平面拟合结果
    iterData.planeResult = m_planeCalibrator->GetLastPlaneResult();
    
    // 步骤7: 计算目标角点3D坐标
    cv::Point3d targetPoint3D;
    if (!CalculateTargetPoint3D(targetPixel, targetPoint3D)) {
        iterData.statusMessage = "3D坐标计算失败";
        m_result.iterations.push_back(iterData);
        return false;
    }
    iterData.targetPoint3D = targetPoint3D;
    m_result.targetPoint3D = targetPoint3D;
    
    // 步骤8: 驱动激光指向目标
    if (!PointLaserToTarget(targetPoint3D)) {
        iterData.statusMessage = "激光指向失败";
        m_result.iterations.push_back(iterData);
        return false;
    }
    
    iterData.statusMessage = "迭代成功";
    m_result.iterations.push_back(iterData);
    
    // 保存图像
    if (m_config.saveImages) {
        SaveIterationImage(iteration, image);
    }
    
    return true;
}

bool CornerPositioningExperiment::CaptureImage(cv::Mat& image)
{
    Log("  [1/8] 拍摄图像...");
    
    if (!m_camera || !m_camera->IsConnected()) {
        Log("  ✗ 相机未连接");
        return false;
    }
    
    image = m_camera->GrabFrame(3000);
    if (image.empty()) {
        Log("  ✗ 图像采集失败");
        return false;
    }
    
    Log(QString("  ✓ 图像采集成功 (%1x%2)").arg(image.cols).arg(image.rows));
    
    // 发送图像更新信号
    QImage qImage(image.data, image.cols, image.rows, 
                 static_cast<int>(image.step), QImage::Format_BGR888);
    emit ImageUpdated(qImage.copy());
    
    return true;
}

bool CornerPositioningExperiment::DetectTargetCorner(const cv::Mat& image, 
                                                     cv::Point2f& targetPixel)
{
    Log("  [2/8] 检测目标角点...");
    
    auto result = m_chessboardDetector->Detect(image, false);
    if (!result.detected) {
        Log(QString("  ✗ 棋盘格检测失败: %1").arg(result.errorMessage));
        return false;
    }
    
    targetPixel = m_chessboardDetector->GetCorner(m_config.targetCornerIndex);
    if (targetPixel.x < 0 || targetPixel.y < 0) {
        Log(QString("  ✗ 无效的角点索引: %1").arg(m_config.targetCornerIndex));
        return false;
    }
    
    Log(QString("  ✓ 目标角点: (%1, %2)").arg(targetPixel.x, 8, 'f', 3).arg(targetPixel.y, 8, 'f', 3));
    return true;
}

bool CornerPositioningExperiment::DetectLaserSpot(const cv::Mat& image, 
                                                  cv::Point2f& laserPixel)
{
    Log("  [3/8] 检测激光红点...");
    
    auto result = m_laserDetector->Detect(image, false);
    if (!result.success) {
        Log("  ○ 未检测到激光红点");
        return false;
    }
    
    laserPixel = result.center;
    Log(QString("  ✓ 激光红点: (%1, %2), 亮度=%3")
        .arg(laserPixel.x, 8, 'f', 3).arg(laserPixel.y, 8, 'f', 3).arg(result.intensity, 8, 'f', 3));
    return true;
}

bool CornerPositioningExperiment::CheckConvergence(const cv::Point2f& targetPixel,
                                                   const cv::Point2f& laserPixel,
                                                   float& pixelError)
{
    Log("  [4/8] 计算像素偏差...");
    
    cv::Point2f delta = targetPixel - laserPixel;
    pixelError = std::sqrt(delta.x * delta.x + delta.y * delta.y);
    
    return true;
}

bool CornerPositioningExperiment::MeasurePlanePoints(
    std::vector<cv::Point3d>& points3D)
{
    Log("  [5/8] 测量平面点...");
    
    if (!m_tracker || !m_tracker->IsConnected()) {
        Log("  ✗ 跟踪仪未连接");
        return false;
    }
    
    points3D.clear();
    
    // ========== 步骤1：测量当前激光位置作为参考点 ==========
    Log("    正在测量参考点（当前激光位置）...");
    
    Hardware::MeasurePoint refPoint;
    if (!m_tracker->MeasureSinglePoint("RefPoint", refPoint)) {
        Log("      ✗ 参考点测量失败");
        return false;
    }
    
    cv::Point3d P_ref = refPoint.position;
    points3D.push_back(P_ref);
    
    Log(QString("      ✓ 参考点: (%1, %2, %3) mm")
        .arg(P_ref.x, 0, 'f', 2)
        .arg(P_ref.y, 0, 'f', 2)
        .arg(P_ref.z, 0, 'f', 2));
    
    // ========== 步骤2：计算4个偏移点（十字分布，50mm间距） ==========
    double offset = 50.0;  // mm
    std::vector<cv::Point3d> targetPoints = {
        cv::Point3d(P_ref.x + offset, P_ref.y, P_ref.z),  // 右
        cv::Point3d(P_ref.x - offset, P_ref.y, P_ref.z),  // 左
        cv::Point3d(P_ref.x, P_ref.y + offset, P_ref.z),  // 上
        cv::Point3d(P_ref.x, P_ref.y - offset, P_ref.z)   // 下
    };
    
    // ========== 步骤3：逐个指向并测量 ==========
    for (size_t i = 0; i < targetPoints.size(); ++i) {
        Log(QString("    正在指向并测量点 %1/4...").arg(i + 1));
        
        // 驱动激光到目标位置
        if (!m_tracker->PointAt(targetPoints[i])) {
            Log(QString("      ✗ 点 %1 指向失败").arg(i + 1));
            return false;
        }
        
        QThread::msleep(2000);  // 等待稳定
        
        // 测量实际3D坐标
        Hardware::MeasurePoint measuredPoint;
        QString pointName = QString("PlanePoint_%1").arg(i + 1);
        
        if (!m_tracker->MeasureSinglePoint(pointName.toStdString(), measuredPoint)) {
            Log(QString("      ✗ 点 %1 测量失败").arg(i + 1));
            return false;
        }
        
        points3D.push_back(measuredPoint.position);
        
        Log(QString("      ✓ 点 %1: (%2, %3, %4)")
            .arg(i + 1)
            .arg(measuredPoint.position.x, 0, 'f', 2)
            .arg(measuredPoint.position.y, 0, 'f', 2)
            .arg(measuredPoint.position.z, 0, 'f', 2));
    }
    
    Log(QString("    平面点测量完成，共 %1 个点").arg(points3D.size()));
    return true;
}

bool CornerPositioningExperiment::FitPlane(
    const std::vector<cv::Point3d>& points3D)
{
    Log("  [6/8] 拟合平面...");
    
    if (points3D.size() < 3) {
        Log("  ✗ 点数不足（至少需要3个点）");
        return false;
    }
    
    // 清除之前的平面数据
    m_planeCalibrator->Clear();
    
    // 使用3D点拟合平面（不需要像素坐标）
    // 注意：PlaneCalibrator::FitPlane() 需要修改为支持纯3D点拟合
    // 这里我们直接调用拟合方法
    
    // 临时方案：为每个3D点添加一个虚拟像素坐标
    // 因为平面拟合实际上只使用3D点
    for (size_t i = 0; i < points3D.size(); i++) {
        cv::Point2f dummyPixel(0, 0);  // 虚拟像素坐标
        m_planeCalibrator->AddPoint(dummyPixel, points3D[i]);
    }
    
    // 拟合平面
    PlaneResult planeResult = m_planeCalibrator->FitPlane();
    
    if (!planeResult.success) {
        Log("  ✗ 平面拟合失败");
        return false;
    }
    
    Log(QString("  ✓ 平面拟合成功: RMS=%1 mm").arg(planeResult.rmsError, 0, 'f', 3));
    Log(QString("    法向量: (%1, %2, %3)")
        .arg(planeResult.normal[0], 0, 'f', 6)
        .arg(planeResult.normal[1], 0, 'f', 6)
        .arg(planeResult.normal[2], 0, 'f', 6));
    Log(QString("    常数d: %1").arg(planeResult.d, 0, 'f', 3));
    
    return true;
}

bool CornerPositioningExperiment::CalculateTargetPoint3D(
    const cv::Point2f& targetPixel,
    cv::Point3d& targetPoint3D)
{
    Log("  [7/8] 计算目标3D坐标...");
    
    if (!m_planeCalibrator->PixelToPoint3D(targetPixel, targetPoint3D)) {
        Log("  ✗ 3D坐标计算失败");
        return false;
    }
    
    Log(QString("  ✓ 目标3D坐标: (%1, %2, %3) mm")
        .arg(targetPoint3D.x, 8, 'f', 3)
        .arg(targetPoint3D.y, 8, 'f', 3)
        .arg(targetPoint3D.z, 8, 'f', 3));
    
    return true;
}

bool CornerPositioningExperiment::PointLaserToTarget(const cv::Point3d& targetPoint3D)
{
    Log("  [8/8] 驱动激光指向目标...");
    
    if (!m_tracker || !m_tracker->IsConnected()) {
        Log("  ✗ 跟踪仪未连接");
        return false;
    }
    
    if (!m_tracker->PointAt(targetPoint3D)) {
        Log(QString("  ✗ 激光指向失败: %1")
            .arg(QString::fromStdString(m_tracker->GetLastError())));
        return false;
    }
    
    Log("  ✓ 激光指向命令已发送");
    
    // 等待激光稳定
    QThread::msleep(1000);
    
    return true;
}

void CornerPositioningExperiment::SaveExperimentResult()
{
    QString dirPath = "experiments/corner_positioning/data/experiment_results";
    QDir dir;
    if (!dir.exists(dirPath)) {
        dir.mkpath(dirPath);
    }
    
    QString filePath = QString("%1/%2.json")
        .arg(dirPath)
        .arg(m_result.experimentId);
    
    // 构造JSON
    QJsonObject json;
    json["experiment_id"] = m_result.experimentId;
    json["start_time"] = m_result.startTime.toString(Qt::ISODate);
    json["end_time"] = m_result.endTime.toString(Qt::ISODate);
    json["total_time"] = m_result.totalTime;
    json["success"] = m_result.success;
    json["error_message"] = m_result.errorMessage;
    
    // 配置
    QJsonObject configJson;
    configJson["target_corner_index"] = m_config.targetCornerIndex;
    configJson["target_corner_name"] = m_config.targetCornerName;
    configJson["pixel_threshold"] = static_cast<double>(m_config.pixelThreshold);
    configJson["max_iterations"] = m_config.maxIterations;
    configJson["plane_point_distance"] = static_cast<double>(m_config.planePointDistance);
    json["config"] = configJson;
    
    // 结果
    QJsonObject resultJson;
    resultJson["total_iterations"] = m_result.totalIterations;
    resultJson["final_pixel_error"] = static_cast<double>(m_result.finalPixelError);
    resultJson["average_iteration_time"] = static_cast<double>(m_result.averageIterationTime);
    resultJson["average_plane_rms"] = static_cast<double>(m_result.averagePlaneRMS);
    json["result"] = resultJson;
    
    // 迭代历史
    QJsonArray iterationsJson;
    for (const auto& iter : m_result.iterations) {
        QJsonObject iterJson;
        iterJson["iteration"] = iter.iteration;
        iterJson["pixel_error_norm"] = static_cast<double>(iter.pixelErrorNorm);
        iterJson["plane_rms"] = iter.planeResult.rmsError;
        iterJson["timestamp"] = iter.timestamp;
        iterJson["status"] = iter.statusMessage;
        iterationsJson.append(iterJson);
    }
    json["iterations"] = iterationsJson;
    
    // 保存文件
    QFile file(filePath);
    if (file.open(QIODevice::WriteOnly)) {
        QJsonDocument doc(json);
        file.write(doc.toJson(QJsonDocument::Indented));
        file.close();
        Log(QString("实验结果已保存: %1").arg(filePath));
    } else {
        Log(QString("保存实验结果失败: %1").arg(filePath));
    }
}

void CornerPositioningExperiment::SaveIterationImage(int iteration, const cv::Mat& image)
{
    QString dirPath = "experiments/corner_positioning/data/images";
    QDir dir;
    if (!dir.exists(dirPath)) {
        dir.mkpath(dirPath);
    }
    
    QString filePath = QString("%1/%2_iter_%3.png")
        .arg(dirPath)
        .arg(m_result.experimentId)
        .arg(iteration, 3, 10, QChar('0'));
    
    if (cv::imwrite(filePath.toStdString(), image)) {
        qDebug() << "[CornerPositioningExperiment] Image saved:" << filePath;
    }
}

QString CornerPositioningExperiment::GenerateExperimentId()
{
    return QString("exp_%1").arg(QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss"));
}

void CornerPositioningExperiment::Log(const QString& message)
{
    QString timestamp = QDateTime::currentDateTime().toString("HH:mm:ss");
    QString logMessage = QString("[%1] %2").arg(timestamp).arg(message);
    
    qDebug().noquote() << logMessage;
    emit LogMessage(message);
}

} // namespace Experiment

