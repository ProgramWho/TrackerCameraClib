#pragma execution_character_set("utf-8")

#include "servo/VisualServoModule.h"
#include <QThread>
#include <QImage>
#include <cmath>

namespace Servo {

VisualServoModule::VisualServoModule(
    Hardware::CameraModule* camera,
    Hardware::TrackerModule* tracker,
    Detection::ILaserSpotDetector* laserDetector,
    QObject* parent)
    : QObject(parent)
    , m_camera(camera)
    , m_tracker(tracker)
    , m_laserDetector(laserDetector)
    , m_stopRequested(false)
{
}

VisualServoModule::~VisualServoModule()
{
}

void VisualServoModule::Stop()
{
    m_stopRequested = true;
}

bool VisualServoModule::ServoToPixel(
    const cv::Point2f& targetPixel,
    int maxIterations,
    float pixelThreshold)
{
    m_stopRequested = false;
    
    emit LogMessage(QString("[INFO] 开始视觉伺服（最大迭代: %1, 阈值: %2 px）")
                    .arg(maxIterations).arg(pixelThreshold));
    
    // ========== 阶段1：估计初始Jacobian ==========
    emit LogMessage("[INFO] [阶段1] 估计图像Jacobian矩阵...");
    
    // 1. 获取当前跟踪仪位置
    Hardware::MeasurePoint currentPoint;
    if (!m_tracker->MeasureSurfacePoint("ServoInit", currentPoint)) {
        emit LogMessage("[ERROR] 无法测量当前位置");
        return false;
    }
    cv::Point3d P_current = currentPoint.position;
    
    emit LogMessage(QString("[INFO] 当前位置: (%1, %2, %3)")
                    .arg(P_current.x, 0, 'f', 3).arg(P_current.y, 0, 'f', 3).arg(P_current.z, 0, 'f', 3));
    
    // 2. 检测当前激光像素
    cv::Mat imageInit;
    if (!CaptureImage(imageInit)) {
        emit LogMessage("[ERROR] 图像采集失败");
        return false;
    }
    
    cv::Point2f laserPixelInit;
    if (!DetectLaserSpot(imageInit, laserPixelInit)) {
        emit LogMessage("[ERROR] 激光检测失败");
        return false;
    }
    
    emit LogMessage(QString("[INFO] 当前激光像素: (%1, %2)")
                    .arg(laserPixelInit.x, 0, 'f', 2).arg(laserPixelInit.y, 0, 'f', 2));
    
    // 3. 估计Jacobian
    cv::Mat jacobian;
    double deltaX = 1.0;  // mm
    double deltaY = 1.0;  // mm
    
    if (!EstimateJacobian(P_current, laserPixelInit, deltaX, deltaY, jacobian)) {
        emit LogMessage("[ERROR] Jacobian估计失败");
        return false;
    }
    
    emit LogMessage("[INFO] ✓ Jacobian矩阵估计成功:");
    emit LogMessage(QString("[INFO]   J = [%1, %2]")
                    .arg(jacobian.at<double>(0,0), 8, 'f', 4)
                    .arg(jacobian.at<double>(0,1), 8, 'f', 4));
    emit LogMessage(QString("[INFO]       [%1, %2]")
                    .arg(jacobian.at<double>(1,0), 8, 'f', 4)
                    .arg(jacobian.at<double>(1,1), 8, 'f', 4));
    
    // 4. 检查条件数
    double condNumber = ComputeConditionNumber(jacobian);
    emit LogMessage(QString("[INFO] Jacobian条件数: %1").arg(condNumber, 0, 'f', 2));
    
    if (condNumber > 100.0) {
        emit LogMessage("[WARN] Jacobian条件数过大，可能接近奇异");
    }
    
    // ========== 阶段2：视觉伺服迭代 ==========
    emit LogMessage("");
    emit LogMessage("[INFO] [阶段2] 视觉伺服迭代...");
    
    // 控制参数
    double lambda = 0.5;  // 控制增益
    double maxStep = 10.0;  // 单步最大移动距离（mm）(增大以加快收敛)
    int jacobianUpdateInterval = 5;  // 每5次迭代更新Jacobian
    
    // 误差监控
    float previousError = 1e6;  // 上一次的误差
    int errorIncreaseCount = 0;  // 连续误差增大计数
    
    // 自适应步长:误差大时用大步长,误差小时用小步长
    auto adaptiveMaxStep = [](float pixelError) -> double {
        if (pixelError > 100.0f) return 10.0;  // 远距离:大步长
        if (pixelError > 50.0f) return 5.0;    // 中距离:中步长
        if (pixelError > 20.0f) return 3.0;    // 近距离:小步长
        return 2.0;                             // 精细调整:最小步长
    };
    
    for (int iter = 1; iter <= maxIterations; ++iter) {
        if (m_stopRequested) {
            emit LogMessage("[WARN] 用户中止视觉伺服");
            emit ServoFinished(false, 0);
            return false;
        }
        
        emit LogMessage("");
        emit LogMessage(QString("[INFO] --- 伺服迭代 %1/%2 ---").arg(iter).arg(maxIterations));
        
        // 1. 采集图像
        cv::Mat image;
        if (!CaptureImage(image)) {
            emit LogMessage("[ERROR] 图像采集失败");
            emit ServoFinished(false, 0);
            return false;
        }
        
        // 2. 检测激光点
        cv::Point2f laserPixel;
        if (!DetectLaserSpot(image, laserPixel)) {
            emit LogMessage("[ERROR] 激光检测失败");
            emit ServoFinished(false, 0);
            return false;
        }
        
        // 3. 计算像素误差
        cv::Point2f deltaPixel;
        deltaPixel.x = targetPixel.x - laserPixel.x;
        deltaPixel.y = targetPixel.y - laserPixel.y;
        float pixelError = Distance2D(targetPixel, laserPixel);
        
        emit LogMessage(QString("[INFO] 像素误差: %1 px (Δu=%2, Δv=%3)")
                        .arg(pixelError, 0, 'f', 2).arg(deltaPixel.x, 0, 'f', 2).arg(deltaPixel.y, 0, 'f', 2));
        
        // 发射迭代完成信号
        emit IterationCompleted(iter, pixelError);
        
        // 发射图像更新信号
        QImage qImage(image.data, image.cols, image.rows, image.step, QImage::Format_RGB888);
        emit ImageUpdated(qImage.rgbSwapped(), laserPixel);
        
        // 4. 收敛判断
        if (pixelError < pixelThreshold) {
            emit LogMessage(QString("[INFO] ✓ 收敛成功！最终误差: %1 px").arg(pixelError, 0, 'f', 2));
            emit ServoFinished(true, pixelError);
            return true;
        }
        
        // 4.1 误差增大检测(防止发散)
        if (iter > 1) {
            if (pixelError > previousError * 1.1) {  // 误差增大超过10%
                errorIncreaseCount++;
                emit LogMessage(QString("[WARN] 误差增大: %1 → %2 px (第%3次)")
                                .arg(previousError, 0, 'f', 2)
                                .arg(pixelError, 0, 'f', 2)
                                .arg(errorIncreaseCount));
                
                if (errorIncreaseCount >= 2) {
                    emit LogMessage("[ERROR] 连续2次误差增大,可能发散,停止迭代");
                    emit ServoFinished(false, pixelError);
                    return false;
                }
            } else {
                errorIncreaseCount = 0;  // 重置计数
            }
        }
        previousError = pixelError;
        
        // 5. 计算控制量：ΔP = λ · J^(-1) · Δu
        // Δu定义：target - current
        cv::Mat deltaU = (cv::Mat_<double>(2, 1) << deltaPixel.x, deltaPixel.y);
        cv::Mat jacobianInv = jacobian.inv();
        cv::Mat deltaP_mat = lambda * jacobianInv * deltaU;
        
        cv::Point3d deltaP(
            deltaP_mat.at<double>(0),
            deltaP_mat.at<double>(1),
            0.0  // 固定Z方向
        );
        
        emit LogMessage(QString("[INFO] 计算控制量: ΔP = (%1, %2, %3) mm")
                        .arg(deltaP.x, 0, 'f', 3).arg(deltaP.y, 0, 'f', 3).arg(deltaP.z, 0, 'f', 3));
        
        // 6. 自适应步长限幅（防止发散）
        double currentMaxStep = adaptiveMaxStep(pixelError);
        double stepNorm = std::sqrt(deltaP.x * deltaP.x + deltaP.y * deltaP.y);
        if (stepNorm > currentMaxStep) {
            double scale = currentMaxStep / stepNorm;
            deltaP.x *= scale;
            deltaP.y *= scale;
            emit LogMessage(QString("[INFO] 步长限幅: %1 mm → %2 mm (自适应)")
                            .arg(stepNorm, 0, 'f', 3).arg(currentMaxStep, 0, 'f', 3));
        }
        
        // 7. 测量当前位置
        Hardware::MeasurePoint currentPoint;
        if (!m_tracker->MeasureSurfacePoint("ServoCurrent", currentPoint)) {
            emit LogMessage("[ERROR] 当前位置测量失败");
            emit ServoFinished(false, pixelError);
            return false;
        }
        
        // 7.1 检查Z坐标合理性(防止激光打到远处物体)
        if (iter > 1) {
            double zDiff = std::abs(currentPoint.position.z - P_current.z);
            if (zDiff > 50.0) {  // Z方向偏差超过50mm,认为打到了其他表面
                emit LogMessage(QString("[ERROR] Z坐标异常: 初始=%1, 当前=%2, 偏差=%3 mm")
                                .arg(P_current.z, 0, 'f', 1)
                                .arg(currentPoint.position.z, 0, 'f', 1)
                                .arg(zDiff, 0, 'f', 1));
                emit LogMessage("[ERROR] 激光可能打到了其他表面,停止迭代");
                emit ServoFinished(false, pixelError);
                return false;
            }
        }
        
        // 8. 计算目标位置
        cv::Point3d P_target;
        P_target.x = currentPoint.position.x + deltaP.x;
        P_target.y = currentPoint.position.y + deltaP.y;
        P_target.z = currentPoint.position.z + deltaP.z;
        
        emit LogMessage(QString("[INFO] 目标位置: (%1, %2, %3)")
                        .arg(P_target.x, 0, 'f', 3).arg(P_target.y, 0, 'f', 3).arg(P_target.z, 0, 'f', 3));
        
        // 9. 移动跟踪仪
        if (!m_tracker->PointAt(P_target)) {
            emit LogMessage("[ERROR] 跟踪仪移动失败");
            emit ServoFinished(false, pixelError);
            return false;
        }
        
        emit LogMessage("[INFO] ✓ 跟踪仪已移动");
        QThread::msleep(2000);
        
        // 10. 定期更新Jacobian
        if (iter % jacobianUpdateInterval == 0) {
            emit LogMessage("[INFO] [更新Jacobian]");
            
            // 测量当前位置
            Hardware::MeasurePoint updatePoint;
            if (m_tracker->MeasureSurfacePoint("ServoUpdate", updatePoint)) {
                // 检测当前激光像素
                cv::Mat imageUpdate;
                if (CaptureImage(imageUpdate)) {
                    cv::Point2f laserPixelUpdate;
                    if (DetectLaserSpot(imageUpdate, laserPixelUpdate)) {
                        // 重新估计Jacobian
                        cv::Mat jacobianNew;
                        if (EstimateJacobian(updatePoint.position, laserPixelUpdate, 
                                           deltaX, deltaY, jacobianNew)) {
                            jacobian = jacobianNew;
                            
                            double condNumberNew = ComputeConditionNumber(jacobian);
                            emit LogMessage(QString("[INFO] ✓ Jacobian已更新，条件数: %1")
                                          .arg(condNumberNew, 0, 'f', 2));
                        }
                    }
                }
            }
        }
    }
    
    // 达到最大迭代次数
    emit LogMessage(QString("[WARN] 视觉伺服达到最大迭代次数 %1").arg(maxIterations));
    emit ServoFinished(false, 0);
    return false;
}

bool VisualServoModule::EstimateJacobian(
    const cv::Point3d& currentPos,
    const cv::Point2f& currentPixel,
    double deltaX,
    double deltaY,
    cv::Mat& jacobian)
{
    emit LogMessage(QString("[INFO] 估计Jacobian: δX=%1 mm, δY=%2 mm")
                    .arg(deltaX, 0, 'f', 2).arg(deltaY, 0, 'f', 2));
    
    // 记录初始像素
    double u0 = currentPixel.x;
    double v0 = currentPixel.y;
    
    // ========== X方向微扰 ==========
    emit LogMessage("[INFO] X方向微扰...");
    
    cv::Point3d P_x(currentPos.x + deltaX, currentPos.y, currentPos.z);
    
    if (!m_tracker->PointAt(P_x)) {
        emit LogMessage("[ERROR] X方向移动失败");
        return false;
    }
    
    QThread::msleep(2000);
    
    cv::Mat imageX;
    if (!CaptureImage(imageX)) {
        emit LogMessage("[ERROR] X方向图像采集失败");
        return false;
    }
    
    cv::Point2f laserPixelX;
    if (!DetectLaserSpot(imageX, laserPixelX)) {
        emit LogMessage("[ERROR] X方向激光检测失败");
        return false;
    }
    
    double u_x = laserPixelX.x;
    double v_x = laserPixelX.y;
    
    emit LogMessage(QString("[INFO] ✓ X微扰像素: (%1, %2)").arg(u_x, 0, 'f', 2).arg(v_x, 0, 'f', 2));
    
    // ========== Y方向微扰 ==========
    emit LogMessage("[INFO] Y方向微扰...");
    
    // 先回到初始位置
    if (!m_tracker->PointAt(currentPos)) {
        emit LogMessage("[ERROR] 回到初始位置失败");
        return false;
    }
    
    QThread::msleep(2000);
    
    cv::Point3d P_y(currentPos.x, currentPos.y + deltaY, currentPos.z);
    
    if (!m_tracker->PointAt(P_y)) {
        emit LogMessage("[ERROR] Y方向移动失败");
        return false;
    }
    
    QThread::msleep(2000);
    
    cv::Mat imageY;
    if (!CaptureImage(imageY)) {
        emit LogMessage("[ERROR] Y方向图像采集失败");
        return false;
    }
    
    cv::Point2f laserPixelY;
    if (!DetectLaserSpot(imageY, laserPixelY)) {
        emit LogMessage("[ERROR] Y方向激光检测失败");
        return false;
    }
    
    double u_y = laserPixelY.x;
    double v_y = laserPixelY.y;
    
    emit LogMessage(QString("[INFO] ✓ Y微扰像素: (%1, %2)").arg(u_y, 0, 'f', 2).arg(v_y, 0, 'f', 2));
    
    // ========== 回到初始位置 ==========
    if (!m_tracker->PointAt(currentPos)) {
        emit LogMessage("[ERROR] 回到初始位置失败");
        return false;
    }
    
    QThread::msleep(2000);
    
    // ========== 计算Jacobian ==========
    jacobian = cv::Mat::zeros(2, 2, CV_64F);
    
    jacobian.at<double>(0, 0) = (u_x - u0) / deltaX;  // ∂u/∂X
    jacobian.at<double>(0, 1) = (u_y - u0) / deltaY;  // ∂u/∂Y
    jacobian.at<double>(1, 0) = (v_x - v0) / deltaX;  // ∂v/∂X
    jacobian.at<double>(1, 1) = (v_y - v0) / deltaY;  // ∂v/∂Y
    
    emit LogMessage("[INFO] ✓ Jacobian计算完成");
    
    // 调试输出:验证Jacobian符号
    emit LogMessage(QString("[DEBUG] Jacobian验证: X+%1mm → u%2%3px, v%4%5px")
                    .arg(deltaX, 0, 'f', 1)
                    .arg((u_x > u0) ? "+" : "")
                    .arg(u_x - u0, 0, 'f', 2)
                    .arg((v_x > v0) ? "+" : "")
                    .arg(v_x - v0, 0, 'f', 2));
    emit LogMessage(QString("[DEBUG] Jacobian验证: Y+%1mm → u%2%3px, v%4%5px")
                    .arg(deltaY, 0, 'f', 1)
                    .arg((u_y > u0) ? "+" : "")
                    .arg(u_y - u0, 0, 'f', 2)
                    .arg((v_y > v0) ? "+" : "")
                    .arg(v_y - v0, 0, 'f', 2));
    
    return true;
}

double VisualServoModule::ComputeConditionNumber(const cv::Mat& jacobian)
{
    // 使用SVD计算条件数
    cv::Mat w, u, vt;
    cv::SVD::compute(jacobian, w, u, vt);
    
    double sigma_max = w.at<double>(0);
    double sigma_min = w.at<double>(1);
    
    if (sigma_min < 1e-10) {
        return 1e10;  // 近似奇异
    }
    
    return sigma_max / sigma_min;
}

bool VisualServoModule::CaptureImage(cv::Mat& image)
{
    image = m_camera->GrabFrame(1000);
    if (image.empty()) {
        return false;
    }
    return true;
}

bool VisualServoModule::DetectLaserSpot(const cv::Mat& image, cv::Point2f& laserPixel)
{
    auto result = m_laserDetector->Detect(image, false);
    
    if (!result.success) {
        return false;
    }
    
    laserPixel = result.center;
    return true;
}

float VisualServoModule::Distance2D(const cv::Point2f& p1, const cv::Point2f& p2)
{
    float dx = p2.x - p1.x;
    float dy = p2.y - p1.y;
    return std::sqrt(dx * dx + dy * dy);
}

} // namespace Servo

