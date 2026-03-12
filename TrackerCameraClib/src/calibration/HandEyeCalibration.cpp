#pragma once
#pragma execution_character_set("utf-8")

#include "calibration/HandEyeCalibration.h"
#include <QDebug>
#include <cmath>
#include "hardware/TrackerModule.h"

namespace Calibration {

HandEyeCalibration::HandEyeCalibration(QObject* parent)
    : QObject(parent)
    , m_isCalibrated(false)
{
}

HandEyeCalibration::~HandEyeCalibration()
{
}

// ========== 数据准备 ==========

void HandEyeCalibration::AddCalibrationPair(const CalibData::BoardPose& cameraToBoardPose,
                                           const CalibData::BoardPose& trackerToBoardPose,
                                           int pairIndex)
{
    CalibData::CalibrationPair pair;
    pair.cameraToBoardPose = cameraToBoardPose;
    pair.trackerToBoardPose = trackerToBoardPose;
    pair.pairIndex = (pairIndex >= 0) ? pairIndex : (int)m_calibrationPairs.size();
    
    m_calibrationPairs.push_back(pair);
    
    qDebug() << "Added calibration pair" << pair.pairIndex 
             << "(total pairs:" << m_calibrationPairs.size() << ")";
}

void HandEyeCalibration::SetCalibrationPairs(const std::vector<CalibData::CalibrationPair>& pairs)
{
    m_calibrationPairs = pairs;
    qDebug() << "Set" << pairs.size() << "calibration pairs";
}

std::vector<CalibData::CalibrationPair> HandEyeCalibration::GetCalibrationPairs() const
{
    return m_calibrationPairs;
}

void HandEyeCalibration::ClearCalibrationPairs()
{
    m_calibrationPairs.clear();
    qDebug() << "Cleared all calibration pairs";
}

int HandEyeCalibration::GetPairCount() const
{
    return (int)m_calibrationPairs.size();
}

// ========== 手眼标定 ==========

CalibData::HandEyeResult HandEyeCalibration::CalibrateHandEye(int method)
{
    if (m_calibrationPairs.size() < 3) {
        SetLastError("Need at least 3 calibration pairs");
        emit CalibrationCompleted(false, -1.0);
        return CalibData::HandEyeResult();
    }
    
    qDebug() << "Starting hand-eye calibration with" << m_calibrationPairs.size() << "pairs...";
    
    // 准备数据
    std::vector<cv::Mat> R_gripper2base, t_gripper2base;
    std::vector<cv::Mat> R_target2cam, t_target2cam;
    
    PrepareCalibrationData(R_gripper2base, t_gripper2base, R_target2cam, t_target2cam);
    
    // 直接求解手眼标定：T_T_C * T_C_B = T_T_B
    // 使用简化方法：对于每对数据 T_T_C = T_T_B * inv(T_C_B)
    // 然后对多组结果取平均（这是一个简化的方法，更严格的应该用Tsai-Lenz算法）
    
    std::vector<cv::Mat> T_TC_list;
    
    for (size_t i = 0; i < m_calibrationPairs.size(); i++) {
        const auto& pair = m_calibrationPairs[i];
        cv::Mat T_C_B = pair.cameraToBoardPose.T;
        cv::Mat T_T_B = pair.trackerToBoardPose.T;
        
        // T_T_C = T_T_B * inv(T_C_B)
        cv::Mat T_C_B_inv = InvertTransform(T_C_B);
        cv::Mat T_T_C = MultiplyTransforms(T_T_B, T_C_B_inv);
        
        T_TC_list.push_back(T_T_C);
        
        // 详细输出每组的T_T_C
        QString logMsg = QString("【数据对%1】独立求解 T_T_C (跟踪仪→相机):").arg(i + 1);
        emit LogMessage(logMsg);
        
        logMsg = QString("  平移 t = [%1, %2, %3] mm")
            .arg(T_T_C.at<double>(0,3), 8, 'f', 2)
            .arg(T_T_C.at<double>(1,3), 8, 'f', 2)
            .arg(T_T_C.at<double>(2,3), 8, 'f', 2);
        emit LogMessage(logMsg);
        
        qDebug() << "Pair" << (i+1) << "T_T_C:";
        qDebug() << "  t = [" << T_T_C.at<double>(0,3) << "," << T_T_C.at<double>(1,3) << "," << T_T_C.at<double>(2,3) << "]";
        
        // 验证这个独立解的误差
        cv::Mat T_T_B_verify = MultiplyTransforms(T_T_C, T_C_B);
        auto [error_trans, error_rot] = ComputeTransformError(T_T_B_verify, T_T_B);
        
        logMsg = QString("  验证误差: 平移=%1mm, 旋转=%2度")
            .arg(error_trans, 8, 'f', 2)
            .arg(error_rot, 6, 'f', 2);
        emit LogMessage(logMsg);
        qDebug() << "  Verification: trans_error =" << error_trans << "mm, rot_error =" << error_rot << "deg";
    }
    
    // 简单平均（注意：旋转矩阵的平均需要特殊处理，这里只是粗略估计）
    // 更严格的方法应该使用四元数平均或者优化算法
    m_result.T_TC = cv::Mat::zeros(4, 4, CV_64F);
    for (const auto& T : T_TC_list) {
        m_result.T_TC += T;
    }
    m_result.T_TC /= (double)T_TC_list.size(); // 修复：直接除以数量，不+1
    m_result.T_TC.at<double>(3, 3) = 1.0; // 确保齐次坐标的最后一个元素为1
    
    m_result.R_TC = m_result.T_TC(cv::Rect(0, 0, 3, 3)).clone();
    m_result.t_TC = m_result.T_TC(cv::Rect(3, 0, 1, 3)).clone();
    m_result.method = method;
    
    qDebug() << "Direct solution - average T_T_C:";
    
    m_isCalibrated = true;
    
    // 验证标定结果
    double error = ValidateCalibration();
    m_result.error = error;
    
    qDebug() << "Hand-eye calibration completed!";
    qDebug() << "Method:" << method;
    qDebug() << "Average error:" << error << "mm";
    qDebug() << "T_TC (Tracker to Camera):";
    qDebug() << "  R = [" << m_result.R_TC.at<double>(0,0) << "," << m_result.R_TC.at<double>(0,1) << "," << m_result.R_TC.at<double>(0,2) << "]";
    qDebug() << "      [" << m_result.R_TC.at<double>(1,0) << "," << m_result.R_TC.at<double>(1,1) << "," << m_result.R_TC.at<double>(1,2) << "]";
    qDebug() << "      [" << m_result.R_TC.at<double>(2,0) << "," << m_result.R_TC.at<double>(2,1) << "," << m_result.R_TC.at<double>(2,2) << "]";
    qDebug() << "  t = [" << m_result.t_TC.at<double>(0) << "," << m_result.t_TC.at<double>(1) << "," << m_result.t_TC.at<double>(2) << "]";
    
    emit CalibrationCompleted(true, error);
    
    return m_result;
}

void HandEyeCalibration::SetHandEyeResult(const CalibData::HandEyeResult& result)
{
    m_result = result;
    m_isCalibrated = !result.R_TC.empty() && !result.t_TC.empty();
    qDebug() << "Hand-eye result set externally";
}

CalibData::HandEyeResult HandEyeCalibration::GetHandEyeResult() const
{
    return m_result;
}

bool HandEyeCalibration::IsCalibrated() const
{
    return m_isCalibrated;
}

// ========== 验证和评估 ==========

double HandEyeCalibration::ValidateCalibration()
{
    if (!m_isCalibrated) {
        SetLastError("Not calibrated yet");
        return -1.0;
    }
    
    if (m_calibrationPairs.empty()) {
        SetLastError("No calibration pairs");
        return -1.0;
    }
    
    emit LogMessage("\n========== 手眼标定结果验证 ==========");
    emit LogMessage(QString("正在验证 %1 组标定数据对...").arg(m_calibrationPairs.size()));
    
    double totalError = 0.0;
    int validCount = 0;
    
    for (size_t i = 0; i < m_calibrationPairs.size(); i++) {
        double error = ComputeReprojectionError(i);
        if (error >= 0) {
            totalError += error;
            validCount++;
        }
    }
    
    double avgError = (validCount > 0) ? (totalError / validCount) : -1.0;
    
    emit LogMessage(QString("\n【验证总结】平均误差: %1 mm（共%2组数据）")
        .arg(avgError, 0, 'f', 2)
        .arg(validCount));
    emit LogMessage("==========================================\n");
    
    qDebug() << "Validation: average error =" << avgError << "mm over" << validCount << "pairs";
    
    return avgError;
}

double HandEyeCalibration::ComputeReprojectionError(int pairIndex)
{
    if (!m_isCalibrated) {
        return -1.0;
    }
    
    if (pairIndex < 0 || pairIndex >= (int)m_calibrationPairs.size()) {
        return -1.0;
    }
    
    const auto& pair = m_calibrationPairs[pairIndex];
    
    cv::Mat T_C_B = pair.cameraToBoardPose.T;
    cv::Mat T_T_B_measured = pair.trackerToBoardPose.T;
    
    // 物理关系验证：T_T_C * T_C_B = T_T_B
    // m_result.T_TC = T_T_C（跟踪仪→相机）
    // T_C_B = 相机→标定板
    // T_T_B_measured = 跟踪仪→标定板（测量值）
    
    // 计算预测的 T_T_B
    cv::Mat T_T_B_predicted = MultiplyTransforms(m_result.T_TC, T_C_B);
    
    // 计算误差
    auto [error_trans, error_rot] = ComputeTransformError(T_T_B_predicted, T_T_B_measured);
    
    // 输出到日志和调试窗口
    QString logMsg = QString("【数据对%1验证】T_TC = 跟踪仪→相机").arg(pairIndex + 1);
    emit LogMessage(logMsg);
    qDebug() << "Pair" << pairIndex << ": T_TC = T_T_C (Tracker -> Camera)";
    
    logMsg = QString("  平移误差=%1mm, 旋转误差=%2度")
        .arg(error_trans, 8, 'f', 2)
        .arg(error_rot, 6, 'f', 2);
    emit LogMessage(logMsg);
    qDebug() << "  Translation error =" << error_trans << "mm, Rotation error =" << error_rot << "deg";
    
    return error_trans;
}

// ========== 坐标变换 ==========

cv::Point3f HandEyeCalibration::TransformCameraToTracker(const cv::Point3f& pointInCamera) const
{
    if (!m_isCalibrated) {
        qDebug() << "Not calibrated, cannot transform point";
        return cv::Point3f(0, 0, 0);
    }
    
    // 将点转换为齐次坐标
    cv::Mat p_camera = (cv::Mat_<double>(4, 1) << pointInCamera.x, pointInCamera.y, pointInCamera.z, 1.0);
    
    // 变换到跟踪仪坐标系
    cv::Mat p_tracker = m_result.T_TC * p_camera;
    
    return cv::Point3f(
        (float)p_tracker.at<double>(0),
        (float)p_tracker.at<double>(1),
        (float)p_tracker.at<double>(2)
    );
}

cv::Point3f HandEyeCalibration::TransformTrackerToCamera(const cv::Point3f& pointInTracker) const
{
    if (!m_isCalibrated) {
        qDebug() << "Not calibrated, cannot transform point";
        return cv::Point3f(0, 0, 0);
    }
    
    // 计算逆变换
    cv::Mat T_C_T = InvertTransform(m_result.T_TC);
    
    // 将点转换为齐次坐标
    cv::Mat p_tracker = (cv::Mat_<double>(4, 1) << pointInTracker.x, pointInTracker.y, pointInTracker.z, 1.0);
    
    // 变换到相机坐标系
    cv::Mat p_camera = T_C_T * p_tracker;
    
    return cv::Point3f(
        (float)p_camera.at<double>(0),
        (float)p_camera.at<double>(1),
        (float)p_camera.at<double>(2)
    );
}

// ========== 工具函数 ==========

std::pair<double, double> HandEyeCalibration::ComputeTransformError(const cv::Mat& T1, const cv::Mat& T2)
{
    // 平移误差
    cv::Mat t1 = T1(cv::Rect(3, 0, 1, 3));
    cv::Mat t2 = T2(cv::Rect(3, 0, 1, 3));
    cv::Mat dt = t1 - t2;
    double translationError = cv::norm(dt);
    
    // 旋转误差
    cv::Mat R1 = T1(cv::Rect(0, 0, 3, 3));
    cv::Mat R2 = T2(cv::Rect(0, 0, 3, 3));
    cv::Mat dR = R1 * R2.t();
    
    // 从旋转矩阵计算旋转角度
    double trace = dR.at<double>(0,0) + dR.at<double>(1,1) + dR.at<double>(2,2);
    double angle = std::acos((trace - 1.0) / 2.0);
    double rotationError = angle * 180.0 / CV_PI;  // 转换为度
    
    return {translationError, rotationError};
}

cv::Mat HandEyeCalibration::InvertTransform(const cv::Mat& T)
{
    cv::Mat T_inv = cv::Mat::eye(4, 4, CV_64F);
    
    // R的逆 = R的转置
    cv::Mat R = T(cv::Rect(0, 0, 3, 3));
    cv::Mat R_inv = R.t();
    R_inv.copyTo(T_inv(cv::Rect(0, 0, 3, 3)));
    
    // t的逆 = -R^T * t
    cv::Mat t = T(cv::Rect(3, 0, 1, 3));
    cv::Mat t_inv = -R_inv * t;
    t_inv.copyTo(T_inv(cv::Rect(3, 0, 1, 3)));
    
    return T_inv;
}

cv::Mat HandEyeCalibration::MultiplyTransforms(const cv::Mat& T1, const cv::Mat& T2)
{
    return T1 * T2;
}

// ========== 错误处理 ==========

std::string HandEyeCalibration::GetLastError() const
{
    return m_lastError;
}

void HandEyeCalibration::SetLastError(const std::string& error)
{
    m_lastError = error;
    qDebug() << "[HandEyeCalibration Error]" << error.c_str();
    emit ErrorOccurred(QString::fromStdString(error));
}

// ========== 私有函数 ==========

void HandEyeCalibration::PrepareCalibrationData(std::vector<cv::Mat>& R_gripper2base,
                                               std::vector<cv::Mat>& t_gripper2base,
                                               std::vector<cv::Mat>& R_target2cam,
                                               std::vector<cv::Mat>& t_target2cam)
{
    R_gripper2base.clear();
    t_gripper2base.clear();
    R_target2cam.clear();
    t_target2cam.clear();
    
    for (const auto& pair : m_calibrationPairs) {
        // OpenCV calibrateHandEye 标准方程: A * X = X * B
        // 我们的物理关系: T_T_C * T_C_B = T_T_B
        //
        // 正确的映射 (经过数学推导验证):
        // - gripper2base = T_C_B (相机→标定板)
        // - target2cam = T_T_B (跟踪仪→标定板)
        // - 输出 cam2gripper = T_C_T = inv(T_T_C) (相机→跟踪仪)
        //
        // 验证: T_C_B * T_C_T = T_C_T * T_T_B
        //      => T_C_B * inv(T_T_C) = inv(T_T_C) * T_T_B
        //      => T_C_B = inv(T_T_C) * T_T_B * T_T_C
        //      => T_T_C * T_C_B * inv(T_T_C) = T_T_B  ✓
        
        R_gripper2base.push_back(pair.cameraToBoardPose.R.clone());
        t_gripper2base.push_back(pair.cameraToBoardPose.tvec.clone());
        
        R_target2cam.push_back(pair.trackerToBoardPose.R.clone());
        t_target2cam.push_back(pair.trackerToBoardPose.tvec.clone());
    }
    
    qDebug() << "Prepared" << R_gripper2base.size() << "sets of calibration data";
}

} // namespace Calibration

