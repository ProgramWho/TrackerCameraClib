#pragma once
#pragma execution_character_set("utf-8")

#include <QObject>
#include <opencv2/opencv.hpp>
#include <opencv2/calib3d.hpp>
#include <vector>
#include <string>
#include "common/DataTypes.h"

namespace Calibration {

/**
 * @brief 手眼标定模块
 * 
 * 原理：
 * 求解 AX=XB 问题，其中：
 * - A = T_T_B1 * inv(T_T_B2) (跟踪仪坐标系下标定板从位姿1到位姿2的变换)
 * - B = T_C_B2 * inv(T_C_B1) (相机坐标系下标定板从位姿1到位姿2的变换)
 * - X = T_T_C (跟踪仪到相机的固定变换，即手眼标定结果)
 * 
 * 使用OpenCV的calibrateHandEye函数求解
 */
class HandEyeCalibration : public QObject
{
    Q_OBJECT

public:
    explicit HandEyeCalibration(QObject* parent = nullptr);
    ~HandEyeCalibration();

    // ========== 数据准备 ==========
    /**
     * @brief 添加一组标定数据对
     * @param cameraToBoardPose 相机到标定板的变换（T_C_B）
     * @param trackerToBoardPose 跟踪仪到标定板的变换（T_T_B）
     * @param pairIndex 数据对索引（可选）
     */
    void AddCalibrationPair(const CalibData::BoardPose& cameraToBoardPose,
                           const CalibData::BoardPose& trackerToBoardPose,
                           int pairIndex = -1);
    
    /**
     * @brief 设置所有标定数据对
     */
    void SetCalibrationPairs(const std::vector<CalibData::CalibrationPair>& pairs);
    
    /**
     * @brief 获取所有标定数据对
     */
    std::vector<CalibData::CalibrationPair> GetCalibrationPairs() const;
    
    /**
     * @brief 清除所有标定数据
     */
    void ClearCalibrationPairs();
    
    /**
     * @brief 获取标定数据对数量
     */
    int GetPairCount() const;

    // ========== 手眼标定 ==========
    /**
     * @brief 执行手眼标定
     * @param method 标定方法（默认使用Tsai方法）
     * @return 标定结果
     */
    CalibData::HandEyeResult CalibrateHandEye(
        int method = cv::CALIB_HAND_EYE_TSAI
    );
    
    /**
     * @brief 设置手眼标定结果（用于加载已有标定）
     */
    void SetHandEyeResult(const CalibData::HandEyeResult& result);
    
    /**
     * @brief 获取手眼标定结果
     */
    CalibData::HandEyeResult GetHandEyeResult() const;
    
    /**
     * @brief 是否已完成标定
     */
    bool IsCalibrated() const;

    // ========== 验证和评估 ==========
    /**
     * @brief 验证标定结果
     * @return 平均误差（mm）
     */
    double ValidateCalibration();
    
    /**
     * @brief 计算重投影误差
     * @param pairIndex 数据对索引
     * @return 误差值（mm）
     */
    double ComputeReprojectionError(int pairIndex);

    // ========== 坐标变换 ==========
    /**
     * @brief 将点从相机坐标系转换到跟踪仪坐标系
     * @param pointInCamera 相机坐标系下的点
     * @return 跟踪仪坐标系下的点
     */
    cv::Point3f TransformCameraToTracker(const cv::Point3f& pointInCamera) const;
    
    /**
     * @brief 将点从跟踪仪坐标系转换到相机坐标系
     * @param pointInTracker 跟踪仪坐标系下的点
     * @return 相机坐标系下的点
     */
    cv::Point3f TransformTrackerToCamera(const cv::Point3f& pointInTracker) const;

    // ========== 工具函数 ==========
    /**
     * @brief 计算两个变换矩阵之间的误差
     * @param T1 变换矩阵1
     * @param T2 变换矩阵2
     * @return 平移误差（mm）和旋转误差（度）
     */
    static std::pair<double, double> ComputeTransformError(const cv::Mat& T1, const cv::Mat& T2);
    
    /**
     * @brief 求逆变换矩阵
     */
    static cv::Mat InvertTransform(const cv::Mat& T);
    
    /**
     * @brief 变换矩阵相乘
     */
    static cv::Mat MultiplyTransforms(const cv::Mat& T1, const cv::Mat& T2);

    // ========== 错误处理 ==========
    /**
     * @brief 获取最后一次错误信息
     */
    std::string GetLastError() const;

signals:
    /**
     * @brief 标定完成信号
     */
    void CalibrationCompleted(bool success, double error);
    
    /**
     * @brief 错误信号
     */
    void ErrorOccurred(const QString& error);
    
    /**
     * @brief 日志消息信号
     */
    void LogMessage(const QString& message);

private:
    /**
     * @brief 设置错误信息
     */
    void SetLastError(const std::string& error);
    
    /**
     * @brief 准备OpenCV calibrateHandEye所需的数据格式
     */
    void PrepareCalibrationData(std::vector<cv::Mat>& R_gripper2base,
                               std::vector<cv::Mat>& t_gripper2base,
                               std::vector<cv::Mat>& R_target2cam,
                               std::vector<cv::Mat>& t_target2cam);

private:
    // 标定数据对
    std::vector<CalibData::CalibrationPair> m_calibrationPairs;
    
    // 标定结果
    CalibData::HandEyeResult m_result;
    bool m_isCalibrated;
    
    // 错误信息
    std::string m_lastError;
};

} // namespace Calibration

