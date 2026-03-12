#pragma once
#pragma execution_character_set("utf-8")

#include <QObject>
#include <opencv2/opencv.hpp>
#include <vector>
#include <string>
#include "common/DataTypes.h"

namespace Calibration {

/**
 * @brief 相机标定模块
 * 
 * 功能：
 * 1. 相机内参标定（使用棋盘格）
 * 2. 单张图像的PnP位姿估计
 * 3. 手眼标定（AX=XB求解）
 */
class CalibrationModule : public QObject
{
    Q_OBJECT

public:
    explicit CalibrationModule(QObject* parent = nullptr);
    ~CalibrationModule();

    // ========== 相机内参标定 ==========
    /**
     * @brief 设置棋盘格配置
     */
    void SetChessboardConfig(const CalibData::ChessboardConfig& config);
    
    /**
     * @brief 获取棋盘格配置
     */
    CalibData::ChessboardConfig GetChessboardConfig() const;
    
    /**
     * @brief 添加一张标定图像
     * @param image 输入图像
     * @param imageId 图像标识符
     * @return 是否成功检测到角点
     */
    bool AddCalibrationImage(const cv::Mat& image, const std::string& imageId = "");
    
    /**
     * @brief 清除所有标定图像
     */
    void ClearCalibrationImages();
    
    /**
     * @brief 获取已添加的标定图像数量
     */
    int GetCalibrationImageCount() const;
    
    /**
     * @brief 执行相机内参标定
     * @return 标定结果
     */
    CalibData::CameraIntrinsics CalibrateCamera();
    
    /**
     * @brief 设置相机内参（如果已经标定过）
     */
    void SetCameraIntrinsics(const CalibData::CameraIntrinsics& intrinsics);
    
    /**
     * @brief 获取相机内参
     */
    CalibData::CameraIntrinsics GetCameraIntrinsics() const;
    
    /**
     * @brief 是否已完成内参标定
     */
    bool IsIntrinsicsCalibrated() const;

    // ========== PnP位姿估计 ==========
    /**
     * @brief 从单张图像估计棋盘格位姿（相对于相机）
     * @param image 输入图像
     * @param boardPose 输出位姿（T_C_B）
     * @param drawCorners 是否绘制检测到的角点
     * @return 是否成功
     */
    bool EstimateBoardPose(const cv::Mat& image, 
                          CalibData::BoardPose& boardPose,
                          cv::Mat* imageWithCorners = nullptr);
    
    /**
     * @brief 从已检测的角点估计位姿
     * @param imagePoints 图像角点
     * @param boardPose 输出位姿
     * @return 是否成功
     */
    bool EstimatePoseFromPoints(const std::vector<cv::Point2f>& imagePoints,
                                CalibData::BoardPose& boardPose);

    // ========== 棋盘格角点检测 ==========
    /**
     * @brief 检测棋盘格角点
     * @param image 输入图像
     * @param corners 检测到的角点
     * @param drawCorners 是否绘制角点
     * @return 是否成功检测
     */
    bool DetectChessboardCorners(const cv::Mat& image,
                                 std::vector<cv::Point2f>& corners,
                                 cv::Mat* imageWithCorners = nullptr);
    
    /**
     * @brief 优化角点位置（亚像素精度）
     * @param image 灰度图像
     * @param corners 角点（输入/输出）
     */
    void RefineCorners(const cv::Mat& grayImage, std::vector<cv::Point2f>& corners);

    // ========== 工具函数 ==========
    /**
     * @brief 生成棋盘格的3D坐标（在棋盘格坐标系下）
     * @return 3D点列表
     */
    std::vector<cv::Point3f> GenerateBoardPoints() const;
    
    /**
     * @brief 去畸变图像
     * @param image 输入图像
     * @return 去畸变后的图像
     */
    cv::Mat UndistortImage(const cv::Mat& image) const;
    
    /**
     * @brief 去畸变单个像素点
     * @param pixel 输入像素坐标
     * @return 去畸变后的像素坐标
     */
    cv::Point2f UndistortPixel(const cv::Point2f& pixel) const;
    
    /**
     * @brief 去畸变多个像素点
     * @param pixels 输入像素坐标列表
     * @return 去畸变后的像素坐标列表
     */
    std::vector<cv::Point2f> UndistortPixels(const std::vector<cv::Point2f>& pixels) const;
    
    /**
     * @brief 将旋转向量和平移向量转换为4x4齐次变换矩阵
     */
    static cv::Mat RvecTvecToTransform(const cv::Mat& rvec, const cv::Mat& tvec);
    
    /**
     * @brief 将4x4齐次变换矩阵分解为旋转向量和平移向量
     */
    static void TransformToRvecTvec(const cv::Mat& transform, cv::Mat& rvec, cv::Mat& tvec);

    // ========== 错误处理 ==========
    /**
     * @brief 获取最后一次错误信息
     */
    std::string GetLastError() const;

signals:
    /**
     * @brief 角点检测完成信号
     */
    void CornersDetected(int imageIndex, bool success);
    
    /**
     * @brief 标定完成信号
     */
    void CalibrationCompleted(bool success, double reprojectionError);
    
    /**
     * @brief 位姿估计完成信号
     */
    void PoseEstimated(bool success);
    
    /**
     * @brief 错误信号
     */
    void ErrorOccurred(const QString& error);
    
    /**
     * @brief 日志信号
     */
    void LogMessage(const QString& message);

private:
    /**
     * @brief 设置错误信息
     */
    void SetLastError(const std::string& error);

private:
    // 棋盘格配置
    CalibData::ChessboardConfig m_chessboardConfig;
    
    // 标定数据
    std::vector<std::vector<cv::Point2f>> m_imagePointsList;  // 所有图像的角点
    std::vector<std::string> m_imageIdList;                    // 图像标识符
    
    // 相机内参
    CalibData::CameraIntrinsics m_intrinsics;
    bool m_isIntrinsicsCalibrated;
    
    // 棋盘格3D点（固定）
    std::vector<cv::Point3f> m_boardPoints;
    
    // 图像尺寸（从第一张标定图像获取）
    cv::Size m_imageSize;
    
    // 错误信息
    std::string m_lastError;
};

} // namespace Calibration

