#pragma once
#pragma execution_character_set("utf-8")

#include <QObject>
#include <opencv2/opencv.hpp>
#include "hardware/CameraModule.h"
#include "hardware/TrackerModule.h"
#include "detection/ILaserSpotDetector.h"

namespace Servo {

/**
 * @brief 视觉伺服模块（独立、可复用）
 * 
 * 功能：基于Jacobian的图像视觉伺服算法
 * 输入：目标像素坐标
 * 输出：激光精确指向该像素位置
 */
class VisualServoModule : public QObject
{
    Q_OBJECT
    
public:
    /**
     * @brief 构造函数
     */
    VisualServoModule(
        Hardware::CameraModule* camera,
        Hardware::TrackerModule* tracker,
        Detection::ILaserSpotDetector* laserDetector,
        QObject* parent = nullptr
    );
    
    ~VisualServoModule();
    
    /**
     * @brief 伺服到目标像素
     * @param targetPixel 目标像素坐标
     * @param maxIterations 最大迭代次数
     * @param pixelThreshold 收敛阈值（像素）
     * @return 是否成功收敛
     */
    bool ServoToPixel(
        const cv::Point2f& targetPixel,
        int maxIterations = 10,
        float pixelThreshold = 2.0f
    );
    
    /**
     * @brief 停止伺服
     */
    void Stop();
    
signals:
    /**
     * @brief 日志消息
     */
    void LogMessage(const QString& message);
    
    /**
     * @brief 迭代完成
     */
    void IterationCompleted(int iteration, float pixelError);
    
    /**
     * @brief 伺服完成
     */
    void ServoFinished(bool success, float finalError);
    
    /**
     * @brief 图像更新（用于UI显示）
     */
    void ImageUpdated(const QImage& image, const cv::Point2f& laserPixel);
    
private:
    /**
     * @brief 估计Jacobian矩阵
     */
    bool EstimateJacobian(
        const cv::Point3d& currentPos,
        const cv::Point2f& currentPixel,
        double deltaX,
        double deltaY,
        cv::Mat& jacobian
    );
    
    /**
     * @brief 计算条件数
     */
    double ComputeConditionNumber(const cv::Mat& jacobian);
    
    /**
     * @brief 采集图像
     */
    bool CaptureImage(cv::Mat& image);
    
    /**
     * @brief 检测激光点
     */
    bool DetectLaserSpot(const cv::Mat& image, cv::Point2f& laserPixel);
    
    /**
     * @brief 计算2D距离
     */
    float Distance2D(const cv::Point2f& p1, const cv::Point2f& p2);
    
private:
    Hardware::CameraModule* m_camera;
    Hardware::TrackerModule* m_tracker;
    Detection::ILaserSpotDetector* m_laserDetector;
    
    bool m_stopRequested;
};

} // namespace Servo

