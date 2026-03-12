#pragma once
#pragma execution_character_set("utf-8")

#include "ExperimentDataTypes.h"
#include "calibration/CalibrationModule.h"
#include <opencv2/opencv.hpp>
#include <QDebug>

namespace Experiment {

/**
 * @brief 棋盘格检测器（实验用简化版）
 * 
 * 复用CalibrationModule的检测功能，提供简化接口
 */
class ChessboardDetector
{
public:
    /**
     * @brief 检测结果
     */
    struct Result {
        bool detected;                       // 是否检测到
        std::vector<cv::Point2f> corners;    // 所有角点（按行列顺序）
        cv::Mat imageWithCorners;            // 标注了角点的图像
        QString errorMessage;                // 错误信息
        
        Result() : detected(false) {}
    };
    
    ChessboardDetector(Calibration::CalibrationModule* calibration);
    ~ChessboardDetector();
    
    /**
     * @brief 检测棋盘格
     * @param image 输入图像
     * @param drawCorners 是否绘制角点
     * @return 检测结果
     */
    Result Detect(const cv::Mat& image, bool drawCorners = false);
    
    /**
     * @brief 获取指定索引的角点
     * @param cornerIndex 角点索引（0-based，按行列顺序）
     * @return 角点像素坐标，失败返回(-1, -1)
     */
    cv::Point2f GetCorner(int cornerIndex) const;
    
    /**
     * @brief 获取角点总数
     */
    int GetCornerCount() const;
    
    /**
     * @brief 获取棋盘格配置
     */
    CalibData::ChessboardConfig GetChessboardConfig() const;
    
private:
    Calibration::CalibrationModule* m_calibration;
    std::vector<cv::Point2f> m_lastCorners;
};

} // namespace Experiment

