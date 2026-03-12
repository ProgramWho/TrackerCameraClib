#pragma once
#pragma execution_character_set("utf-8")

#include <opencv2/opencv.hpp>
#include <QString>
#include <QDateTime>
#include <vector>

namespace VisualServo {

/**
 * @brief 单次迭代数据
 */
struct IterationData {
    int iteration;                      // 迭代次数
    cv::Point2f targetPixel;            // 目标像素
    cv::Point2f laserPixel;             // 激光像素
    float pixelError;                   // 像素误差
    double timestamp;                   // 时间戳（秒）
    cv::Mat jacobian;                   // Jacobian矩阵（可选）
    
    IterationData()
        : iteration(0)
        , targetPixel(-1, -1)
        , laserPixel(-1, -1)
        , pixelError(0)
        , timestamp(0)
    {}
};

/**
 * @brief 实验结果
 */
struct ExperimentResult {
    QDateTime startTime;                // 开始时间
    QDateTime endTime;                  // 结束时间
    double totalTime;                   // 总耗时（秒）
    bool success;                       // 是否成功
    int totalIterations;                // 总迭代次数
    float finalPixelError;              // 最终像素误差
    cv::Point2f targetPixel;            // 目标像素
    cv::Point2f finalLaserPixel;        // 最终激光像素
    std::vector<IterationData> iterations;  // 迭代历史
    
    ExperimentResult()
        : totalTime(0)
        , success(false)
        , totalIterations(0)
        , finalPixelError(0)
        , targetPixel(-1, -1)
        , finalLaserPixel(-1, -1)
    {}
};

} // namespace VisualServo

