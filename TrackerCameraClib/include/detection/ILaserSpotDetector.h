#pragma once
#pragma execution_character_set("utf-8")

#include <opencv2/opencv.hpp>
#include <string>

namespace Detection {

/**
 * @brief 激光红点检测结果
 */
struct LaserSpotResult {
    bool success;                    // 是否检测成功
    cv::Point2f center;              // 激光中心（亚像素精度）
    double intensity;                // 最大亮度
    float radius;                    // 激光光斑半径
    std::string errorMessage;        // 错误信息
    cv::Mat debugImage;              // 调试图像（可选）
    
    LaserSpotResult()
        : success(false)
        , center(0, 0)
        , intensity(0)
        , radius(0)
    {}
};

/**
 * @brief 激光点检测器接口基类
 * 
 * 定义统一的激光点检测接口，支持多种检测方法：
 * - 传统方法（HSV颜色过滤 + 亮度峰值）
 * - 深度学习方法（YOLOv8 ONNX）
 */
class ILaserSpotDetector {
public:
    virtual ~ILaserSpotDetector() = default;
    
    /**
     * @brief 检测激光点
     * @param image 输入图像（BGR 格式）
     * @param generateDebugImage 是否生成调试图像
     * @return 检测结果
     */
    virtual LaserSpotResult Detect(const cv::Mat& image, bool generateDebugImage = false) = 0;
    
    /**
     * @brief 检查检测器是否已就绪
     * @return 是否已加载（对于模型）或已初始化（对于传统方法）
     */
    virtual bool IsLoaded() const = 0;
};

} // namespace Detection

