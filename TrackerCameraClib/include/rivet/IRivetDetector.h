#ifndef IRIVET_DETECTOR_H
#define IRIVET_DETECTOR_H

#include <opencv2/opencv.hpp>

namespace Rivet {

/**
 * @brief 铆钉检测结果结构
 */
struct RivetResult {
    cv::Point2f center;      // 圆心（相对于原图的坐标）
    float radius;            // 半径
    cv::RotatedRect ellipse; // 拟合的椭圆
    bool detected;           // 是否检测到
    
    RivetResult() : center(0, 0), radius(0), detected(false) {}
};

/**
 * @brief 铆钉检测器接口基类
 * 
 * 定义统一的铆钉检测接口，支持多种检测方法：
 * - 传统方法（Canny边缘检测 + 轮廓拟合椭圆）
 * - 深度学习方法（YOLOv8 ONNX）
 */
class IRivetDetector {
public:
    virtual ~IRivetDetector() = default;
    
    /**
     * @brief 在 ROI 内检测铆钉
     * @param image 原图（BGR 格式）
     * @param roi 红圈边界框（相对于原图）
     * @return 检测结果
     */
    virtual RivetResult DetectInROI(const cv::Mat& image, const cv::Rect& roi) = 0;
    
    /**
     * @brief 检查检测器是否已就绪
     * @return 是否已加载（对于模型）或已初始化（对于传统方法）
     */
    virtual bool IsLoaded() const = 0;
};

} // namespace Rivet

#endif // IRIVET_DETECTOR_H
