#ifndef RIVET_DETECTOR_H
#define RIVET_DETECTOR_H

#include <opencv2/opencv.hpp>
#include "rivet/IRivetDetector.h"

namespace Rivet {

/**
 * @brief 铆钉检测器（传统 CV 方法）
 */
class RivetDetector : public IRivetDetector {
public:
    RivetDetector();
    ~RivetDetector() override;
    
    /**
     * @brief 在 ROI 内检测铆钉
     * @param image 原图（BGR 格式）
     * @param roi 红圈边界框（相对于原图）
     * @return 检测结果
     */
    RivetResult DetectInROI(const cv::Mat& image, const cv::Rect& roi) override;
    
    /**
     * @brief 检查检测器是否已就绪（传统方法始终就绪）
     */
    bool IsLoaded() const override { return true; }
    
private:
    // 硬编码参数（来自 predict&ROI.py）
    static constexpr int MEDIAN_BLUR_SIZE = 5;
    static constexpr int CANNY_LOW = 20;
    static constexpr int CANNY_HIGH = 60;
    static constexpr int MORPH_KERNEL_DIVISOR = 24;
    static constexpr int DILATE_ITERATIONS = 1;
    static constexpr int ERODE_ITERATIONS = 1;
    
    // 内部方法
    cv::Mat ExtractROI(const cv::Mat& image, const cv::Rect& roi);
    cv::Mat PreprocessROI(const cv::Mat& roiImage);
    bool FitEllipse(const cv::Mat& edges, cv::RotatedRect& ellipse);
};

} // namespace Rivet

#endif // RIVET_DETECTOR_H

