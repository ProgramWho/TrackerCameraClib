#include "../../include/rivet/RivetDetector.h"
#include "../../include/common/FileLogger.h"
#include <algorithm>

namespace Rivet {

RivetDetector::RivetDetector()
{
}

RivetDetector::~RivetDetector()
{
}

RivetResult RivetDetector::DetectInROI(
    const cv::Mat& image,
    const cv::Rect& roi)
{
    RivetResult result;
    
    Common::FileLogger::Instance().Debug("RivetDetector", 
        QString("[传统方法] 开始检测铆钉，ROI=(%1,%2,%3,%4)")
        .arg(roi.x).arg(roi.y).arg(roi.width).arg(roi.height));
    
    // 1. 提取 ROI
    cv::Mat roiImage = ExtractROI(image, roi);
    if (roiImage.empty()) {
        Common::FileLogger::Instance().Error("RivetDetector", 
            "[传统方法] ROI 提取失败（ROI 超出图像范围）");
        return result;
    }
    
    Common::FileLogger::Instance().Debug("RivetDetector", 
        QString("[传统方法] ROI 提取成功，尺寸=%1x%2")
        .arg(roiImage.cols).arg(roiImage.rows));
    
    // 2. 预处理
    cv::Mat edges = PreprocessROI(roiImage);
    
    // 3. 拟合椭圆
    cv::RotatedRect ellipse;
    if (!FitEllipse(edges, ellipse)) {
        Common::FileLogger::Instance().Error("RivetDetector", 
            "[传统方法] 椭圆拟合失败（未找到有效轮廓）");
        return result;
    }
    
    // 4. 转换坐标到原图
    result.center.x = ellipse.center.x + roi.x;
    result.center.y = ellipse.center.y + roi.y;
    result.radius = (ellipse.size.width + ellipse.size.height) / 4.0f;
    result.ellipse = ellipse;
    result.ellipse.center = result.center;  // 更新椭圆中心到原图坐标
    result.detected = true;
    
    Common::FileLogger::Instance().Debug("RivetDetector", 
        QString("[传统方法] 检测成功：圆心=(%1,%2), 半径=%3")
        .arg(result.center.x, 0, 'f', 2)
        .arg(result.center.y, 0, 'f', 2)
        .arg(result.radius, 0, 'f', 2));
    
    return result;
}

cv::Mat RivetDetector::ExtractROI(const cv::Mat& image, const cv::Rect& roi)
{
    // 确保 ROI 在图像范围内
    cv::Rect safeROI = roi & cv::Rect(0, 0, image.cols, image.rows);
    if (safeROI.width <= 0 || safeROI.height <= 0) {
        return cv::Mat();
    }
    return image(safeROI).clone();
}

cv::Mat RivetDetector::PreprocessROI(const cv::Mat& roiImage)
{
    cv::Mat gray, blurred, edges;
    
    // 1. 转灰度
    if (roiImage.channels() == 3) {
        cv::cvtColor(roiImage, gray, cv::COLOR_BGR2GRAY);
    } else {
        gray = roiImage.clone();
    }
    
    Common::FileLogger::Instance().Debug("RivetDetector", 
        "[传统方法] 灰度化完成");
    
    // 2. 中值滤波
    cv::medianBlur(gray, blurred, MEDIAN_BLUR_SIZE);
    
    Common::FileLogger::Instance().Debug("RivetDetector", 
        QString("[传统方法] 中值滤波完成，核大小=%1").arg(MEDIAN_BLUR_SIZE));
    
    // 3. Canny 边缘检测
    cv::Canny(blurred, edges, CANNY_LOW, CANNY_HIGH);
    
    Common::FileLogger::Instance().Debug("RivetDetector", 
        QString("[传统方法] Canny边缘检测完成，阈值=[%1,%2]")
        .arg(CANNY_LOW).arg(CANNY_HIGH));
    
    // 4. 形态学处理
    int length = std::min(roiImage.cols, roiImage.rows);
    int kernelSize = std::max(1, length / MORPH_KERNEL_DIVISOR);
    cv::Mat kernel = cv::getStructuringElement(
        cv::MORPH_RECT,
        cv::Size(kernelSize, kernelSize)
    );
    
    cv::dilate(edges, edges, kernel, cv::Point(-1, -1), DILATE_ITERATIONS);
    cv::erode(edges, edges, kernel, cv::Point(-1, -1), ERODE_ITERATIONS);
    
    Common::FileLogger::Instance().Debug("RivetDetector", 
        QString("[传统方法] 形态学处理完成，核大小=%1").arg(kernelSize));
    
    return edges;
}

bool RivetDetector::FitEllipse(const cv::Mat& edges, cv::RotatedRect& ellipse)
{
    // 查找轮廓
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(edges, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    
    if (contours.empty()) {
        Common::FileLogger::Instance().Debug("RivetDetector", 
            "[传统方法] 未找到任何轮廓");
        return false;
    }
    
    Common::FileLogger::Instance().Debug("RivetDetector", 
        QString("[传统方法] 找到 %1 个轮廓").arg(contours.size()));
    
    // 找到最大轮廓
    auto maxContour = std::max_element(
        contours.begin(), contours.end(),
        [](const std::vector<cv::Point>& a, const std::vector<cv::Point>& b) {
            return cv::contourArea(a) < cv::contourArea(b);
        }
    );
    
    double maxArea = cv::contourArea(*maxContour);
    Common::FileLogger::Instance().Debug("RivetDetector", 
        QString("[传统方法] 最大轮廓面积=%1, 点数=%2")
        .arg(maxArea, 0, 'f', 2).arg(maxContour->size()));
    
    // 至少需要 5 个点才能拟合椭圆
    if (maxContour->size() < 5) {
        Common::FileLogger::Instance().Debug("RivetDetector", 
            "[传统方法] 轮廓点数不足（需要至少5个点）");
        return false;
    }
    
    // 拟合椭圆
    ellipse = cv::fitEllipse(*maxContour);
    
    Common::FileLogger::Instance().Debug("RivetDetector", 
        QString("[传统方法] 椭圆拟合成功：中心=(%1,%2), 尺寸=(%3,%4)")
        .arg(ellipse.center.x, 0, 'f', 2)
        .arg(ellipse.center.y, 0, 'f', 2)
        .arg(ellipse.size.width, 0, 'f', 2)
        .arg(ellipse.size.height, 0, 'f', 2));
    
    return true;
}

} // namespace Rivet

