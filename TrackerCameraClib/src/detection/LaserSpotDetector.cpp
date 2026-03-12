#pragma once
#pragma execution_character_set("utf-8")

#include "detection/LaserSpotDetector.h"

namespace Detection {

LaserSpotDetector::LaserSpotDetector()
{
    qDebug() << "[LaserSpotDetector] Detector created";
}

LaserSpotDetector::~LaserSpotDetector()
{
    qDebug() << "[LaserSpotDetector] Detector destroyed";
}

void LaserSpotDetector::SetConfig(const Config& config)
{
    m_config = config;
    qDebug() << "[LaserSpotDetector] Config updated:"
             << "minBrightness=" << m_config.minBrightness
             << "spotRadius=" << m_config.spotRadius;
}

LaserSpotResult LaserSpotDetector::Detect(const cv::Mat& image, bool generateDebugImage)
{
    LaserSpotResult result;
    
    if (image.empty()) {
        qDebug() << "[LaserSpotDetector] Empty image";
        return result;
    }
    
    // ========== Step 1: HSV颜色过滤（粗定位） ==========
    cv::Mat mask;
    if (m_config.useAdaptiveThreshold) {
        mask = AdaptiveColorFilter(image);
    } else {
        mask = ColorFilter(image);
    }
    
    // 添加mask统计日志
    int maskArea = cv::countNonZero(mask);
    qDebug() << "[LaserSpotDetector] Color filter result:"
             << "maskArea=" << maskArea
             << "imageArea=" << (image.cols * image.rows)
             << "ratio=" << (static_cast<float>(maskArea) / (image.cols * image.rows));
    
    // 如果mask太小,尝试更宽松的阈值(降级模式)
    if (maskArea < 50) {
        qDebug() << "[LaserSpotDetector] Mask too small, trying relaxed thresholds...";
        
        cv::Mat hsv;
        cv::cvtColor(image, hsv, cv::COLOR_BGR2HSV);
        
        // 极度宽松的阈值:只要求是红色,不限制饱和度和亮度
        cv::Scalar relaxedLower1(0, 0, 50);      // S=0, V=50
        cv::Scalar relaxedUpper1(20, 255, 255);  // H扩大到20
        cv::Scalar relaxedLower2(160, 0, 50);    // S=0, V=50
        cv::Scalar relaxedUpper2(180, 255, 255);
        
        cv::Mat mask1, mask2;
        cv::inRange(hsv, relaxedLower1, relaxedUpper1, mask1);
        cv::inRange(hsv, relaxedLower2, relaxedUpper2, mask2);
        mask = mask1 | mask2;
        
        // 形态学处理
        cv::Mat kernel = cv::getStructuringElement(
            cv::MORPH_ELLIPSE,
            cv::Size(m_config.morphKernelSize, m_config.morphKernelSize)
        );
        cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
        cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);
        
        maskArea = cv::countNonZero(mask);
        qDebug() << "[LaserSpotDetector] Relaxed filter result: maskArea=" << maskArea;
    }
    
    // ========== Step 2: 亮度峰值检测（精定位） ==========
    double maxIntensity = 0;
    cv::Point roughCenter = FindBrightestPoint(image, mask, maxIntensity);
    
    // 亮度阈值检查(同时检查绝对亮度和相对对比度)
    if (maxIntensity < m_config.minBrightness || maxIntensity == 0) {
        qDebug() << "[LaserSpotDetector] Detection failed:"
                 << "max=" << maxIntensity
                 << "threshold=" << m_config.minBrightness;
        return result;
    }
    
    // ========== 新增: 形状和尺寸验证(宽松模式) ==========
    bool shapeOk = VerifySpotShape(mask, roughCenter, m_config.spotRadius);
    bool sizeOk = VerifySpotSize(mask, roughCenter, m_config.spotRadius);
    
    if (!shapeOk) {
        qDebug() << "[LaserSpotDetector] Shape verification failed, but continuing...";
    }
    
    if (!sizeOk) {
        qDebug() << "[LaserSpotDetector] Size verification failed, but continuing...";
    }
    
    // 只有当两个验证都失败时才真正失败
    if (!shapeOk && !sizeOk) {
        qDebug() << "[LaserSpotDetector] Both shape and size verification failed";
        return result;
    }
    
    // ========== Step 3: 亚像素质心计算 ==========
    std::vector<cv::Mat> channels;
    cv::split(image, channels);
    cv::Mat redChannel = channels[2];  // BGR顺序，红色是第2通道
    
    cv::Point2f subpixelCenter = CalculateSubpixelCenter(
        redChannel, roughCenter, m_config.spotRadius);
    
    if (subpixelCenter.x < 0 || subpixelCenter.y < 0) {
        qDebug() << "[LaserSpotDetector] Subpixel calculation failed";
        return result;
    }
    
    // ========== Step 4: 填充结果 ==========
    result.center = subpixelCenter;
    result.intensity = static_cast<float>(maxIntensity);
    result.radius = static_cast<float>(m_config.spotRadius);
    result.success = true;
    
    // ========== Step 5: 生成调试图像（可选） ==========
    if (generateDebugImage) {
        cv::Rect roi(
            roughCenter.x - m_config.spotRadius,
            roughCenter.y - m_config.spotRadius,
            2 * m_config.spotRadius,
            2 * m_config.spotRadius
        );
        roi &= cv::Rect(0, 0, image.cols, image.rows);
        
        result.debugImage = GenerateDebugImage(
            image, mask, roughCenter, subpixelCenter, roi);
    }
    
    qDebug() << "[LaserSpotDetector] Detected laser spot:"
             << "center=(" << subpixelCenter.x << "," << subpixelCenter.y << ")"
             << "intensity=" << maxIntensity;
    
    return result;
}

cv::Mat LaserSpotDetector::ColorFilter(const cv::Mat& image)
{
    // 转换到HSV色彩空间
    cv::Mat hsv;
    cv::cvtColor(image, hsv, cv::COLOR_BGR2HSV);
    
    // 红色在HSV中有两个范围：0-10 和 170-180
    cv::Mat mask1, mask2, mask;
    cv::inRange(hsv, m_config.hsvRedLower1, m_config.hsvRedUpper1, mask1);
    cv::inRange(hsv, m_config.hsvRedLower2, m_config.hsvRedUpper2, mask2);
    mask = mask1 | mask2;
    
    // 形态学处理（去噪）
    cv::Mat kernel = cv::getStructuringElement(
        cv::MORPH_ELLIPSE,
        cv::Size(m_config.morphKernelSize, m_config.morphKernelSize)
    );
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);
    
    return mask;
}

cv::Mat LaserSpotDetector::AdaptiveColorFilter(const cv::Mat& image)
{
    // 转换到HSV色彩空间
    cv::Mat hsv;
    cv::cvtColor(image, hsv, cv::COLOR_BGR2HSV);
    
    // 分离通道
    std::vector<cv::Mat> channels;
    cv::split(hsv, channels);
    
    // 计算V通道的统计信息
    cv::Scalar meanV, stddevV;
    cv::meanStdDev(channels[2], meanV, stddevV);
    
    // 根据整体亮度调整V下限
    int vLower = std::max(50, static_cast<int>(meanV[0] * 0.4));
    
    qDebug() << "[LaserSpotDetector] Adaptive thresholds:"
             << "meanV=" << meanV[0]
             << "stddevV=" << stddevV[0]
             << "vLower=" << vLower;
    
    // 使用自适应阈值
    cv::Scalar lower1(0, 50, vLower);
    cv::Scalar upper1(15, 255, 255);
    cv::Scalar lower2(165, 50, vLower);
    cv::Scalar upper2(180, 255, 255);
    
    cv::Mat mask1, mask2, mask;
    cv::inRange(hsv, lower1, upper1, mask1);
    cv::inRange(hsv, lower2, upper2, mask2);
    mask = mask1 | mask2;
    
    // 形态学处理（去噪）
    cv::Mat kernel = cv::getStructuringElement(
        cv::MORPH_ELLIPSE,
        cv::Size(m_config.morphKernelSize, m_config.morphKernelSize)
    );
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);
    
    return mask;
}

cv::Point LaserSpotDetector::FindBrightestPoint(const cv::Mat& image, 
                                                 const cv::Mat& mask, 
                                                 double& maxIntensity)
{
    // 提取红色通道
    std::vector<cv::Mat> channels;
    cv::split(image, channels);
    cv::Mat redChannel = channels[2];
    
    // 计算mask区域的背景亮度
    cv::Scalar meanBg = cv::mean(redChannel, mask);
    double backgroundIntensity = meanBg[0];
    
    // 在mask区域内找最亮点
    cv::Mat masked;
    redChannel.copyTo(masked, mask);
    
    double minVal;
    cv::Point minLoc, maxLoc;
    cv::minMaxLoc(masked, &minVal, &maxIntensity, &minLoc, &maxLoc);
    
    // 计算亮度对比度
    double brightnessDiff = maxIntensity - backgroundIntensity;
    
    qDebug() << "[LaserSpotDetector] Brightness analysis:"
             << "max=" << maxIntensity
             << "background=" << backgroundIntensity
             << "diff=" << brightnessDiff;
    
    // 检查相对亮度差(至少比背景亮30,降低要求以适应标定板)
    if (brightnessDiff < 30) {
        qDebug() << "[LaserSpotDetector] Insufficient brightness contrast";
        maxIntensity = 0;  // 标记为检测失败
    }
    
    return maxLoc;
}

cv::Point2f LaserSpotDetector::CalculateSubpixelCenter(const cv::Mat& image, 
                                                        const cv::Point& roughCenter, 
                                                        int radius)
{
    // 定义ROI
    cv::Rect roi(
        roughCenter.x - radius,
        roughCenter.y - radius,
        2 * radius,
        2 * radius
    );
    
    // 边界检查
    roi &= cv::Rect(0, 0, image.cols, image.rows);
    
    if (roi.width < 5 || roi.height < 5) {
        qDebug() << "[LaserSpotDetector] ROI too small:" 
                 << "width=" << roi.width 
                 << "height=" << roi.height;
        return cv::Point2f(-1, -1);
    }
    
    // 提取ROI
    cv::Mat spotRegion = image(roi);
    
    // 使用半高阈值提取高亮区域(只计算最亮的像素)
    double minVal, maxVal;
    cv::minMaxLoc(spotRegion, &minVal, &maxVal);
    double threshold = maxVal * 0.5;  // 半高阈值
    
    qDebug() << "[LaserSpotDetector] Subpixel calculation:"
             << "maxVal=" << maxVal
             << "threshold=" << threshold;
    
    // 阈值化
    cv::Mat thresholded;
    cv::threshold(spotRegion, thresholded, threshold, 255, cv::THRESH_BINARY);
    
    // 在阈值化后的区域计算质心
    cv::Moments m = cv::moments(thresholded, false);
    
    if (m.m00 < 1e-6) {
        qDebug() << "[LaserSpotDetector] Moment m00 too small after thresholding:" << m.m00;
        // 回退到原始方法
        m = cv::moments(spotRegion, false);
        if (m.m00 < 1e-6) {
            return cv::Point2f(-1, -1);
        }
    }
    
    cv::Point2f center(
        roi.x + static_cast<float>(m.m10 / m.m00),
        roi.y + static_cast<float>(m.m01 / m.m00)
    );
    
    qDebug() << "[LaserSpotDetector] Subpixel center calculated:"
             << "(" << center.x << "," << center.y << ")";
    
    return center;
}

cv::Mat LaserSpotDetector::GenerateDebugImage(const cv::Mat& originalImage,
                                               const cv::Mat& mask,
                                               const cv::Point& roughCenter,
                                               const cv::Point2f& subpixelCenter,
                                               const cv::Rect& roi)
{
    cv::Mat debugImage;
    originalImage.copyTo(debugImage);
    
    // 1. 绘制mask区域（半透明绿色）
    cv::Mat maskColor;
    cv::cvtColor(mask, maskColor, cv::COLOR_GRAY2BGR);
    cv::addWeighted(debugImage, 0.7, maskColor, 0.3, 0, debugImage);
    
    // 2. 绘制ROI（蓝色矩形）
    cv::rectangle(debugImage, roi, cv::Scalar(255, 0, 0), 2);
    
    // 3. 绘制粗略中心（黄色圆圈）
    cv::circle(debugImage, roughCenter, 5, cv::Scalar(0, 255, 255), 2);
    
    // 4. 绘制亚像素中心（红色十字）
    cv::drawMarker(debugImage, subpixelCenter, cv::Scalar(0, 0, 255),
                   cv::MARKER_CROSS, 20, 2);
    
    // 5. 绘制文字标注
    cv::putText(debugImage,
                cv::format("Laser (%.2f, %.2f)", subpixelCenter.x, subpixelCenter.y),
                cv::Point(static_cast<int>(subpixelCenter.x) + 15, 
                         static_cast<int>(subpixelCenter.y) - 15),
                cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 255, 0), 2);
    
    return debugImage;
}

bool LaserSpotDetector::VerifySpotShape(const cv::Mat& mask, 
                                         const cv::Point& center, 
                                         int radius)
{
    // 提取光斑区域
    cv::Rect roi(center.x - radius*2, center.y - radius*2, 
                 radius*4, radius*4);
    roi &= cv::Rect(0, 0, mask.cols, mask.rows);
    
    if (roi.width < 10 || roi.height < 10) {
        qDebug() << "[LaserSpotDetector] ROI too small for shape verification";
        return true;  // 无法验证,假设通过
    }
    
    cv::Mat spotMask = mask(roi).clone();
    
    // 查找轮廓
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(spotMask, contours, cv::RETR_EXTERNAL, 
                     cv::CHAIN_APPROX_SIMPLE);
    
    if (contours.empty()) {
        qDebug() << "[LaserSpotDetector] No contours found in mask";
        return false;
    }
    
    // 找到最大轮廓
    auto maxContour = *std::max_element(contours.begin(), contours.end(),
        [](const auto& a, const auto& b) {
            return cv::contourArea(a) < cv::contourArea(b);
        });
    
    // 计算圆形度: 4π*面积 / 周长²
    double area = cv::contourArea(maxContour);
    double perimeter = cv::arcLength(maxContour, true);
    
    if (perimeter < 1e-6) {
        qDebug() << "[LaserSpotDetector] Invalid perimeter";
        return false;
    }
    
    double circularity = 4 * CV_PI * area / (perimeter * perimeter);
    
    qDebug() << "[LaserSpotDetector] Shape verification:"
             << "area=" << area
             << "perimeter=" << perimeter
             << "circularity=" << circularity;
    
    // 圆形度应该接近1.0,阈值0.4非常宽松(适应标定板表面)
    return circularity > 0.4;
}

bool LaserSpotDetector::VerifySpotSize(const cv::Mat& mask, 
                                        const cv::Point& center, 
                                        int expectedRadius, 
                                        float tolerance)
{
    // 提取光斑区域
    cv::Rect roi(center.x - expectedRadius*2, center.y - expectedRadius*2,
                 expectedRadius*4, expectedRadius*4);
    roi &= cv::Rect(0, 0, mask.cols, mask.rows);
    
    if (roi.width < 5 || roi.height < 5) {
        qDebug() << "[LaserSpotDetector] ROI too small for size verification";
        return true;  // 无法验证,假设通过
    }
    
    // 统计mask中的白色像素数
    int whitePixels = cv::countNonZero(mask(roi));
    int expectedArea = static_cast<int>(CV_PI * expectedRadius * expectedRadius);
    
    qDebug() << "[LaserSpotDetector] Size verification:"
             << "whitePixels=" << whitePixels
             << "expectedArea=" << expectedArea
             << "ratio=" << (static_cast<float>(whitePixels) / expectedArea);
    
    // 检查面积是否在合理范围内
    // 允许0.1倍到10倍的范围(非常宽松,适应标定板表面)
    return (whitePixels > expectedArea * 0.1) &&
           (whitePixels < expectedArea * 10);
}

std::vector<LaserCandidate> LaserSpotDetector::FindMultipleCandidates(
    const cv::Mat& image, 
    const cv::Mat& mask)
{
    std::vector<LaserCandidate> candidates;
    
    // 提取红色通道
    std::vector<cv::Mat> channels;
    cv::split(image, channels);
    cv::Mat redChannel = channels[2];
    
    // 在mask中查找所有连通区域
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask.clone(), contours, cv::RETR_EXTERNAL, 
                     cv::CHAIN_APPROX_SIMPLE);
    
    qDebug() << "[LaserSpotDetector] Found" << contours.size() << "contours";
    
    for (size_t i = 0; i < contours.size(); ++i) {
        const auto& contour = contours[i];
        
        // 计算区域属性
        cv::Moments m = cv::moments(contour);
        if (m.m00 < 10) continue;  // 太小的区域忽略
        
        cv::Point2f center(m.m10/m.m00, m.m01/m.m00);
        
        // 计算该区域的平均亮度
        cv::Mat regionMask = cv::Mat::zeros(image.size(), CV_8U);
        cv::drawContours(regionMask, std::vector<std::vector<cv::Point>>{contour}, 
                        0, 255, -1);
        cv::Scalar meanIntensity = cv::mean(redChannel, regionMask);
        
        // 计算圆形度
        double area = cv::contourArea(contour);
        double perimeter = cv::arcLength(contour, true);
        double circularity = 0;
        if (perimeter > 1e-6) {
            circularity = 4 * CV_PI * area / (perimeter * perimeter);
        }
        
        // 创建候选点
        LaserCandidate candidate;
        candidate.center = center;
        candidate.intensity = meanIntensity[0];
        candidate.circularity = circularity;
        candidate.area = area;
        // 综合得分: 亮度权重0.7, 圆形度权重0.3
        candidate.score = candidate.intensity * 0.7 + circularity * 100 * 0.3;
        
        candidates.push_back(candidate);
        
        qDebug() << "[LaserSpotDetector] Candidate" << i << ":"
                 << "center=(" << center.x << "," << center.y << ")"
                 << "intensity=" << candidate.intensity
                 << "circularity=" << circularity
                 << "score=" << candidate.score;
    }
    
    // 按得分排序
    std::sort(candidates.begin(), candidates.end(),
              [](const auto& a, const auto& b) { return a.score > b.score; });
    
    return candidates;
}

} // namespace Detection

