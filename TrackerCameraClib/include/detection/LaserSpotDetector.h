#pragma once
#pragma execution_character_set("utf-8")

#include "common/DataTypes.h"
#include "detection/ILaserSpotDetector.h"
#include <opencv2/opencv.hpp>
#include <QDebug>

namespace Detection {

/**
 * @brief 激光候选点
 */
struct LaserCandidate {
    cv::Point2f center;              // 中心位置
    double intensity;                // 亮度
    double circularity;              // 圆形度（0-1）
    double area;                     // 面积（像素）
    double score;                    // 综合得分
    
    LaserCandidate()
        : center(0, 0)
        , intensity(0)
        , circularity(0)
        , area(0)
        , score(0)
    {}
};

/**
 * @brief 激光红点检测器（传统方法）
 * 
 * 使用HSV颜色过滤 + 亮度峰值 + 质心法实现亚像素精度检测
 */
class LaserSpotDetector : public ILaserSpotDetector
{
public:
    /**
     * @brief 检测器配置
     */
    struct Config {
        // HSV颜色阈值（红色在HSV中有两个范围）
        cv::Scalar hsvRedLower1;         // 第一个红色范围下界
        cv::Scalar hsvRedUpper1;         // 第一个红色范围上界
        cv::Scalar hsvRedLower2;         // 第二个红色范围下界
        cv::Scalar hsvRedUpper2;         // 第二个红色范围上界
        
        // 亮度阈值
        int minBrightness;               // 最小亮度（0-255）
        
        // 光斑参数
        int spotRadius;                  // 光斑半径（像素）
        
        // 形态学处理
        int morphKernelSize;             // 形态学核大小
        
        // 是否使用自适应HSV阈值
        bool useAdaptiveThreshold;
        
        // 是否使用多候选点机制
        bool useMultipleCandidates;
        
        // 默认配置
        Config()
            : hsvRedLower1(0, 30, 80)        // 进一步降低S和V下限(适应标定板)
            , hsvRedUpper1(15, 255, 255)     // 扩大H上限
            , hsvRedLower2(165, 30, 80)      // 进一步降低S和V下限
            , hsvRedUpper2(180, 255, 255)
            , minBrightness(120)              // 进一步降低亮度阈值
            , spotRadius(15)                  // 增大搜索半径
            , morphKernelSize(5)              // 增大形态学核
            , useAdaptiveThreshold(false)    // 默认关闭,可手动开启
            , useMultipleCandidates(false)   // 默认关闭
        {}
    };
    
    LaserSpotDetector();
    ~LaserSpotDetector() override;
    
    /**
     * @brief 设置配置
     */
    void SetConfig(const Config& config);
    
    /**
     * @brief 获取配置
     */
    Config GetConfig() const { return m_config; }
    
    /**
     * @brief 检测激光红点
     * @param image 输入图像（BGR格式）
     * @param generateDebugImage 是否生成调试图像
     * @return 检测结果
     */
    LaserSpotResult Detect(const cv::Mat& image, bool generateDebugImage = false) override;
    
    /**
     * @brief 检查检测器是否已加载（传统方法始终返回true）
     */
    bool IsLoaded() const override { return true; }
    
private:
    /**
     * @brief HSV颜色过滤（粗定位）
     * @param image 输入图像（BGR）
     * @return 二值mask
     */
    cv::Mat ColorFilter(const cv::Mat& image);
    
    /**
     * @brief 自适应HSV颜色过滤
     * @param image 输入图像（BGR）
     * @return 二值mask
     */
    cv::Mat AdaptiveColorFilter(const cv::Mat& image);
    
    /**
     * @brief 在mask区域内找最亮点（精定位）
     * @param image 输入图像（BGR）
     * @param mask 颜色过滤mask
     * @param maxIntensity 输出最大亮度
     * @return 最亮点位置
     */
    cv::Point FindBrightestPoint(const cv::Mat& image, const cv::Mat& mask, double& maxIntensity);
    
    /**
     * @brief 计算亚像素质心
     * @param image 输入图像（单通道）
     * @param roughCenter 粗略中心
     * @param radius 光斑半径
     * @return 亚像素中心
     */
    cv::Point2f CalculateSubpixelCenter(const cv::Mat& image, const cv::Point& roughCenter, int radius);
    
    /**
     * @brief 生成调试图像
     * @param originalImage 原始图像
     * @param mask 颜色过滤mask
     * @param roughCenter 粗略中心
     * @param subpixelCenter 亚像素中心
     * @param roi ROI区域
     * @return 调试图像
     */
    cv::Mat GenerateDebugImage(const cv::Mat& originalImage, 
                               const cv::Mat& mask,
                               const cv::Point& roughCenter,
                               const cv::Point2f& subpixelCenter,
                               const cv::Rect& roi);
    
    /**
     * @brief 验证光斑形状(圆形度)
     * @param mask 颜色过滤mask
     * @param center 中心点
     * @param radius 预期半径
     * @return 是否为圆形光斑
     */
    bool VerifySpotShape(const cv::Mat& mask, const cv::Point& center, int radius);
    
    /**
     * @brief 验证光斑尺寸
     * @param mask 颜色过滤mask
     * @param center 中心点
     * @param expectedRadius 预期半径
     * @param tolerance 容差比例
     * @return 尺寸是否合理
     */
    bool VerifySpotSize(const cv::Mat& mask, const cv::Point& center, 
                        int expectedRadius, float tolerance = 0.5);
    
    /**
     * @brief 查找多个激光点候选
     * @param image 输入图像（BGR）
     * @param mask 颜色过滤mask
     * @return 候选点列表(按得分排序)
     */
    std::vector<LaserCandidate> FindMultipleCandidates(const cv::Mat& image, 
                                                        const cv::Mat& mask);
    
private:
    Config m_config;
};

} // namespace Detection

