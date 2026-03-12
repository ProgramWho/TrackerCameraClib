#ifndef LASER_SPOT_DETECTOR_DNN_H
#define LASER_SPOT_DETECTOR_DNN_H

#include <opencv2/opencv.hpp>
#include <opencv2/dnn.hpp>
#include <vector>
#include <string>
#include "detection/ILaserSpotDetector.h"

namespace Detection {

/**
 * @brief 激光点检测器（基于 YOLOv8 ONNX 模型）
 */
class LaserSpotDetectorDNN : public ILaserSpotDetector {
public:
    LaserSpotDetectorDNN();
    ~LaserSpotDetectorDNN() override;
    
    /**
     * @brief 加载 ONNX 模型
     * @param modelPath 模型文件绝对路径
     * @return 是否成功
     */
    bool LoadModel(const std::string& modelPath);
    
    /**
     * @brief 检测激光点
     * @param image 输入图像（BGR 格式）
     * @param generateDebugImage 是否生成调试图像（暂未实现）
     * @return 检测结果
     */
    LaserSpotResult Detect(const cv::Mat& image, bool generateDebugImage = false) override;
    
    /**
     * @brief 检查模型是否已加载
     */
    bool IsLoaded() const override { return m_isLoaded; }
    
private:
    cv::dnn::Net m_net;              // OpenCV DNN 网络
    bool m_isLoaded;                 // 是否已加载模型
    
    // YOLOv8 参数
    static constexpr int INPUT_WIDTH = 2048;         // 输入图像宽度
    static constexpr int INPUT_HEIGHT = 2048;        // 输入图像高度
    static constexpr float CONF_THRESHOLD = 0.001f;  // 置信度阈值（根据模型实际输出调整）
    static constexpr float NMS_THRESHOLD = 0.4f;     // NMS 阈值（定义但不使用）
    
    /**
     * @brief 预处理图像
     * @param image 输入图像
     * @return blob 数据
     */
    cv::Mat Preprocess(const cv::Mat& image);
    
    /**
     * @brief 后处理网络输出
     * @param output 网络输出
     * @param originalSize 原始图像尺寸
     * @param confidences 输出置信度列表
     * @return 边界框列表（浮点数精度，保留3位小数）
     */
    std::vector<cv::Rect2f> Postprocess(
        const cv::Mat& output,
        const cv::Size& originalSize,
        std::vector<float>& confidences
    );
};

} // namespace Detection

#endif // LASER_SPOT_DETECTOR_DNN_H

