#ifndef RED_CIRCLE_DETECTOR_H
#define RED_CIRCLE_DETECTOR_H

#include <opencv2/opencv.hpp>
#include <opencv2/dnn.hpp>
#include <vector>
#include <string>

namespace Rivet {

/**
 * @brief 红圈检测器（基于 YOLOv8 ONNX 模型）
 */
class RedCircleDetector {
public:
    /**
     * @brief 检测结果结构
     */
    struct Detection {
        cv::Rect bbox;           // 边界框 (x, y, width, height)
        float confidence;        // 置信度 [0, 1]
        
        Detection() : bbox(), confidence(0.0f) {}
        Detection(const cv::Rect& b, float c) : bbox(b), confidence(c) {}
        
        bool isValid() const { return bbox.width > 0 && bbox.height > 0; }
    };
    
    RedCircleDetector();
    ~RedCircleDetector();
    
    /**
     * @brief 加载 ONNX 模型
     * @param modelPath 模型文件绝对路径
     * @return 是否成功
     */
    bool LoadModel(const std::string& modelPath);
    
    /**
     * @brief 检测红圈
     * @param image 输入图像（BGR 格式）
     * @return 检测结果列表（按置信度降序排列）
     */
    std::vector<Detection> Detect(const cv::Mat& image);
    
    /**
     * @brief 选择最佳红圈（置信度最高）
     * @param detections 检测结果列表
     * @return 最佳检测结果（如果列表为空则返回无效结果）
     */
    static Detection SelectBest(const std::vector<Detection>& detections);
    
    /**
     * @brief 检查模型是否已加载
     */
    bool IsLoaded() const { return m_isLoaded; }
    
private:
    cv::dnn::Net m_net;              // OpenCV DNN 网络
    bool m_isLoaded;                 // 是否已加载模型
    
    // YOLOv8 参数（针对您的模型配置）
    static constexpr int INPUT_WIDTH = 2048;         // 输入图像宽度
    static constexpr int INPUT_HEIGHT = 2048;        // 输入图像高度
    static constexpr float CONF_THRESHOLD = 0.3f;    // 置信度阈值（红圈类别置信度）
    static constexpr float NMS_THRESHOLD = 0.4f;     // NMS 阈值（未使用）
    
    // 预处理
    cv::Mat Preprocess(const cv::Mat& image);
    
    // 后处理
    std::vector<Detection> Postprocess(
        const cv::Mat& output,
        const cv::Size& originalSize
    );
};

} // namespace Rivet

#endif // RED_CIRCLE_DETECTOR_H

