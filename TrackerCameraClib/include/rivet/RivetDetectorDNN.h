#ifndef RIVET_DETECTOR_DNN_H
#define RIVET_DETECTOR_DNN_H

#include <opencv2/opencv.hpp>
#include <opencv2/dnn.hpp>
#include <vector>
#include <string>
#include "rivet/IRivetDetector.h"

namespace Rivet {

/**
 * @brief 铆钉检测器（基于 YOLOv8 ONNX 模型）
 */
class RivetDetectorDNN : public IRivetDetector {
public:
    RivetDetectorDNN();
    ~RivetDetectorDNN() override;
    
    /**
     * @brief 加载 ONNX 模型
     * @param modelPath 模型文件绝对路径
     * @return 是否成功
     */
    bool LoadModel(const std::string& modelPath);
    
    /**
     * @brief 在 ROI 内检测铆钉
     * @param image 原图（BGR 格式）
     * @param roi 红圈边界框（相对于原图）
     * @return 检测结果
     */
    RivetResult DetectInROI(const cv::Mat& image, const cv::Rect& roi) override;
    
    /**
     * @brief 检查模型是否已加载
     */
    bool IsLoaded() const override { return m_isLoaded; }
    
private:
    /**
     * @brief 检测结果（内部使用）
     */
    struct Detection {
        cv::Rect bbox;
        float confidence;
        
        Detection(const cv::Rect& b, float c) : bbox(b), confidence(c) {}
    };
    
    cv::dnn::Net m_net;              // OpenCV DNN 网络
    bool m_isLoaded;                 // 是否已加载模型
    
    // YOLOv8 参数
    static constexpr int INPUT_WIDTH = 2048;         // 输入图像宽度
    static constexpr int INPUT_HEIGHT = 2048;        // 输入图像高度
    static constexpr float CONF_THRESHOLD = 0.3f;    // 铆钉置信度阈值
    static constexpr float NMS_THRESHOLD = 0.4f;     // NMS 阈值（未使用）
    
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
     * @return 检测结果列表（按置信度降序排列）
     */
    std::vector<Detection> Postprocess(
        const cv::Mat& output,
        const cv::Size& originalSize
    );
    
    /**
     * @brief 根据 ROI 过滤检测结果
     * @param detections 所有检测结果
     * @param roi 红圈边界框
     * @return ROI 内的检测结果
     */
    std::vector<Detection> FilterByROI(
        const std::vector<Detection>& detections,
        const cv::Rect& roi
    );
};

} // namespace Rivet

#endif // RIVET_DETECTOR_DNN_H
