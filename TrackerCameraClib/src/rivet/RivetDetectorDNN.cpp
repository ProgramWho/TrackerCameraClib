#include "../../include/rivet/RivetDetectorDNN.h"
#include "../../include/common/FileLogger.h"
#include <algorithm>

namespace Rivet {

RivetDetectorDNN::RivetDetectorDNN()
    : m_isLoaded(false)
{
}

RivetDetectorDNN::~RivetDetectorDNN()
{
}

bool RivetDetectorDNN::LoadModel(const std::string& modelPath)
{
    Common::FileLogger::Instance().Info("RivetDetectorDNN", 
        QString("开始加载 ONNX 模型: %1").arg(QString::fromStdString(modelPath)));
    
    try {
        m_net = cv::dnn::readNetFromONNX(modelPath);
        
        // 设置后端和目标设备
        m_net.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
        m_net.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
        
        m_isLoaded = true;
        
        Common::FileLogger::Instance().Info("RivetDetectorDNN", 
            "ONNX 模型加载成功");
        Common::FileLogger::Instance().Debug("RivetDetectorDNN", 
            QString("后端: DNN_BACKEND_OPENCV, 目标设备: DNN_TARGET_CPU"));
        
        return true;
    }
    catch (const cv::Exception& e) {
        m_isLoaded = false;
        
        Common::FileLogger::Instance().Error("RivetDetectorDNN", 
            QString("ONNX 模型加载失败: %1").arg(e.what()));
        Common::FileLogger::Instance().Error("RivetDetectorDNN", 
            QString("错误代码: %1, 文件: %2, 行: %3")
            .arg(e.code).arg(e.file.c_str()).arg(e.line));
        
        return false;
    }
    catch (const std::exception& e) {
        m_isLoaded = false;
        
        Common::FileLogger::Instance().Error("RivetDetectorDNN", 
            QString("加载模型时发生标准异常: %1").arg(e.what()));
        
        return false;
    }
    catch (...) {
        m_isLoaded = false;
        
        Common::FileLogger::Instance().Error("RivetDetectorDNN", 
            "加载模型时发生未知异常");
        
        return false;
    }
}

cv::Mat RivetDetectorDNN::Preprocess(const cv::Mat& image)
{
    // 使用 blobFromImage 进行预处理
    // scalefactor=1.0/255.0: 归一化到 [0, 1]
    // size: 调整到模型输入尺寸
    // mean: 不减均值
    // swapRB=true: BGR 转 RGB
    cv::Mat blob = cv::dnn::blobFromImage(
        image,
        1.0 / 255.0,
        cv::Size(INPUT_WIDTH, INPUT_HEIGHT),
        cv::Scalar(0, 0, 0),
        true,  // swapRB
        false  // crop
    );
    
    return blob;
}

std::vector<RivetDetectorDNN::Detection> RivetDetectorDNN::Postprocess(
    const cv::Mat& output,
    const cv::Size& originalSize)
{
    std::vector<Detection> detections;
    
    Common::FileLogger::Instance().Debug("RivetDetectorDNN", 
        QString("[后处理] 输出维度: %1, 类型: %2").arg(output.dims).arg(output.type()));
    
    // 输出格式：[1, 7, num_boxes]
    // 7维：[x_center, y_center, width, height, 红圈_conf, 铆钉_conf, 激光_conf]
    if (output.dims != 3) {
        Common::FileLogger::Instance().Error("RivetDetectorDNN", 
            QString("[后处理] 输出维度错误: 期望3维，实际%1维").arg(output.dims));
        return detections;
    }
    
    int featureDim = output.size[1];  // 应该是 7
    int numBoxes = output.size[2];
    
    if (featureDim != 7) {
        Common::FileLogger::Instance().Warning("RivetDetectorDNN", 
            QString("[后处理] 特征维度异常: 期望7维，实际%1维").arg(featureDim));
    }
    
    // 转置为 [num_boxes, feature_dim]
    cv::Mat data = output.reshape(1, {featureDim, numBoxes});
    cv::transpose(data, data);
    
    // 缩放因子（从模型输入尺寸到原图尺寸）
    float scaleX = static_cast<float>(originalSize.width) / INPUT_WIDTH;
    float scaleY = static_cast<float>(originalSize.height) / INPUT_HEIGHT;
    
    // 解析每个检测结果
    int validCount = 0;
    
    for (int i = 0; i < numBoxes; ++i) {
        float* rowData = data.ptr<float>(i);
        
        // 格式：[x_center, y_center, width, height, 红圈_conf, 铆钉_conf, 激光_conf]
        // class1 = 红圈, class2 = 铆钉, class3 = 激光点
        float xCenter = rowData[0];
        float yCenter = rowData[1];
        float width = rowData[2];
        float height = rowData[3];
        
        // 对于铆钉检测，使用 dim[5]（铆钉置信度）
        float rivetConf = rowData[5];
        float confidence = rivetConf;
        
        // 过滤低置信度
        if (confidence < CONF_THRESHOLD) {
            continue;
        }
        
        validCount++;
        
        // YOLOv8 坐标转换：
        // 1. 坐标相对于输入尺寸归一化（除以 INPUT_WIDTH/HEIGHT）
        // 2. 转换为原图坐标
        float xCenterNorm = xCenter / INPUT_WIDTH;   // 归一化到 0-1
        float yCenterNorm = yCenter / INPUT_HEIGHT;  // 归一化到 0-1
        float widthNorm = width / INPUT_WIDTH;       // 归一化到 0-1
        float heightNorm = height / INPUT_HEIGHT;    // 归一化到 0-1
        
        // 转换为原图坐标
        float x = (xCenterNorm - widthNorm / 2.0f) * originalSize.width;
        float y = (yCenterNorm - heightNorm / 2.0f) * originalSize.height;
        float w = widthNorm * originalSize.width;
        float h = heightNorm * originalSize.height;
        
        // 确保边界框在图像范围内
        x = std::max(0.0f, x);
        y = std::max(0.0f, y);
        w = std::min(w, static_cast<float>(originalSize.width) - x);
        h = std::min(h, static_cast<float>(originalSize.height) - y);
        
        if (w > 0 && h > 0) {
            cv::Rect bbox(static_cast<int>(x), static_cast<int>(y),
                          static_cast<int>(w), static_cast<int>(h));
            detections.push_back(Detection(bbox, confidence));
        }
    }
    
    // 按置信度降序排序
    std::sort(detections.begin(), detections.end(),
        [](const Detection& a, const Detection& b) {
            return a.confidence > b.confidence;
        });
    
    return detections;
}

std::vector<RivetDetectorDNN::Detection> RivetDetectorDNN::FilterByROI(
    const std::vector<Detection>& detections,
    const cv::Rect& roi)
{
    std::vector<Detection> filtered;
    
    for (const auto& det : detections) {
        // 计算边界框中心点
        cv::Point2f center(
            det.bbox.x + det.bbox.width / 2.0f,
            det.bbox.y + det.bbox.height / 2.0f
        );
        
        // 检查中心点是否在 ROI 内
        if (roi.contains(center)) {
            filtered.push_back(det);
        }
    }
    
    return filtered;
}

RivetResult RivetDetectorDNN::DetectInROI(
    const cv::Mat& image,
    const cv::Rect& roi)
{
    RivetResult result;
    
    Common::FileLogger::Instance().Debug("RivetDetectorDNN", 
        "[深度学习方法] ========== 开始检测铆钉 ==========");
    
    // 检查模型加载状态
    if (!m_isLoaded) {
        Common::FileLogger::Instance().Error("RivetDetectorDNN", 
            "[深度学习方法] 模型未加载 (m_isLoaded = false)");
        return result;
    }
    
    // 检查输入图像
    if (image.empty()) {
        Common::FileLogger::Instance().Error("RivetDetectorDNN", 
            "[深度学习方法] 输入图像为空");
        return result;
    }
    
    try {
        // 预处理
        cv::Mat blob = Preprocess(image);
        
        // 推理
        m_net.setInput(blob);
        cv::Mat output = m_net.forward();
        
        // 后处理
        std::vector<Detection> allDetections = Postprocess(output, image.size());
        
        if (allDetections.empty()) {
            return result;
        }
        
        // ROI 过滤
        std::vector<Detection> rivetInROI = FilterByROI(allDetections, roi);
        
        if (rivetInROI.empty()) {
            return result;
        }
        
        // 选择置信度最高的铆钉
        const auto& best = rivetInROI[0];  // 已按置信度降序排列
        
        // 转换为 RivetResult（边界框中心 → 圆心）
        result.center.x = best.bbox.x + best.bbox.width / 2.0f;
        result.center.y = best.bbox.y + best.bbox.height / 2.0f;
        result.radius = (best.bbox.width + best.bbox.height) / 4.0f;
        result.detected = true;
        
        // 构造椭圆信息（用于可视化）
        result.ellipse.center = result.center;
        result.ellipse.size = cv::Size2f(best.bbox.width, best.bbox.height);
        result.ellipse.angle = 0;
        
        return result;
    }
    catch (...) {
        return result;
    }
}

} // namespace Rivet
