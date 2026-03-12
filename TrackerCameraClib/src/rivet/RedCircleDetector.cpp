#include "../../include/rivet/RedCircleDetector.h"
#include "../../include/common/FileLogger.h"
#include <algorithm>

namespace Rivet {

RedCircleDetector::RedCircleDetector()
    : m_isLoaded(false)
{
}

RedCircleDetector::~RedCircleDetector()
{
}

bool RedCircleDetector::LoadModel(const std::string& modelPath)
{
    Common::FileLogger::Instance().Info("RedCircleDetector", 
        QString("开始加载 ONNX 模型: %1").arg(QString::fromStdString(modelPath)));
    
    try {
        m_net = cv::dnn::readNetFromONNX(modelPath);
        
        // 设置后端和目标设备
        m_net.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
        m_net.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
        
        m_isLoaded = true;
        
        Common::FileLogger::Instance().Info("RedCircleDetector", 
            "ONNX 模型加载成功");
        Common::FileLogger::Instance().Debug("RedCircleDetector", 
            QString("后端: DNN_BACKEND_OPENCV, 目标设备: DNN_TARGET_CPU"));
        
        return true;
    }
    catch (const cv::Exception& e) {
        m_isLoaded = false;
        
        Common::FileLogger::Instance().Error("RedCircleDetector", 
            QString("ONNX 模型加载失败: %1").arg(e.what()));
        Common::FileLogger::Instance().Error("RedCircleDetector", 
            QString("错误代码: %1, 文件: %2, 行: %3")
            .arg(e.code).arg(e.file.c_str()).arg(e.line));
        
        return false;
    }
    catch (const std::exception& e) {
        m_isLoaded = false;
        
        Common::FileLogger::Instance().Error("RedCircleDetector", 
            QString("加载模型时发生标准异常: %1").arg(e.what()));
        
        return false;
    }
    catch (...) {
        m_isLoaded = false;
        
        Common::FileLogger::Instance().Error("RedCircleDetector", 
            "加载模型时发生未知异常");
        
        return false;
    }
}

std::vector<RedCircleDetector::Detection> RedCircleDetector::Detect(const cv::Mat& image)
{
    std::vector<Detection> detections;
    
    Common::FileLogger::Instance().Debug("RedCircleDetector", 
        "========== Detect() 被调用 ==========");
    
    // 检查模型加载状态
    if (!m_isLoaded) {
        Common::FileLogger::Instance().Error("RedCircleDetector", 
            "模型未加载 (m_isLoaded = false)");
        return detections;
    }
    
    // 检查输入图像
    if (image.empty()) {
        Common::FileLogger::Instance().Error("RedCircleDetector", 
            "输入图像为空");
        return detections;
    }
    
    Common::FileLogger::Instance().Debug("RedCircleDetector", 
        QString("输入图像: 尺寸=%1x%2, 类型=%3, 通道数=%4")
        .arg(image.cols).arg(image.rows).arg(image.type()).arg(image.channels()));
    
    try {
        // 1. 预处理
        Common::FileLogger::Instance().Debug("RedCircleDetector", 
            "开始预处理图像...");
        
        cv::Mat blob = Preprocess(image);
        
        Common::FileLogger::Instance().Debug("RedCircleDetector", 
            QString("预处理完成: blob 维度=%1, 类型=%2")
            .arg(blob.dims).arg(blob.type()));
        
        if (blob.dims >= 2) {
            QString shapeStr;
            for (int i = 0; i < blob.dims; ++i) {
                shapeStr += QString::number(blob.size[i]);
                if (i < blob.dims - 1) shapeStr += "x";
            }
            Common::FileLogger::Instance().Debug("RedCircleDetector", 
                QString("blob 形状: [%1]").arg(shapeStr));
        }
        
        // 2. 推理
        Common::FileLogger::Instance().Debug("RedCircleDetector", 
            "开始推理 (m_net.forward())...");
        
        m_net.setInput(blob);
        cv::Mat output = m_net.forward();
        
        Common::FileLogger::Instance().Debug("RedCircleDetector", 
            QString("推理完成: output 维度=%1, 类型=%2")
            .arg(output.dims).arg(output.type()));
        
        if (output.dims >= 2) {
            QString shapeStr;
            for (int i = 0; i < output.dims; ++i) {
                shapeStr += QString::number(output.size[i]);
                if (i < output.dims - 1) shapeStr += "x";
            }
            Common::FileLogger::Instance().Debug("RedCircleDetector", 
                QString("output 形状: [%1]").arg(shapeStr));
        }
        
        // 3. 后处理
        Common::FileLogger::Instance().Debug("RedCircleDetector", 
            "开始后处理...");
        
        detections = Postprocess(output, image.size());
        
        Common::FileLogger::Instance().Debug("RedCircleDetector", 
            QString("后处理完成: 检测到 %1 个红圈").arg(detections.size()));
        
        // 4. 按置信度降序排列
        std::sort(detections.begin(), detections.end(),
                  [](const Detection& a, const Detection& b) {
                      return a.confidence > b.confidence;
                  });
        
        // 记录检测结果
        for (size_t i = 0; i < detections.size() && i < 3; ++i) {
            const auto& det = detections[i];
            Common::FileLogger::Instance().Debug("RedCircleDetector", 
                QString("  检测结果 #%1: bbox=(%2,%3,%4,%5), confidence=%6")
                .arg(i + 1)
                .arg(det.bbox.x).arg(det.bbox.y)
                .arg(det.bbox.width).arg(det.bbox.height)
                .arg(det.confidence, 0, 'f', 6));
        }
        
        Common::FileLogger::Instance().Debug("RedCircleDetector", 
            "========== Detect() 完成 ==========");
    }
    catch (const cv::Exception& e) {
        // 推理失败，返回空列表
        detections.clear();
        
        Common::FileLogger::Instance().Error("RedCircleDetector", 
            QString("推理过程中发生 OpenCV 异常: %1").arg(e.what()));
        Common::FileLogger::Instance().Error("RedCircleDetector", 
            QString("异常详情: 错误代码=%1, 文件=%2, 行=%3")
            .arg(e.code).arg(e.file.c_str()).arg(e.line));
        Common::FileLogger::Instance().Error("RedCircleDetector", 
            QString("异常函数: %1").arg(e.func.c_str()));
        Common::FileLogger::Instance().Error("RedCircleDetector", 
            QString("异常消息: %1").arg(e.err.c_str()));
    }
    catch (const std::exception& e) {
        detections.clear();
        
        Common::FileLogger::Instance().Error("RedCircleDetector", 
            QString("推理过程中发生标准异常: %1").arg(e.what()));
    }
    catch (...) {
        detections.clear();
        
        Common::FileLogger::Instance().Error("RedCircleDetector", 
            "推理过程中发生未知异常");
    }
    
    return detections;
}

cv::Mat RedCircleDetector::Preprocess(const cv::Mat& image)
{
    // YOLOv8 标准预处理
    cv::Mat blob = cv::dnn::blobFromImage(
        image,
        1.0 / 255.0,                          // 归一化到 [0, 1]
        cv::Size(INPUT_WIDTH, INPUT_HEIGHT),  // 缩放到 640x640
        cv::Scalar(0, 0, 0),                  // 无均值减法
        true,                                  // swapRB (BGR -> RGB)
        false                                  // crop
    );
    return blob;
}

std::vector<RedCircleDetector::Detection> RedCircleDetector::Postprocess(
    const cv::Mat& output,
    const cv::Size& originalSize)
{
    std::vector<Detection> detections;
    
    // 获取输出维度
    std::vector<int> outShape;
    for (int i = 0; i < output.dims; ++i) {
        outShape.push_back(output.size[i]);
    }
    
    // 记录输出形状（Debug级别）
    Common::FileLogger::Instance().Debug("RedCircleDetector", 
        QString("[Postprocess] 输出维度数: %1").arg(outShape.size()));
    for (size_t i = 0; i < outShape.size(); ++i) {
        Common::FileLogger::Instance().Debug("RedCircleDetector", 
            QString("[Postprocess] outShape[%1] = %2").arg(i).arg(outShape[i]));
    }
    
    // 验证输出格式：期望 [1, 6, num_boxes]
    if (outShape.size() != 3) {
        Common::FileLogger::Instance().Error("RedCircleDetector", 
            QString("[Postprocess] 错误：输出维度数为 %1，期望 3").arg(outShape.size()));
        return detections;
    }
    
    if (outShape[0] != 1) {
        Common::FileLogger::Instance().Error("RedCircleDetector", 
            QString("[Postprocess] 错误：batch size 为 %1，期望 1").arg(outShape[0]));
        return detections;
    }
    
    // 记录实际特征维度（支持多类别模型分析）
    if (outShape[1] < 5) {
        Common::FileLogger::Instance().Error("RedCircleDetector", 
            QString("[Postprocess] 错误：特征数为 %1，至少需要 5 维 (x,y,w,h,conf)").arg(outShape[1]));
        return detections;
    }
    
    if (outShape[1] != 6) {
        Common::FileLogger::Instance().Warning("RedCircleDetector", 
            QString("[Postprocess] 警告：特征数为 %1，不是标准的 6 维").arg(outShape[1]));
        Common::FileLogger::Instance().Warning("RedCircleDetector", 
            QString("[Postprocess] 将尝试解析多类别模型输出（维度=%1）").arg(outShape[1]));
    }
    
    // 解析格式：[1, feature_dim, num_boxes]
    int featureDim = outShape[1];
    int numBoxes = outShape[2];
    
    Common::FileLogger::Instance().Debug("RedCircleDetector", 
        QString("[Postprocess] 检测到格式: [1, %1, %2]").arg(featureDim).arg(numBoxes));
    
    // 转置为 [num_boxes, feature_dim]
    cv::Mat data = output.reshape(1, {featureDim, numBoxes});
    cv::transpose(data, data);
    
    Common::FileLogger::Instance().Debug("RedCircleDetector", 
        QString("[Postprocess] 转置后形状: [%1, %2]").arg(data.rows).arg(data.cols));
    Common::FileLogger::Instance().Debug("RedCircleDetector", 
        QString("[Postprocess] 开始解析 %1 个候选框").arg(numBoxes));
    
    // 缩放因子（从模型输入尺寸到原图尺寸）
    float scaleX = static_cast<float>(originalSize.width) / INPUT_WIDTH;
    float scaleY = static_cast<float>(originalSize.height) / INPUT_HEIGHT;
    
    Common::FileLogger::Instance().Debug("RedCircleDetector", 
        QString("[Postprocess] 缩放因子: scaleX=%1, scaleY=%2").arg(scaleX).arg(scaleY));
    
    // 解析每个检测结果
    int validCount = 0;
    
    for (int i = 0; i < numBoxes; ++i) {
        float* rowData = data.ptr<float>(i);
        
        // 格式：[x_center, y_center, width, height, class1_conf, class2_conf, class3_conf]
        // class1 = 红圈, class2 = 铆钉, class3 = 激光点
        float xCenter = rowData[0];
        float yCenter = rowData[1];
        float width = rowData[2];
        float height = rowData[3];
        
        // 对于红圈检测，直接使用 class1_conf (dim[4])
        float redCircleConf = rowData[4];
        float confidence = redCircleConf;
        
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
            
            // 记录前几个检测结果
            if (detections.size() <= 3) {
                Common::FileLogger::Instance().Debug("RedCircleDetector", 
                    QString("[Postprocess] 检测 #%1: bbox=(%2,%3,%4,%5), conf=%6")
                    .arg(detections.size())
                    .arg(bbox.x).arg(bbox.y).arg(bbox.width).arg(bbox.height)
                    .arg(confidence, 0, 'f', 6));
            }
        }
    }
    
    Common::FileLogger::Instance().Debug("RedCircleDetector", 
        QString("[Postprocess] 过滤后有效检测数: %1 / %2 (阈值: %3)")
        .arg(validCount).arg(numBoxes).arg(CONF_THRESHOLD));
    
    return detections;
}

RedCircleDetector::Detection RedCircleDetector::SelectBest(
    const std::vector<Detection>& detections)
{
    if (detections.empty()) {
        return Detection();  // 返回无效结果
    }
    return detections[0];  // 已按置信度降序排列
}

} // namespace Rivet

