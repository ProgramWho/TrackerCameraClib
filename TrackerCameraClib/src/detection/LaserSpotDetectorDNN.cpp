#include "detection/LaserSpotDetectorDNN.h"
#include "common/FileLogger.h"
#include <algorithm>
#include <QDebug>

namespace Detection {

LaserSpotDetectorDNN::LaserSpotDetectorDNN()
    : m_isLoaded(false)
{
    qDebug() << "[LaserSpotDetectorDNN] Detector created";
}

LaserSpotDetectorDNN::~LaserSpotDetectorDNN()
{
    qDebug() << "[LaserSpotDetectorDNN] Detector destroyed";
}

bool LaserSpotDetectorDNN::LoadModel(const std::string& modelPath)
{
    Common::FileLogger::Instance().Info("LaserSpotDetectorDNN", 
        QString("开始加载 ONNX 模型: %1").arg(QString::fromStdString(modelPath)));
    
    try {
        m_net = cv::dnn::readNetFromONNX(modelPath);
        
        // 设置后端和目标设备
        m_net.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
        m_net.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
        
        m_isLoaded = true;
        
        Common::FileLogger::Instance().Info("LaserSpotDetectorDNN", 
            "ONNX 模型加载成功");
        Common::FileLogger::Instance().Debug("LaserSpotDetectorDNN", 
            QString("后端: DNN_BACKEND_OPENCV, 目标设备: DNN_TARGET_CPU"));
        
        return true;
    }
    catch (const cv::Exception& e) {
        m_isLoaded = false;
        
        Common::FileLogger::Instance().Error("LaserSpotDetectorDNN", 
            QString("ONNX 模型加载失败: %1").arg(e.what()));
        Common::FileLogger::Instance().Error("LaserSpotDetectorDNN", 
            QString("错误代码: %1, 文件: %2, 行: %3")
            .arg(e.code).arg(e.file.c_str()).arg(e.line));
        
        return false;
    }
    catch (const std::exception& e) {
        m_isLoaded = false;
        
        Common::FileLogger::Instance().Error("LaserSpotDetectorDNN", 
            QString("加载模型时发生标准异常: %1").arg(e.what()));
        
        return false;
    }
    catch (...) {
        m_isLoaded = false;
        
        Common::FileLogger::Instance().Error("LaserSpotDetectorDNN", 
            "加载模型时发生未知异常");
        
        return false;
    }
}

cv::Mat LaserSpotDetectorDNN::Preprocess(const cv::Mat& image)
{
    // YOLOv8 标准预处理
    cv::Mat blob = cv::dnn::blobFromImage(
        image,
        1.0 / 255.0,                          // 归一化到 [0, 1]
        cv::Size(INPUT_WIDTH, INPUT_HEIGHT),  // 缩放到 2048x2048
        cv::Scalar(0, 0, 0),                  // 无均值减法
        true,                                  // swapRB (BGR -> RGB)
        false                                  // crop
    );
    return blob;
}

std::vector<cv::Rect2f> LaserSpotDetectorDNN::Postprocess(
    const cv::Mat& output,
    const cv::Size& originalSize,
    std::vector<float>& confidences)
{
    std::vector<cv::Rect2f> bboxes;
    confidences.clear();
    
    // 获取输出维度
    std::vector<int> outShape;
    for (int i = 0; i < output.dims; ++i) {
        outShape.push_back(output.size[i]);
    }
    
    // 记录输出形状（Debug级别）
    Common::FileLogger::Instance().Debug("LaserSpotDetectorDNN", 
        QString("[Postprocess] 输出维度数: %1").arg(outShape.size()));
    for (size_t i = 0; i < outShape.size(); ++i) {
        Common::FileLogger::Instance().Debug("LaserSpotDetectorDNN", 
            QString("[Postprocess] outShape[%1] = %2").arg(i).arg(outShape[i]));
    }
    
    // 验证输出格式：期望 [1, 6, num_boxes]
    if (outShape.size() != 3) {
        Common::FileLogger::Instance().Error("LaserSpotDetectorDNN", 
            QString("[Postprocess] 错误：输出维度数为 %1，期望 3").arg(outShape.size()));
        return bboxes;
    }
    
    if (outShape[0] != 1) {
        Common::FileLogger::Instance().Error("LaserSpotDetectorDNN", 
            QString("[Postprocess] 错误：batch size 为 %1，期望 1").arg(outShape[0]));
        return bboxes;
    }
    
    if (outShape[1] < 5) {
        Common::FileLogger::Instance().Error("LaserSpotDetectorDNN", 
            QString("[Postprocess] 错误：特征数为 %1，期望 >= 5").arg(outShape[1]));
        return bboxes;
    }
    
    // 解析格式：[1, feature_dim, num_boxes]
    int featureDim = outShape[1];
    int numBoxes = outShape[2];
    
    Common::FileLogger::Instance().Debug("LaserSpotDetectorDNN", 
        QString("[Postprocess] 检测到格式: [1, %1, %2]").arg(featureDim).arg(numBoxes));
    
    // 识别模型类型
    if (featureDim == 5) {
        Common::FileLogger::Instance().Info("LaserSpotDetectorDNN", 
            "[Postprocess] 模型类型: 5维格式 (无类别置信度，使用 objectness)");
    } else if (featureDim == 6) {
        Common::FileLogger::Instance().Info("LaserSpotDetectorDNN", 
            "[Postprocess] 模型类型: 6维格式 (单类别)");
    } else if (featureDim >= 7) {
        Common::FileLogger::Instance().Info("LaserSpotDetectorDNN", 
            "[Postprocess] 模型类型: 7维格式 (双类别，使用 class1=激光点)");
    }
    
    // 转置为 [num_boxes, feature_dim]
    cv::Mat data = output.reshape(1, {featureDim, numBoxes});
    cv::transpose(data, data);
    
    Common::FileLogger::Instance().Debug("LaserSpotDetectorDNN", 
        QString("[Postprocess] 转置后形状: [%1, %2]").arg(data.rows).arg(data.cols));
    Common::FileLogger::Instance().Debug("LaserSpotDetectorDNN", 
        QString("[Postprocess] 开始解析 %1 个候选框").arg(numBoxes));
    
    // 缩放因子（从模型输入尺寸到原图尺寸）
    float scaleX = static_cast<float>(originalSize.width) / INPUT_WIDTH;
    float scaleY = static_cast<float>(originalSize.height) / INPUT_HEIGHT;
    
    Common::FileLogger::Instance().Debug("LaserSpotDetectorDNN", 
        QString("[Postprocess] 缩放因子: scaleX=%1, scaleY=%2").arg(scaleX).arg(scaleY));
    
    // 解析每个检测结果
    int validCount = 0;
    
    for (int i = 0; i < numBoxes; ++i) {
        float* rowData = data.ptr<float>(i);
        
        // 格式：[x_center, y_center, width, height, objectness, class_confidence, ...]
        float xCenter = rowData[0];
        float yCenter = rowData[1];
        float width = rowData[2];
        float height = rowData[3];
        float objectness = rowData[4];
        
        // 根据特征维度选择置信度计算方式
        float confidence;
        if (data.cols == 5) {
            // 5维格式：[x, y, w, h, objectness]，直接使用 objectness
            confidence = objectness;
        } else if (data.cols == 6) {
            // 6维格式：单类别模型
            float classConf = rowData[5];
            confidence = objectness * classConf;
        } else if (data.cols >= 7) {
            // 7维格式：双类别模型，使用 class1=激光点
            float classConf = rowData[6];
            confidence = objectness * classConf;
        } else {
            // 默认：使用 objectness
            confidence = objectness;
        }
        
        // 过滤低置信度
        if (confidence < CONF_THRESHOLD) {
            continue;
        }
        
        validCount++;
        
        // 输出前5个有效检测的详细信息
        if (validCount <= 5) {
            if (data.cols == 5) {
                Common::FileLogger::Instance().Debug("LaserSpotDetectorDNN", 
                    QString("[Postprocess] 检测 #%1: bbox=(%2,%3,%4,%5), conf=%6 (obj=%7)")
                    .arg(validCount)
                    .arg(static_cast<int>(xCenter)).arg(static_cast<int>(yCenter))
                    .arg(static_cast<int>(width)).arg(static_cast<int>(height))
                    .arg(confidence, 0, 'f', 6)
                    .arg(objectness, 0, 'f', 6));
            } else if (data.cols == 6) {
                float classConf = rowData[5];
                Common::FileLogger::Instance().Debug("LaserSpotDetectorDNN", 
                    QString("[Postprocess] 检测 #%1: bbox=(%2,%3,%4,%5), conf=%6 (obj=%7, cls=%8)")
                    .arg(validCount)
                    .arg(static_cast<int>(xCenter)).arg(static_cast<int>(yCenter))
                    .arg(static_cast<int>(width)).arg(static_cast<int>(height))
                    .arg(confidence, 0, 'f', 6)
                    .arg(objectness, 0, 'f', 6)
                    .arg(classConf, 0, 'f', 6));
            } else {
                float class0Conf = rowData[5];
                float class1Conf = rowData[6];
                Common::FileLogger::Instance().Debug("LaserSpotDetectorDNN", 
                    QString("[Postprocess] 检测 #%1: bbox=(%2,%3,%4,%5), conf=%6 (obj=%7, cls0=%8, cls1=%9)")
                    .arg(validCount)
                    .arg(static_cast<int>(xCenter)).arg(static_cast<int>(yCenter))
                    .arg(static_cast<int>(width)).arg(static_cast<int>(height))
                    .arg(confidence, 0, 'f', 6)
                    .arg(objectness, 0, 'f', 6)
                    .arg(class0Conf, 0, 'f', 6)
                    .arg(class1Conf, 0, 'f', 6));
            }
        }
        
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
            // 保留3位小数精度
            float x_rounded = std::round(x * 1000.0f) / 1000.0f;
            float y_rounded = std::round(y * 1000.0f) / 1000.0f;
            float w_rounded = std::round(w * 1000.0f) / 1000.0f;
            float h_rounded = std::round(h * 1000.0f) / 1000.0f;
            
            cv::Rect2f bbox(x_rounded, y_rounded, w_rounded, h_rounded);
            bboxes.push_back(bbox);
            confidences.push_back(confidence);
        }
    }
    
    Common::FileLogger::Instance().Debug("LaserSpotDetectorDNN", 
        QString("[Postprocess] 过滤后有效检测数: %1 / %2 (阈值: %3)")
        .arg(validCount).arg(numBoxes).arg(CONF_THRESHOLD));
    
    return bboxes;
}

LaserSpotResult LaserSpotDetectorDNN::Detect(const cv::Mat& image, bool generateDebugImage)
{
    LaserSpotResult result;
    
    Common::FileLogger::Instance().Debug("LaserSpotDetectorDNN", 
        "========== Detect() 被调用 ==========");
    
    // 检查模型加载状态
    if (!m_isLoaded) {
        Common::FileLogger::Instance().Error("LaserSpotDetectorDNN", 
            "模型未加载 (m_isLoaded = false)");
        result.errorMessage = "模型未加载";
        return result;
    }
    
    // 检查输入图像
    if (image.empty()) {
        Common::FileLogger::Instance().Error("LaserSpotDetectorDNN", 
            "输入图像为空");
        result.errorMessage = "输入图像为空";
        return result;
    }
    
    Common::FileLogger::Instance().Debug("LaserSpotDetectorDNN", 
        QString("输入图像: 尺寸=%1x%2, 类型=%3, 通道数=%4")
        .arg(image.cols).arg(image.rows).arg(image.type()).arg(image.channels()));
    
    try {
        // 1. 预处理
        Common::FileLogger::Instance().Debug("LaserSpotDetectorDNN", 
            "开始预处理图像...");
        
        cv::Mat blob = Preprocess(image);
        
        Common::FileLogger::Instance().Debug("LaserSpotDetectorDNN", 
            QString("预处理完成: blob 维度=%1, 类型=%2")
            .arg(blob.dims).arg(blob.type()));
        
        if (blob.dims >= 2) {
            QString shapeStr;
            for (int i = 0; i < blob.dims; ++i) {
                shapeStr += QString::number(blob.size[i]);
                if (i < blob.dims - 1) shapeStr += "x";
            }
            Common::FileLogger::Instance().Debug("LaserSpotDetectorDNN", 
                QString("blob 形状: [%1]").arg(shapeStr));
        }
        
        // 2. 推理
        Common::FileLogger::Instance().Debug("LaserSpotDetectorDNN", 
            "开始推理 (m_net.forward())...");
        
        m_net.setInput(blob);
        cv::Mat output = m_net.forward();
        
        Common::FileLogger::Instance().Debug("LaserSpotDetectorDNN", 
            QString("推理完成: output 维度=%1, 类型=%2")
            .arg(output.dims).arg(output.type()));
        
        if (output.dims >= 2) {
            QString shapeStr;
            for (int i = 0; i < output.dims; ++i) {
                shapeStr += QString::number(output.size[i]);
                if (i < output.dims - 1) shapeStr += "x";
            }
            Common::FileLogger::Instance().Debug("LaserSpotDetectorDNN", 
                QString("output 形状: [%1]").arg(shapeStr));
        }
        
        // 3. 后处理
        Common::FileLogger::Instance().Debug("LaserSpotDetectorDNN", 
            "开始后处理...");
        
        std::vector<float> confidences;
        std::vector<cv::Rect2f> bboxes = Postprocess(output, image.size(), confidences);
        
        if (bboxes.empty()) {
            Common::FileLogger::Instance().Debug("LaserSpotDetectorDNN", 
                "未检测到激光点（无有效候选框）");
            result.errorMessage = "未检测到激光点";
            return result;
        }
        
        Common::FileLogger::Instance().Debug("LaserSpotDetectorDNN", 
            QString("后处理完成: 检测到 %1 个激光点候选").arg(bboxes.size()));
        
        // 4. 按置信度排序，选择最佳结果
        int bestIdx = 0;
        float bestConf = confidences[0];
        for (size_t i = 1; i < confidences.size(); ++i) {
            if (confidences[i] > bestConf) {
                bestConf = confidences[i];
                bestIdx = i;
            }
        }
        
        cv::Rect2f bestBBox = bboxes[bestIdx];
        
        // 5. 计算激光中心（bbox中心点，保留3位小数）
        float centerX = bestBBox.x + bestBBox.width / 2.0f;
        float centerY = bestBBox.y + bestBBox.height / 2.0f;
        result.center.x = std::round(centerX * 1000.0f) / 1000.0f;
        result.center.y = std::round(centerY * 1000.0f) / 1000.0f;
        result.intensity = bestConf * 255.0;  // 转换为亮度值
        result.radius = std::sqrt(bestBBox.width * bestBBox.height) / 2.0f;  // 估算半径
        result.success = true;
        
        Common::FileLogger::Instance().Debug("LaserSpotDetectorDNN", 
            QString("最佳检测结果: bbox=(%1,%2,%3,%4), confidence=%5, center=(%6,%7)")
            .arg(bestBBox.x, 0, 'f', 3).arg(bestBBox.y, 0, 'f', 3)
            .arg(bestBBox.width, 0, 'f', 3).arg(bestBBox.height, 0, 'f', 3)
            .arg(bestConf, 0, 'f', 6).arg(result.center.x, 0, 'f', 3).arg(result.center.y, 0, 'f', 3));
        
        Common::FileLogger::Instance().Debug("LaserSpotDetectorDNN", 
            "========== Detect() 完成 ==========");
    }
    catch (const cv::Exception& e) {
        // 推理失败
        result.success = false;
        result.errorMessage = QString("OpenCV异常: %1").arg(e.what()).toStdString();
        
        Common::FileLogger::Instance().Error("LaserSpotDetectorDNN", 
            QString("推理过程中发生 OpenCV 异常: %1").arg(e.what()));
        Common::FileLogger::Instance().Error("LaserSpotDetectorDNN", 
            QString("异常详情: 错误代码=%1, 文件=%2, 行=%3")
            .arg(e.code).arg(e.file.c_str()).arg(e.line));
        Common::FileLogger::Instance().Error("LaserSpotDetectorDNN", 
            QString("异常函数: %1").arg(e.func.c_str()));
    }
    catch (const std::exception& e) {
        result.success = false;
        result.errorMessage = QString("标准异常: %1").arg(e.what()).toStdString();
        
        Common::FileLogger::Instance().Error("LaserSpotDetectorDNN", 
            QString("推理过程中发生标准异常: %1").arg(e.what()));
    }
    catch (...) {
        result.success = false;
        result.errorMessage = "未知异常";
        
        Common::FileLogger::Instance().Error("LaserSpotDetectorDNN", 
            "推理过程中发生未知异常");
    }
    
    return result;
}

} // namespace Detection

