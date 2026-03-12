#pragma once
#pragma execution_character_set("utf-8")

#include <opencv2/opencv.hpp>
#include <QString>
#include <QDateTime>
#include <vector>

namespace Experiment {

/**
 * @brief 激光点候选
 */
struct LaserCandidate {
    cv::Point2f center;        // 中心位置
    float intensity;           // 亮度
    float circularity;         // 圆形度
    float area;                // 面积
    float score;               // 综合得分
    
    LaserCandidate()
        : center(-1, -1)
        , intensity(0)
        , circularity(0)
        , area(0)
        , score(0)
    {}
};

/**
 * @brief 激光红点检测结果
 */
struct LaserSpotResult {
    cv::Point2f center;          // 光斑中心（亚像素）
    float intensity;             // 光斑强度
    float radius;                // 光斑半径（像素）
    bool detected;               // 是否检测到
    cv::Mat debugImage;          // 调试图像
    
    LaserSpotResult() 
        : center(-1, -1)
        , intensity(0)
        , radius(0)
        , detected(false) 
    {}
};

/**
 * @brief 平面标定点
 */
struct PlanePoint {
    cv::Point2f pixel;           // 像素坐标
    cv::Point3d point3D;         // 3D坐标（跟踪仪系）
    bool isValid;                // 是否有效
    
    PlanePoint()
        : pixel(-1, -1)
        , point3D(0, 0, 0)
        , isValid(false)
    {}
    
    PlanePoint(const cv::Point2f& p, const cv::Point3d& p3d)
        : pixel(p)
        , point3D(p3d)
        , isValid(true)
    {}
};

/**
 * @brief 平面拟合结果
 */
struct PlaneResult {
    cv::Vec3d normal;            // 平面法向量
    double d;                    // 平面常数 (n^T·X + d = 0)
    double rmsError;             // RMS误差（mm）
    int numPoints;               // 点数
    bool success;                // 是否成功
    
    PlaneResult()
        : normal(0, 0, 0)
        , d(0)
        , rmsError(0)
        , numPoints(0)
        , success(false)
    {}
};

/**
 * @brief 单次迭代数据
 */
struct IterationData {
    int iteration;                      // 迭代次数（从0开始）
    cv::Point2f targetPixel;            // 目标角点像素
    cv::Point2f laserPixel;             // 激光红点像素
    cv::Point2f pixelError;             // 像素偏差向量
    float pixelErrorNorm;               // 像素偏差范数
    cv::Point3d targetPoint3D;          // 目标点3D坐标（跟踪仪系）
    PlaneResult planeResult;            // 平面拟合结果
    double timestamp;                   // 时间戳（秒）
    QString statusMessage;              // 状态信息
    
    IterationData()
        : iteration(0)
        , targetPixel(-1, -1)
        , laserPixel(-1, -1)
        , pixelError(0, 0)
        , pixelErrorNorm(0)
        , targetPoint3D(0, 0, 0)
        , timestamp(0)
    {}
};

/**
 * @brief 实验配置
 */
struct ExperimentConfig {
    // 目标角点
    int targetCornerIndex;               // 目标角点索引（0-based）
    QString targetCornerName;            // 目标角点名称（显示用）
    
    // 收敛参数
    float pixelThreshold;                // 收敛阈值（像素）
    int maxIterations;                   // 最大迭代次数
    
    // 平面标定参数
    float planePointDistance;            // 平面点距离（mm）
    int numPlanePoints;                  // 平面点数量（固定为4）
    
    // 数据保存
    bool saveImages;                     // 是否保存图像
    bool saveDebugInfo;                  // 是否保存调试信息
    
    // 默认配置
    ExperimentConfig()
        : targetCornerIndex(0)
        , targetCornerName("左上角点(0,0)")
        , pixelThreshold(0.5f)
        , maxIterations(20)
        , planePointDistance(80.0f)
        , numPlanePoints(4)
        , saveImages(true)
        , saveDebugInfo(true)
    {}
};

/**
 * @brief 实验结果
 */
struct ExperimentResult {
    // 基本信息
    QString experimentId;                // 实验ID
    QDateTime startTime;                 // 开始时间
    QDateTime endTime;                   // 结束时间
    double totalTime;                    // 总耗时（秒）
    
    // 结果状态
    bool success;                        // 是否成功
    QString errorMessage;                // 错误信息
    
    // 最终结果
    int totalIterations;                 // 总迭代次数
    float finalPixelError;               // 最终像素误差
    cv::Point2f targetPixel;             // 目标角点像素
    cv::Point2f finalLaserPixel;         // 最终激光像素
    cv::Point3d targetPoint3D;           // 目标角点3D坐标
    
    // 迭代历史
    std::vector<IterationData> iterations;
    
    // 统计数据
    std::vector<float> errorHistory;     // 误差历史
    float averageIterationTime;          // 平均迭代时间（秒）
    float averagePlaneRMS;               // 平均平面拟合RMS（mm）
    
    ExperimentResult()
        : totalTime(0)
        , success(false)
        , totalIterations(0)
        , finalPixelError(0)
        , targetPixel(-1, -1)
        , finalLaserPixel(-1, -1)
        , targetPoint3D(0, 0, 0)
        , averageIterationTime(0)
        , averagePlaneRMS(0)
    {}
};

} // namespace Experiment

