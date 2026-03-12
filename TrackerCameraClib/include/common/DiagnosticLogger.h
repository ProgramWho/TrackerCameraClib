#ifndef DIAGNOSTIC_LOGGER_H
#define DIAGNOSTIC_LOGGER_H

#pragma execution_character_set("utf-8")

#include <QString>
#include <QDateTime>
#include <opencv2/opencv.hpp>
#include <vector>

namespace Common {

/**
 * @brief 平面测量诊断数据
 */
struct PlaneMeasurementData {
    std::vector<cv::Point3d> points;        ///< 测量点3D坐标
    std::vector<cv::Point2f> pixelOffsets;  ///< 测量点像素偏移
    double offsetDistance;                  ///< 偏移距离(mm)
    
    // 平面拟合结果
    cv::Vec4d planeCoeffs;                  ///< 平面方程 [A, B, C, D]
    cv::Point3d normal;                     ///< 法向量
    double tiltAngle;                       ///< 倾斜角度(度)
    double rmsError;                        ///< RMS误差(mm)
    std::vector<double> residuals;          ///< 各点残差(mm)
    
    // Z坐标统计
    double zMin, zMax, zRange, zStd;
    
    PlaneMeasurementData() 
        : offsetDistance(0.0), tiltAngle(0.0), rmsError(0.0),
          zMin(0.0), zMax(0.0), zRange(0.0), zStd(0.0) {}
};

/**
 * @brief 射线-平面交点诊断数据
 */
struct RayPlaneIntersectionData {
    cv::Rect2f redCircleBBox;              ///< 红圈bbox
    cv::Point2f rivetCenterPixel;          ///< 铆钉圆心像素
    float rivetRadius;                     ///< 铆钉半径(px)
    float confidence;                      ///< 检测置信度
    
    cv::Point3d rayOrigin;                 ///< 射线起点(相机位置)
    cv::Point3d rayDirection;              ///< 射线方向(归一化)
    cv::Point3d intersection;              ///< 交点3D坐标(mm)
    double distanceToPlane;                ///< 交点到平面距离(mm)
    double extrapolationDistance;          ///< 外推距离(mm)
    
    RayPlaneIntersectionData()
        : rivetRadius(0.0f), confidence(0.0f),
          distanceToPlane(0.0), extrapolationDistance(0.0) {}
};

/**
 * @brief Jacobian矩阵诊断数据
 */
struct JacobianData {
    cv::Point3d basePoint;                 ///< 基准点3D(mm)
    cv::Point2f basePixel;                 ///< 基准点像素
    
    double deltaX, deltaY;                 ///< 扰动量(mm)
    cv::Point2f deltaPixelX;               ///< X扰动引起的像素变化
    cv::Point2f deltaPixelY;               ///< Y扰动引起的像素变化
    
    cv::Matx22d jacobian;                  ///< Jacobian矩阵 [2x2]
    cv::Matx22d jacobianInv;               ///< Jacobian逆矩阵 [2x2]
    double determinant;                    ///< 行列式
    double conditionNumber;                ///< 条件数
    
    JacobianData()
        : deltaX(0.0), deltaY(0.0),
          determinant(0.0), conditionNumber(0.0) {}
};

/**
 * @brief 迭代步骤诊断数据
 */
struct IterationData {
    int iteration;                         ///< 迭代次数
    
    cv::Point2f rivetPixel;                ///< 铆钉圆心像素
    cv::Point2f laserPixel;                ///< 激光点像素
    cv::Point2f pixelError;                ///< 像素误差(dx, dy)
    double errorMagnitude;                 ///< 误差幅度(px)
    
    cv::Point2d delta3D;                   ///< 计算的3D位移(mm)
    cv::Point3d targetPoint;               ///< 目标3D坐标(mm)
    
    bool moveSuccess;                      ///< 移动是否成功
    QDateTime timestamp;                   ///< 时间戳
    
    IterationData()
        : iteration(0), errorMagnitude(0.0), moveSuccess(false) {}
};

/**
 * @brief 完整诊断数据
 */
struct DiagnosticData {
    QDateTime startTime;
    QDateTime endTime;
    bool success;
    QString failureReason;
    
    PlaneMeasurementData planeMeasurement;
    RayPlaneIntersectionData intersection;
    JacobianData jacobian;
    std::vector<IterationData> iterations;
    
    // 收敛性分析
    std::vector<double> errorSequence;
    std::vector<double> errorChangeRates;
    bool hasOscillation;
    bool hasDivergence;
    int convergenceIterations;
    
    DiagnosticData()
        : success(false), hasOscillation(false),
          hasDivergence(false), convergenceIterations(0) {}
};

/**
 * @brief 诊断日志器
 * 
 * 用于收集铆钉定位流程的详细诊断数据，并生成结构化的诊断报告
 */
class DiagnosticLogger {
public:
    DiagnosticLogger();
    ~DiagnosticLogger();
    
    /**
     * @brief 开始新的诊断会话
     */
    void StartSession();
    
    /**
     * @brief 设置最终结果
     * @param success 是否成功
     * @param failureReason 失败原因（如果失败）
     */
    void SetResult(bool success, const QString& failureReason = "");
    
    /**
     * @brief 记录平面测量数据
     */
    void RecordPlaneMeasurement(const PlaneMeasurementData& data);
    
    /**
     * @brief 记录射线-平面交点数据
     */
    void RecordIntersection(const RayPlaneIntersectionData& data);
    
    /**
     * @brief 记录Jacobian矩阵数据
     */
    void RecordJacobian(const JacobianData& data);
    
    /**
     * @brief 添加迭代数据
     */
    void AddIteration(const IterationData& data);
    
    /**
     * @brief 分析收敛性
     */
    void AnalyzeConvergence();
    
    /**
     * @brief 生成并写入诊断报告
     * @param filename 输出文件路径
     * @return 是否成功
     */
    bool WriteDiagnosticReport(const QString& filename);
    
private:
    DiagnosticData m_data;
    bool m_sessionActive;
    
    // 格式化输出辅助函数
    QString FormatHeader() const;
    QString FormatPlaneMeasurement() const;
    QString FormatIntersection() const;
    QString FormatJacobian() const;
    QString FormatIterations() const;
    QString FormatConvergenceAnalysis() const;
    QString FormatConclusion() const;
    QString FormatFooter() const;
};

} // namespace Common

#endif // DIAGNOSTIC_LOGGER_H
