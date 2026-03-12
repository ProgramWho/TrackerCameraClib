#pragma once
#pragma execution_character_set("utf-8")

#include <QObject>
#include <opencv2/opencv.hpp>
#include <vector>
#include <string>

#include "common/DataTypes.h"
#include "positioning/PositioningDataTypes.h"

namespace PositioningModule {

/**
 * @brief 像素到跟踪仪坐标转换模块
 * 
 * 功能：
 * 1. 平面标定：从多个像素-3D点对拟合平面
 * 2. 像素反投影：将像素坐标转换为3D射线
 * 3. 射线-平面交点：计算射线与平面的交点
 * 4. 坐标转换：相机坐标系 → 跟踪仪坐标系
 */
class PixelToTrackerModule : public QObject
{
    Q_OBJECT
    
public:
    explicit PixelToTrackerModule(QObject* parent = nullptr);
    ~PixelToTrackerModule();
    
    // ========== 配置设置 ==========
    /**
     * @brief 设置相机内参
     */
    void SetCameraIntrinsics(const CalibData::CameraIntrinsics& intrinsics);
    
    /**
     * @brief 设置手眼标定结果
     */
    void SetHandEyeTransform(const CalibData::HandEyeResult& handEye);
    
    /**
     * @brief 检查是否已配置
     */
    bool IsConfigured() const;
    
    // ========== 平面标定 ==========
    /**
     * @brief 清空所有平面点
     */
    void ClearPlanePoints();
    
    /**
     * @brief 添加平面标定点
     * @param pixel 像素坐标
     * @param point3D 3D坐标（跟踪仪坐标系，单位mm）
     */
    void AddPlanePoint(const cv::Point2f& pixel, const cv::Point3d& point3D);
    
    /**
     * @brief 拟合平面
     * @return 是否成功
     */
    bool FitPlane();
    
    /**
     * @brief 获取拟合的平面参数
     */
    PositioningData::FittedPlane GetFittedPlane() const;
    
    /**
     * @brief 获取所有平面标定点
     */
    std::vector<PositioningData::PlaneCalibPoint> GetPlanePoints() const;
    
    /**
     * @brief 获取平面点数量
     */
    int GetPlanePointCount() const;
    
    // ========== 平面参数保存/加载 ==========
    /**
     * @brief 保存平面参数到文件
     * @param filename 文件路径
     * @return 是否成功
     */
    bool SavePlaneToFile(const std::string& filename);
    
    /**
     * @brief 从文件加载平面参数
     * @param filename 文件路径
     * @return 是否成功
     */
    bool LoadPlaneFromFile(const std::string& filename);
    
    // ========== 像素到3D转换 ==========
    /**
     * @brief 将像素坐标转换为跟踪仪坐标系下的3D坐标
     * @param pixel 像素坐标
     * @return 转换结果
     */
    PositioningData::PixelTo3DResult PixelToTrackerCoordinate(const cv::Point2f& pixel);
    
    // ========== 错误处理 ==========
    /**
     * @brief 获取最后一次错误信息
     */
    std::string GetLastError() const;
    
signals:
    /**
     * @brief 平面点已添加
     * @param count 当前点数
     */
    void PlanePointAdded(int count);
    
    /**
     * @brief 平面拟合完成
     * @param success 是否成功
     * @param rmsError RMS误差（mm）
     */
    void PlaneFitted(bool success, double rmsError);
    
    /**
     * @brief 坐标转换完成
     * @param success 是否成功
     */
    void ConversionCompleted(bool success);
    
private:
    // ========== 平面拟合算法 ==========
    /**
     * @brief 使用SVD/PCA拟合平面
     * @param points 3D点云
     * @param normal 输出：平面法向量（单位向量）
     * @param d 输出：平面常数项
     * @param rmsError 输出：RMS误差
     * @return 是否成功
     */
    bool FitPlaneUsingSVD(const std::vector<cv::Point3d>& points,
                         cv::Vec3d& normal, 
                         double& d, 
                         double& rmsError);
    
    // ========== 像素处理 ==========
    /**
     * @brief 去畸变单个像素点并转换为归一化坐标
     * @param pixel 输入像素坐标（畸变像素）
     * @return 归一化坐标（去畸变后的相机坐标系归一化坐标）
     * @note 输出为归一化坐标 (x/z, y/z)，而非像素坐标
     */
    cv::Point2f UndistortPixel(const cv::Point2f& pixel);
    
    /**
     * @brief 像素反投影到射线方向
     * @param normalizedPoint 归一化坐标（去畸变后）
     * @return 射线方向（相机坐标系，单位向量）
     * @note 输入应为归一化坐标，由UndistortPixel输出
     */
    cv::Point3d BackprojectToRay(const cv::Point2f& normalizedPoint);
    
    // ========== 几何计算 ==========
    /**
     * @brief 计算射线与平面的交点
     * @param rayOrigin 射线起点（相机光心，相机坐标系）
     * @param rayDirection 射线方向（相机坐标系，单位向量）
     * @param planeNormal 平面法向量（跟踪仪坐标系，单位向量）
     * @param planeD 平面常数项
     * @param intersection 输出：交点（跟踪仪坐标系）
     * @param lambda 输出：射线参数
     * @return 是否成功（false表示射线与平面平行）
     */
    bool RayPlaneIntersection(const cv::Point3d& rayOrigin_C,
                             const cv::Point3d& rayDirection_C,
                             const cv::Vec3d& planeNormal_T,
                             double planeD,
                             cv::Point3d& intersection_T,
                             double& lambda);
    
    // ========== 坐标系转换 ==========
    /**
     * @brief 将点从相机坐标系转换到跟踪仪坐标系
     * @param point_C 相机坐标系下的点
     * @return 跟踪仪坐标系下的点
     */
    cv::Point3d TransformCameraToTracker(const cv::Point3d& point_C);
    
    /**
     * @brief 将向量从相机坐标系转换到跟踪仪坐标系（只旋转，不平移）
     * @param vector_C 相机坐标系下的向量
     * @return 跟踪仪坐标系下的向量
     */
    cv::Point3d TransformVectorCameraToTracker(const cv::Point3d& vector_C);
    
    // ========== 错误处理 ==========
    void SetLastError(const std::string& error);
    
    // ========== 成员变量 ==========
    CalibData::CameraIntrinsics m_intrinsics;           // 相机内参
    CalibData::HandEyeResult m_handEye;                 // 手眼标定结果
    PositioningData::FittedPlane m_plane;               // 拟合的平面
    std::vector<PositioningData::PlaneCalibPoint> m_planePoints;  // 平面标定点
    std::string m_lastError;                            // 最后一次错误信息
    bool m_isConfigured;                                // 是否已配置
};

} // namespace PositioningModule

