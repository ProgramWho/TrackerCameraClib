#pragma once
#pragma execution_character_set("utf-8")

#include "ExperimentDataTypes.h"
#include "common/DataTypes.h"
#include <opencv2/opencv.hpp>
#include <QDebug>

namespace Experiment {

/**
 * @brief 平面标定器（实验用）
 * 
 * 每次迭代重新拟合平面，适应曲面壁板
 */
class PlaneCalibrator
{
public:
    PlaneCalibrator();
    ~PlaneCalibrator();
    
    /**
     * @brief 设置相机内参和手眼标定结果
     */
    void SetCalibrationData(const CalibData::CameraIntrinsics& intrinsics,
                           const CalibData::HandEyeResult& handEye);
    
    /**
     * @brief 清除所有点
     */
    void Clear();
    
    /**
     * @brief 添加平面点
     */
    void AddPoint(const cv::Point2f& pixel, const cv::Point3d& point3D);
    
    /**
     * @brief 拟合平面（SVD方法）
     * @return 拟合结果
     */
    PlaneResult FitPlane();
    
    /**
     * @brief 计算像素对应的3D坐标（射线-平面交点）
     * @param pixel 像素坐标
     * @param point3D 输出3D坐标（跟踪仪系）
     * @return 是否成功
     */
    bool PixelToPoint3D(const cv::Point2f& pixel, cv::Point3d& point3D);
    
    /**
     * @brief 获取当前平面参数
     */
    void GetPlaneParameters(cv::Vec3d& normal, double& d) const;
    
    /**
     * @brief 获取最后一次平面拟合结果
     */
    PlaneResult GetLastPlaneResult() const;
    
private:
    /**
     * @brief 去畸变像素 → 归一化坐标
     */
    cv::Point2f UndistortPixel(const cv::Point2f& pixel);
    
    /**
     * @brief 反投影到射线（相机坐标系）
     */
    cv::Point3d BackprojectToRay(const cv::Point2f& normalizedPoint);
    
    /**
     * @brief 射线-平面交点
     */
    bool RayPlaneIntersection(const cv::Point3d& rayOrigin_C,
                             const cv::Point3d& rayDirection_C,
                             cv::Point3d& intersection_T,
                             double& lambda);
    
    /**
     * @brief 相机坐标系 → 跟踪仪坐标系（点）
     */
    cv::Point3d TransformCameraToTracker(const cv::Point3d& point_C);
    
    /**
     * @brief 相机坐标系 → 跟踪仪坐标系（向量）
     */
    cv::Point3d TransformVectorCameraToTracker(const cv::Point3d& vector_C);
    
    /**
     * @brief SVD拟合平面
     */
    bool FitPlaneUsingSVD(const std::vector<cv::Point3d>& points,
                         cv::Vec3d& normal, double& d, double& rmsError);
    
private:
    // 标定数据
    CalibData::CameraIntrinsics m_intrinsics;
    CalibData::HandEyeResult m_handEye;
    bool m_isConfigured;
    
    // 平面点
    std::vector<PlanePoint> m_points;
    
    // 平面参数
    cv::Vec3d m_planeNormal;
    double m_planeD;
    bool m_planeFitted;
    
    // 最后一次平面拟合结果
    PlaneResult m_lastPlaneResult;
};

} // namespace Experiment

