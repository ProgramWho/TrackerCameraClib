#pragma once
#pragma execution_character_set("utf-8")

#include "positioning/PixelToTrackerModule.h"
#include <QDebug>
#include <QDateTime>
#include <opencv2/calib3d.hpp>

namespace PositioningModule {

PixelToTrackerModule::PixelToTrackerModule(QObject* parent)
    : QObject(parent)
    , m_isConfigured(false)
{
    qDebug() << "[PixelToTrackerModule] Module created";
}

PixelToTrackerModule::~PixelToTrackerModule()
{
    qDebug() << "[PixelToTrackerModule] Module destroyed";
}

// ========== 配置设置 ==========

void PixelToTrackerModule::SetCameraIntrinsics(const CalibData::CameraIntrinsics& intrinsics)
{
    m_intrinsics = intrinsics;
    qDebug() << "[PixelToTrackerModule] Camera intrinsics set";
    
    // 检查是否完全配置
    m_isConfigured = !m_intrinsics.K.empty() && !m_handEye.R_TC.empty();
}

void PixelToTrackerModule::SetHandEyeTransform(const CalibData::HandEyeResult& handEye)
{
    m_handEye = handEye;
    qDebug() << "[PixelToTrackerModule] Hand-eye transform set";
    
    // 检查是否完全配置
    m_isConfigured = !m_intrinsics.K.empty() && !m_handEye.R_TC.empty();
}

bool PixelToTrackerModule::IsConfigured() const
{
    return m_isConfigured;
}

// ========== 平面标定 ==========

void PixelToTrackerModule::ClearPlanePoints()
{
    m_planePoints.clear();
    m_plane = PositioningData::FittedPlane();
    qDebug() << "[PixelToTrackerModule] Plane points cleared";
}

void PixelToTrackerModule::AddPlanePoint(const cv::Point2f& pixel, const cv::Point3d& point3D)
{
    int id = static_cast<int>(m_planePoints.size()) + 1;
    PositioningData::PlaneCalibPoint point(pixel, point3D, id);
    m_planePoints.push_back(point);
    
    qDebug() << "[PixelToTrackerModule] Plane point" << id << "added:"
             << "Pixel(" << pixel.x << "," << pixel.y << ")"
             << "3D(" << point3D.x << "," << point3D.y << "," << point3D.z << ")";
    
    emit PlanePointAdded(static_cast<int>(m_planePoints.size()));
}

bool PixelToTrackerModule::FitPlane()
{
    if (m_planePoints.size() < 3) {
        SetLastError("Need at least 3 points to fit a plane");
        emit PlaneFitted(false, 0);
        return false;
    }
    
    qDebug() << "[PixelToTrackerModule] Fitting plane with" << m_planePoints.size() << "points...";
    
    // 提取3D点
    std::vector<cv::Point3d> points3D;
    for (const auto& pt : m_planePoints) {
        if (pt.isValid) {
            points3D.push_back(pt.point3D);
        }
    }
    
    // 使用SVD拟合平面
    cv::Vec3d normal;
    double d, rmsError;
    
    if (!FitPlaneUsingSVD(points3D, normal, d, rmsError)) {
        SetLastError("Plane fitting failed");
        emit PlaneFitted(false, 0);
        return false;
    }
    
    // 保存结果
    m_plane.normal = normal;
    m_plane.d = d;
    m_plane.rmsError = rmsError;
    m_plane.pointCount = static_cast<int>(points3D.size());
    m_plane.isFitted = true;
    
    qDebug() << "[PixelToTrackerModule] Plane fitted successfully:";
    qDebug() << "  Normal:" << normal[0] << normal[1] << normal[2];
    qDebug() << "  d:" << d;
    qDebug() << "  RMS error:" << rmsError << "mm";
    
    emit PlaneFitted(true, rmsError);
    return true;
}

PositioningData::FittedPlane PixelToTrackerModule::GetFittedPlane() const
{
    return m_plane;
}

std::vector<PositioningData::PlaneCalibPoint> PixelToTrackerModule::GetPlanePoints() const
{
    return m_planePoints;
}

int PixelToTrackerModule::GetPlanePointCount() const
{
    return static_cast<int>(m_planePoints.size());
}

// ========== 平面参数保存/加载 ==========

bool PixelToTrackerModule::SavePlaneToFile(const std::string& filename)
{
    if (!m_plane.isFitted) {
        SetLastError("No plane to save");
        return false;
    }
    
    try {
        cv::FileStorage fs(filename, cv::FileStorage::WRITE);
        if (!fs.isOpened()) {
            SetLastError("Cannot open file for writing: " + filename);
            return false;
        }
        
        fs << "normal" << cv::Vec3d(m_plane.normal[0], m_plane.normal[1], m_plane.normal[2]);
        fs << "d" << m_plane.d;
        fs << "rmsError" << m_plane.rmsError;
        fs << "pointCount" << m_plane.pointCount;
        fs << "timestamp" << QDateTime::currentDateTime().toString(Qt::ISODate).toStdString();
        
        fs.release();
        
        qDebug() << "[PixelToTrackerModule] Plane saved to:" << filename.c_str();
        return true;
    }
    catch (const cv::Exception& e) {
        SetLastError(std::string("Save plane failed: ") + e.what());
        return false;
    }
}

bool PixelToTrackerModule::LoadPlaneFromFile(const std::string& filename)
{
    try {
        cv::FileStorage fs(filename, cv::FileStorage::READ);
        if (!fs.isOpened()) {
            SetLastError("Cannot open file for reading: " + filename);
            return false;
        }
        
        cv::Vec3d normal;
        fs["normal"] >> normal;
        fs["d"] >> m_plane.d;
        fs["rmsError"] >> m_plane.rmsError;
        fs["pointCount"] >> m_plane.pointCount;
        
        m_plane.normal = normal;
        m_plane.isFitted = true;
        
        fs.release();
        
        qDebug() << "[PixelToTrackerModule] Plane loaded from:" << filename.c_str();
        qDebug() << "  Normal:" << normal[0] << normal[1] << normal[2];
        qDebug() << "  d:" << m_plane.d;
        qDebug() << "  RMS error:" << m_plane.rmsError << "mm";
        
        return true;
    }
    catch (const cv::Exception& e) {
        SetLastError(std::string("Load plane failed: ") + e.what());
        return false;
    }
}

// ========== 像素到3D转换 ==========

PositioningData::PixelTo3DResult PixelToTrackerModule::PixelToTrackerCoordinate(const cv::Point2f& pixel)
{
    PositioningData::PixelTo3DResult result;
    
    // 1. 检查配置
    if (!m_isConfigured) {
        result.errorMessage = "Module not configured. Set camera intrinsics and hand-eye transform first.";
        SetLastError(result.errorMessage);
        emit ConversionCompleted(false);
        return result;
    }
    
    // 2. 检查平面
    if (!m_plane.isFitted) {
        result.errorMessage = "Plane not fitted. Fit plane first.";
        SetLastError(result.errorMessage);
        emit ConversionCompleted(false);
        return result;
    }
    
    qDebug() << "[PixelToTrackerModule] Converting pixel (" << pixel.x << "," << pixel.y << ") to 3D...";
    
    // 3. 去畸变（转换为归一化坐标）
    cv::Point2f normalizedPoint = UndistortPixel(pixel);
    qDebug() << "  [Step 1] Original pixel:" << pixel.x << pixel.y;
    qDebug() << "  [Step 2] Normalized point:" << normalizedPoint.x << normalizedPoint.y;
    
    // 4. 反投影到射线
    cv::Point3d rayDirection_C = BackprojectToRay(normalizedPoint);
    qDebug() << "  [Step 3] Ray direction (camera):" << rayDirection_C.x << rayDirection_C.y << rayDirection_C.z;
    
    // 5. 射线起点（相机光心）
    cv::Point3d rayOrigin_C(0, 0, 0);
    
    // 6. 计算射线-平面交点
    cv::Point3d intersection_T;
    double lambda;
    
    if (!RayPlaneIntersection(rayOrigin_C, rayDirection_C, m_plane.normal, m_plane.d, 
                              intersection_T, lambda)) {
        result.errorMessage = "Ray-plane intersection failed (ray parallel to plane?)";
        SetLastError(result.errorMessage);
        emit ConversionCompleted(false);
        return result;
    }
    
    qDebug() << "  [Step 4] Lambda:" << lambda;
    qDebug() << "  [Step 5] Intersection (tracker):" << intersection_T.x << intersection_T.y << intersection_T.z;
    
    // 7. 填充结果
    result.point3D_Tracker = intersection_T;
    result.point3D_Camera = rayDirection_C * lambda;  // P_C = λ * r_C
    result.rayDirection_Camera = rayDirection_C;
    result.lambda = lambda;
    result.success = true;
    
    emit ConversionCompleted(true);
    return result;
}

// ========== 私有方法：平面拟合 ==========

bool PixelToTrackerModule::FitPlaneUsingSVD(const std::vector<cv::Point3d>& points,
                                            cv::Vec3d& normal, 
                                            double& d, 
                                            double& rmsError)
{
    if (points.size() < 3) {
        return false;
    }
    
    // 1. 计算质心
    cv::Point3d centroid(0, 0, 0);
    for (const auto& pt : points) {
        centroid += pt;
    }
    centroid.x /= points.size();
    centroid.y /= points.size();
    centroid.z /= points.size();
    
    qDebug() << "  Centroid:" << centroid.x << centroid.y << centroid.z;
    
    // 2. 构建去中心化的点矩阵
    cv::Mat A(static_cast<int>(points.size()), 3, CV_64F);
    for (size_t i = 0; i < points.size(); i++) {
        A.at<double>(i, 0) = points[i].x - centroid.x;
        A.at<double>(i, 1) = points[i].y - centroid.y;
        A.at<double>(i, 2) = points[i].z - centroid.z;
    }
    
    // 3. SVD分解
    cv::Mat w, u, vt;
    cv::SVD::compute(A, w, u, vt, cv::SVD::FULL_UV);
    
    // 4. 最小奇异值对应的右奇异向量即为法向量
    // vt的最后一行（对应最小奇异值）
    normal = cv::Vec3d(vt.at<double>(2, 0), vt.at<double>(2, 1), vt.at<double>(2, 2));
    
    // 5. 归一化法向量（应该已经是单位向量，但为了保险）
    double norm = std::sqrt(normal[0]*normal[0] + normal[1]*normal[1] + normal[2]*normal[2]);
    normal = normal / norm;
    
    // 6. 计算d = -n^T * centroid
    d = -(normal[0] * centroid.x + normal[1] * centroid.y + normal[2] * centroid.z);
    
    // 7. 校正法向量方向（基于射线方向）
    // 原理：射线从相机指向场景，法向量应指向相机（与射线反向）
    // 如果 n·ray > 0，说明法向量与射线同向（背离相机），需要反转
    if (!m_intrinsics.K.empty()) {
        // 获取图像中心坐标
        double cx = m_intrinsics.K.at<double>(0, 2);
        double cy = m_intrinsics.K.at<double>(1, 2);
        cv::Point2f centerPixel(static_cast<float>(cx), static_cast<float>(cy));
        
        // 计算图像中心的归一化坐标
        cv::Point2f normalizedCenter = UndistortPixel(centerPixel);
        
        // 计算射线方向（相机坐标系）
        cv::Point3d centerRayDirection_C = BackprojectToRay(normalizedCenter);
        
        // 转换到跟踪仪坐标系
        cv::Point3d centerRayDirection_T = TransformVectorCameraToTracker(centerRayDirection_C);
        
        // 检查法向量与射线方向的点积
        double dotProduct = normal[0] * centerRayDirection_T.x + 
                           normal[1] * centerRayDirection_T.y + 
                           normal[2] * centerRayDirection_T.z;
        
        qDebug() << "[PixelToTrackerModule] Normal before correction:" << normal[0] << normal[1] << normal[2];
        qDebug() << "[PixelToTrackerModule] Center ray direction (Tracker):" 
                 << centerRayDirection_T.x << centerRayDirection_T.y << centerRayDirection_T.z;
        qDebug() << "[PixelToTrackerModule] Dot product (n·ray):" << dotProduct;
        
        if (dotProduct > 0) {
            // 法向量与射线同向，背离相机，需要反转
            normal = -normal;
            d = -d;
            qDebug() << "[PixelToTrackerModule] ⚠ Normal direction corrected (flipped)";
        } else {
            qDebug() << "[PixelToTrackerModule] ✓ Normal direction is correct";
        }
        
        qDebug() << "[PixelToTrackerModule] Normal after correction:" << normal[0] << normal[1] << normal[2];
        qDebug() << "[PixelToTrackerModule] d after correction:" << d;
    }
    
    // 8. 计算RMS误差
    double sumSquaredError = 0;
    for (const auto& pt : points) {
        double error = normal[0] * pt.x + normal[1] * pt.y + normal[2] * pt.z + d;
        sumSquaredError += error * error;
    }
    rmsError = std::sqrt(sumSquaredError / points.size());
    
    return true;
}

// ========== 私有方法：像素处理 ==========

cv::Point2f PixelToTrackerModule::UndistortPixel(const cv::Point2f& pixel)
{
    if (m_intrinsics.distCoeffs.empty()) {
        // 无畸变时，转换为归一化坐标
        cv::Mat K_inv = m_intrinsics.K.inv();
        cv::Mat pixel_homogeneous = (cv::Mat_<double>(3, 1) << pixel.x, pixel.y, 1.0);
        cv::Mat normalized = K_inv * pixel_homogeneous;
        return cv::Point2f(normalized.at<double>(0), normalized.at<double>(1));
    }
    
    std::vector<cv::Point2f> src = {pixel};
    std::vector<cv::Point2f> dst;
    
    // 输出归一化坐标（去畸变后的相机坐标系归一化坐标）
    // 第5个参数设为cv::noArray()，输出为归一化坐标而非像素坐标
    cv::undistortPoints(src, dst, m_intrinsics.K, m_intrinsics.distCoeffs, 
                       cv::noArray(), cv::noArray());
    
    return dst[0];
}

cv::Point3d PixelToTrackerModule::BackprojectToRay(const cv::Point2f& normalizedPoint)
{
    // normalizedPoint已经是归一化坐标 (x/z, y/z)
    // 构造射线方向：r_C = [x/z, y/z, 1]^T（相机坐标系）
    cv::Point3d rayDirection(normalizedPoint.x, normalizedPoint.y, 1.0);
    
    // 归一化为单位向量
    double norm = std::sqrt(rayDirection.x*rayDirection.x + 
                           rayDirection.y*rayDirection.y + 
                           rayDirection.z*rayDirection.z);
    
    return cv::Point3d(rayDirection.x / norm, rayDirection.y / norm, rayDirection.z / norm);
}

// ========== 私有方法：几何计算 ==========

bool PixelToTrackerModule::RayPlaneIntersection(const cv::Point3d& rayOrigin_C,
                                                const cv::Point3d& rayDirection_C,
                                                const cv::Vec3d& planeNormal_T,
                                                double planeD,
                                                cv::Point3d& intersection_T,
                                                double& lambda)
{
    // 将射线转换到跟踪仪坐标系
    cv::Point3d rayOrigin_T = TransformCameraToTracker(rayOrigin_C);
    cv::Point3d rayDirection_T = TransformVectorCameraToTracker(rayDirection_C);
    
    qDebug() << "    [Transform] Ray origin (camera):" << rayOrigin_C.x << rayOrigin_C.y << rayOrigin_C.z
             << "-> (tracker):" << rayOrigin_T.x << rayOrigin_T.y << rayOrigin_T.z;
    qDebug() << "    [Transform] Ray direction (camera):" << rayDirection_C.x << rayDirection_C.y << rayDirection_C.z
             << "-> (tracker):" << rayDirection_T.x << rayDirection_T.y << rayDirection_T.z;
    
    // 计算分母：n^T * r
    double denominator = planeNormal_T[0] * rayDirection_T.x + 
                        planeNormal_T[1] * rayDirection_T.y + 
                        planeNormal_T[2] * rayDirection_T.z;
    
    // 检查射线是否与平面平行
    const double epsilon = 1e-6;
    if (std::abs(denominator) < epsilon) {
        qDebug() << "[PixelToTrackerModule] Ray parallel to plane (denominator =" << denominator << ")";
        return false;
    }
    
    // 计算分子：-(n^T * origin + d)
    double numerator = -(planeNormal_T[0] * rayOrigin_T.x + 
                        planeNormal_T[1] * rayOrigin_T.y + 
                        planeNormal_T[2] * rayOrigin_T.z + 
                        planeD);
    
    // 计算λ
    lambda = numerator / denominator;
    
    // 检查λ是否为正（交点在射线前方）
    if (lambda < 0) {
        qDebug() << "[PixelToTrackerModule] Intersection behind camera (lambda =" << lambda << ")";
        return false;
    }
    
    // 计算交点：P_T = origin_T + λ * direction_T
    intersection_T.x = rayOrigin_T.x + lambda * rayDirection_T.x;
    intersection_T.y = rayOrigin_T.y + lambda * rayDirection_T.y;
    intersection_T.z = rayOrigin_T.z + lambda * rayDirection_T.z;
    
    return true;
}

// ========== 私有方法：坐标系转换 ==========

cv::Point3d PixelToTrackerModule::TransformCameraToTracker(const cv::Point3d& point_C)
{
    // P_T = R_TC * P_C + t_TC
    cv::Mat P_C = (cv::Mat_<double>(3, 1) << point_C.x, point_C.y, point_C.z);
    cv::Mat P_T = m_handEye.R_TC * P_C + m_handEye.t_TC;
    
    return cv::Point3d(P_T.at<double>(0), P_T.at<double>(1), P_T.at<double>(2));
}

cv::Point3d PixelToTrackerModule::TransformVectorCameraToTracker(const cv::Point3d& vector_C)
{
    // 向量只旋转，不平移：v_T = R_TC * v_C
    cv::Mat v_C = (cv::Mat_<double>(3, 1) << vector_C.x, vector_C.y, vector_C.z);
    cv::Mat v_T = m_handEye.R_TC * v_C;
    
    return cv::Point3d(v_T.at<double>(0), v_T.at<double>(1), v_T.at<double>(2));
}

// ========== 错误处理 ==========

std::string PixelToTrackerModule::GetLastError() const
{
    return m_lastError;
}

void PixelToTrackerModule::SetLastError(const std::string& error)
{
    m_lastError = error;
    qDebug() << "[PixelToTrackerModule Error]" << error.c_str();
}

} // namespace PositioningModule

