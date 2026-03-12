#pragma once
#pragma execution_character_set("utf-8")

#include "../include/PlaneCalibrator.h"

namespace Experiment {

PlaneCalibrator::PlaneCalibrator()
    : m_isConfigured(false)
    , m_planeNormal(0, 0, 0)
    , m_planeD(0)
    , m_planeFitted(false)
{
    qDebug() << "[PlaneCalibrator] Calibrator created";
}

PlaneCalibrator::~PlaneCalibrator()
{
    qDebug() << "[PlaneCalibrator] Calibrator destroyed";
}

void PlaneCalibrator::SetCalibrationData(const CalibData::CameraIntrinsics& intrinsics,
                                         const CalibData::HandEyeResult& handEye)
{
    m_intrinsics = intrinsics;
    m_handEye = handEye;
    m_isConfigured = !m_intrinsics.K.empty() && !m_handEye.R_TC.empty();
    
    qDebug() << "[PlaneCalibrator] Calibration data set, configured:" << m_isConfigured;
}

void PlaneCalibrator::Clear()
{
    m_points.clear();
    m_planeNormal = cv::Vec3d(0, 0, 0);
    m_planeD = 0;
    m_planeFitted = false;
    
    qDebug() << "[PlaneCalibrator] Cleared";
}

void PlaneCalibrator::AddPoint(const cv::Point2f& pixel, const cv::Point3d& point3D)
{
    PlanePoint point(pixel, point3D);
    m_points.push_back(point);
    
    qDebug() << "[PlaneCalibrator] Added point" << m_points.size()
             << ": pixel(" << pixel.x << "," << pixel.y << ")"
             << "3D(" << point3D.x << "," << point3D.y << "," << point3D.z << ")";
}

PlaneResult PlaneCalibrator::FitPlane()
{
    PlaneResult result;
    
    if (m_points.size() < 3) {
        qDebug() << "[PlaneCalibrator] Need at least 3 points, got" << m_points.size();
        return result;
    }
    
    // 提取3D点
    std::vector<cv::Point3d> points3D;
    for (const auto& pt : m_points) {
        if (pt.isValid) {
            points3D.push_back(pt.point3D);
        }
    }
    
    if (points3D.size() < 3) {
        qDebug() << "[PlaneCalibrator] Not enough valid points";
        return result;
    }
    
    // SVD拟合平面
    cv::Vec3d normal;
    double d, rmsError;
    
    if (!FitPlaneUsingSVD(points3D, normal, d, rmsError)) {
        qDebug() << "[PlaneCalibrator] Plane fitting failed";
        return result;
    }
    
    // 保存结果
    m_planeNormal = normal;
    m_planeD = d;
    m_planeFitted = true;
    
    result.normal = normal;
    result.d = d;
    result.rmsError = rmsError;
    result.numPoints = static_cast<int>(points3D.size());
    result.success = true;
    
    // 存储最后一次结果
    m_lastPlaneResult = result;
    
    qDebug() << "[PlaneCalibrator] Plane fitted:"
             << "normal=(" << normal[0] << "," << normal[1] << "," << normal[2] << ")"
             << "d=" << d
             << "RMS=" << rmsError << "mm";
    
    return result;
}

bool PlaneCalibrator::PixelToPoint3D(const cv::Point2f& pixel, cv::Point3d& point3D)
{
    if (!m_isConfigured) {
        qDebug() << "[PlaneCalibrator] Not configured";
        return false;
    }
    
    if (!m_planeFitted) {
        qDebug() << "[PlaneCalibrator] Plane not fitted";
        return false;
    }
    
    qDebug() << "[PlaneCalibrator] PixelToPoint3D: pixel=(" << pixel.x << "," << pixel.y << ")";
    
    // 1. 去畸变 → 归一化坐标
    cv::Point2f normalizedPoint = UndistortPixel(pixel);
    qDebug() << "  Normalized: (" << normalizedPoint.x << "," << normalizedPoint.y << ")";
    
    // 2. 反投影到射线（相机坐标系）
    cv::Point3d rayDirection_C = BackprojectToRay(normalizedPoint);
    cv::Point3d rayOrigin_C(0, 0, 0);  // 相机光心
    qDebug() << "  Ray direction (Camera): (" << rayDirection_C.x << "," << rayDirection_C.y << "," << rayDirection_C.z << ")";
    
    // 3. 射线-平面交点
    double lambda;
    if (!RayPlaneIntersection(rayOrigin_C, rayDirection_C, point3D, lambda)) {
        qDebug() << "[PlaneCalibrator] Ray-plane intersection failed";
        return false;
    }
    
    qDebug() << "  Intersection (Tracker): (" << point3D.x << "," << point3D.y << "," << point3D.z << "), lambda=" << lambda;
    
    return true;
}

void PlaneCalibrator::GetPlaneParameters(cv::Vec3d& normal, double& d) const
{
    normal = m_planeNormal;
    d = m_planeD;
}

cv::Point2f PlaneCalibrator::UndistortPixel(const cv::Point2f& pixel)
{
    if (m_intrinsics.distCoeffs.empty()) {
        // 无畸变时，转换为归一化坐标
        cv::Mat K_inv = m_intrinsics.K.inv();
        cv::Mat pixel_homogeneous = (cv::Mat_<double>(3, 1) << pixel.x, pixel.y, 1.0);
        cv::Mat normalized = K_inv * pixel_homogeneous;
        return cv::Point2f(
            static_cast<float>(normalized.at<double>(0)),
            static_cast<float>(normalized.at<double>(1))
        );
    }
    
    std::vector<cv::Point2f> src = {pixel};
    std::vector<cv::Point2f> dst;
    
    // 输出归一化坐标
    cv::undistortPoints(src, dst, m_intrinsics.K, m_intrinsics.distCoeffs,
                       cv::noArray(), cv::noArray());
    
    return dst[0];
}

cv::Point3d PlaneCalibrator::BackprojectToRay(const cv::Point2f& normalizedPoint)
{
    // normalizedPoint已经是归一化坐标 (x/z, y/z)
    // 构造射线方向：r_C = [x/z, y/z, 1]^T
    cv::Point3d rayDirection(normalizedPoint.x, normalizedPoint.y, 1.0);
    
    // 归一化为单位向量
    double norm = std::sqrt(
        rayDirection.x * rayDirection.x +
        rayDirection.y * rayDirection.y +
        rayDirection.z * rayDirection.z
    );
    
    return cv::Point3d(
        rayDirection.x / norm,
        rayDirection.y / norm,
        rayDirection.z / norm
    );
}

bool PlaneCalibrator::RayPlaneIntersection(const cv::Point3d& rayOrigin_C,
                                           const cv::Point3d& rayDirection_C,
                                           cv::Point3d& intersection_T,
                                           double& lambda)
{
    // 转换到跟踪仪坐标系
    cv::Point3d rayOrigin_T = TransformCameraToTracker(rayOrigin_C);
    cv::Point3d rayDirection_T = TransformVectorCameraToTracker(rayDirection_C);
    
    // 计算交点参数 lambda
    // 平面方程: n^T · X + d = 0
    // 射线方程: X = O + lambda * D
    // 代入: n^T · (O + lambda * D) + d = 0
    // 解得: lambda = -(n^T · O + d) / (n^T · D)
    
    double denominator = m_planeNormal.dot(rayDirection_T);
    
    // 检查分母是否接近0（射线平行于平面）
    if (std::abs(denominator) < 1e-6) {
        qDebug() << "[PlaneCalibrator] Ray parallel to plane, denominator=" << denominator;
        return false;
    }
    
    double numerator = -(m_planeNormal.dot(rayOrigin_T) + m_planeD);
    lambda = numerator / denominator;
    
    // 检查lambda是否为正（交点在射线正方向）
    if (lambda < 0) {
        qDebug() << "[PlaneCalibrator] Intersection behind camera, lambda=" << lambda;
        return false;
    }
    
    // 计算交点
    intersection_T = rayOrigin_T + lambda * rayDirection_T;
    
    return true;
}

cv::Point3d PlaneCalibrator::TransformCameraToTracker(const cv::Point3d& point_C)
{
    // P_T = R_TC * P_C + t_TC
    cv::Mat P_C = (cv::Mat_<double>(3, 1) << point_C.x, point_C.y, point_C.z);
    cv::Mat P_T = m_handEye.R_TC * P_C + m_handEye.t_TC;
    
    return cv::Point3d(
        P_T.at<double>(0),
        P_T.at<double>(1),
        P_T.at<double>(2)
    );
}

cv::Point3d PlaneCalibrator::TransformVectorCameraToTracker(const cv::Point3d& vector_C)
{
    // V_T = R_TC * V_C (向量不需要平移)
    cv::Mat V_C = (cv::Mat_<double>(3, 1) << vector_C.x, vector_C.y, vector_C.z);
    cv::Mat V_T = m_handEye.R_TC * V_C;
    
    return cv::Point3d(
        V_T.at<double>(0),
        V_T.at<double>(1),
        V_T.at<double>(2)
    );
}

bool PlaneCalibrator::FitPlaneUsingSVD(const std::vector<cv::Point3d>& points,
                                       cv::Vec3d& normal, double& d, double& rmsError)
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
    
    // 2. 构造矩阵A（每行是去中心化的点）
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
    normal = cv::Vec3d(
        vt.at<double>(2, 0),
        vt.at<double>(2, 1),
        vt.at<double>(2, 2)
    );
    
    // 5. 计算d（使用质心）
    d = -normal.dot(centroid);
    
    // 6. 校正法向量方向（基于射线方向）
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
        
        qDebug() << "[PlaneCalibrator] Normal before correction:" << normal[0] << normal[1] << normal[2];
        qDebug() << "[PlaneCalibrator] Center ray direction (Tracker):" 
                 << centerRayDirection_T.x << centerRayDirection_T.y << centerRayDirection_T.z;
        qDebug() << "[PlaneCalibrator] Dot product (n·ray):" << dotProduct;
        
        if (dotProduct > 0) {
            // 法向量与射线同向，背离相机，需要反转
            normal = -normal;
            d = -d;
            qDebug() << "[PlaneCalibrator] ⚠ Normal direction corrected (flipped)";
        } else {
            qDebug() << "[PlaneCalibrator] ✓ Normal direction is correct";
        }
        
        qDebug() << "[PlaneCalibrator] Normal after correction:" << normal[0] << normal[1] << normal[2];
        qDebug() << "[PlaneCalibrator] d after correction:" << d;
    }
    
    // 7. 计算RMS误差
    double sumSquaredError = 0;
    for (const auto& pt : points) {
        double error = normal[0] * pt.x + normal[1] * pt.y + normal[2] * pt.z + d;
        sumSquaredError += error * error;
    }
    rmsError = std::sqrt(sumSquaredError / points.size());
    
    return true;
}

PlaneResult PlaneCalibrator::GetLastPlaneResult() const
{
    return m_lastPlaneResult;
}

} // namespace Experiment

