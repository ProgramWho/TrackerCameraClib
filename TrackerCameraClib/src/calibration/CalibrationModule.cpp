#pragma once
#pragma execution_character_set("utf-8")

#include "calibration/CalibrationModule.h"
#include <QDebug>

namespace Calibration {

CalibrationModule::CalibrationModule(QObject* parent)
    : QObject(parent)
    , m_isIntrinsicsCalibrated(false)
{
    // 设置默认棋盘格配置
    m_chessboardConfig = CalibData::ChessboardConfig();
    m_boardPoints = GenerateBoardPoints();
}

CalibrationModule::~CalibrationModule()
{
}

// ========== 相机内参标定 ==========

void CalibrationModule::SetChessboardConfig(const CalibData::ChessboardConfig& config)
{
    m_chessboardConfig = config;
    m_boardPoints = GenerateBoardPoints();
    qDebug() << "Chessboard config updated:" << config.cols << "x" << config.rows 
             << "square size:" << config.squareSize << "mm";
}

CalibData::ChessboardConfig CalibrationModule::GetChessboardConfig() const
{
    return m_chessboardConfig;
}

bool CalibrationModule::AddCalibrationImage(const cv::Mat& image, const std::string& imageId)
{
    if (image.empty()) {
        SetLastError("Empty image");
        return false;
    }
    
    // 记录第一张图像的尺寸
    if (m_imagePointsList.empty()) {
        m_imageSize = cv::Size(image.cols, image.rows);
        qDebug() << "Image size detected:" << m_imageSize.width << "x" << m_imageSize.height;
    } else {
        // 检查后续图像尺寸是否一致
        if (image.cols != m_imageSize.width || image.rows != m_imageSize.height) {
            qDebug() << "Warning: Image size mismatch! Expected" << m_imageSize.width << "x" << m_imageSize.height
                     << "but got" << image.cols << "x" << image.rows;
        }
    }
    
    std::vector<cv::Point2f> corners;
    bool found = DetectChessboardCorners(image, corners);
    
    if (found) {
        m_imagePointsList.push_back(corners);
        m_imageIdList.push_back(imageId.empty() ? 
            std::string("image_") + std::to_string(m_imagePointsList.size()) : imageId);
        
        qDebug() << "Added calibration image" << m_imagePointsList.size() 
                 << "(" << imageId.c_str() << ")";
        emit CornersDetected(m_imagePointsList.size() - 1, true);
    } else {
        qDebug() << "Failed to detect corners in image" << imageId.c_str();
        qDebug() << "Image size:" << image.cols << "x" << image.rows;
        emit CornersDetected(-1, false);
    }
    
    return found;
}

void CalibrationModule::ClearCalibrationImages()
{
    m_imagePointsList.clear();
    m_imageIdList.clear();
    m_imageSize = cv::Size(0, 0);
    qDebug() << "Cleared all calibration images";
}

int CalibrationModule::GetCalibrationImageCount() const
{
    return (int)m_imagePointsList.size();
}

CalibData::CameraIntrinsics CalibrationModule::CalibrateCamera()
{
    if (m_imagePointsList.empty()) {
        SetLastError("No calibration images added");
        emit CalibrationCompleted(false, -1.0);
        return CalibData::CameraIntrinsics();
    }
    
    if (m_imagePointsList.size() < 3) {
        SetLastError("Need at least 3 calibration images");
        emit CalibrationCompleted(false, -1.0);
        return CalibData::CameraIntrinsics();
    }
    
    qDebug() << "Starting camera calibration with" << m_imagePointsList.size() << "images...";
    
    // 准备对象点（所有图像使用相同的棋盘格点）
    std::vector<std::vector<cv::Point3f>> objectPointsList;
    for (size_t i = 0; i < m_imagePointsList.size(); i++) {
        objectPointsList.push_back(m_boardPoints);
    }
    
    // 使用实际图像尺寸
    if (m_imageSize.width == 0 || m_imageSize.height == 0) {
        SetLastError("Image size not detected");
        emit CalibrationCompleted(false, -1.0);
        return CalibData::CameraIntrinsics();
    }
    
    qDebug() << "Using image size:" << m_imageSize.width << "x" << m_imageSize.height;
    
    // 执行标定
    std::vector<cv::Mat> rvecs, tvecs;
    cv::Mat K, distCoeffs;
    
    // 使用标准畸变模型（5个参数：k1, k2, p1, p2, k3）
    // 更稳定，不容易过拟合
    double rmsError = cv::calibrateCamera(
        objectPointsList,
        m_imagePointsList,
        m_imageSize,
        K,
        distCoeffs,
        rvecs,
        tvecs,
        0  // 使用默认标志（标准5参数模型）
        // 如果需要更高精度，可以使用：
        // cv::CALIB_FIX_K3  // 固定k3=0，只用k1,k2,p1,p2（4参数）
        // cv::CALIB_RATIONAL_MODEL  // 14参数，容易过拟合（不推荐）
    );
    
    // 保存结果
    m_intrinsics.K = K.clone();
    m_intrinsics.distCoeffs = distCoeffs.clone();
    m_intrinsics.reprojectionError = rmsError;
    m_isIntrinsicsCalibrated = true;
    
    // 输出详细信息到日志
    emit LogMessage("========== 相机内参标定结果 ==========");
    emit LogMessage(QString("重投影误差: %1 像素").arg(rmsError, 0, 'f', 4));
    emit LogMessage(QString("图像尺寸: %1 x %2").arg(m_imageSize.width).arg(m_imageSize.height));
    emit LogMessage("\n相机内参矩阵 K:");
    emit LogMessage(QString("  fx = %1 像素").arg(K.at<double>(0,0), 0, 'f', 2));
    emit LogMessage(QString("  fy = %1 像素").arg(K.at<double>(1,1), 0, 'f', 2));
    emit LogMessage(QString("  cx = %1 像素").arg(K.at<double>(0,2), 0, 'f', 2));
    emit LogMessage(QString("  cy = %1 像素").arg(K.at<double>(1,2), 0, 'f', 2));
    
    int numDistCoeffs = distCoeffs.total();
    emit LogMessage(QString("\n畸变系数: %1 个参数").arg(numDistCoeffs));
    
    // 输出畸变系数的具体值
    QString distStr = "  [";
    for (int i = 0; i < numDistCoeffs; i++) {
        distStr += QString("%1").arg(distCoeffs.at<double>(i), 0, 'e', 4);
        if (i < numDistCoeffs - 1) distStr += ", ";
    }
    distStr += "]";
    emit LogMessage(distStr);
    emit LogMessage("=====================================\n");
    
    qDebug() << "Camera calibration completed!";
    qDebug() << "Reprojection error:" << rmsError << "pixels";
    qDebug() << "Camera matrix K:";
    qDebug() << "  fx =" << K.at<double>(0,0) << ", fy =" << K.at<double>(1,1);
    qDebug() << "  cx =" << K.at<double>(0,2) << ", cy =" << K.at<double>(1,2);
    qDebug() << "Distortion coefficients:" << distCoeffs.rows << "parameters";
    
    emit CalibrationCompleted(true, rmsError);
    
    return m_intrinsics;
}

void CalibrationModule::SetCameraIntrinsics(const CalibData::CameraIntrinsics& intrinsics)
{
    m_intrinsics = intrinsics;
    m_isIntrinsicsCalibrated = !intrinsics.K.empty();
    
    if (m_isIntrinsicsCalibrated) {
        // 输出详细信息到UI日志
        emit LogMessage("========== 相机内参已加载 ==========");
        emit LogMessage(QString("重投影误差: %1 像素").arg(intrinsics.reprojectionError, 0, 'f', 4));
        emit LogMessage("\n相机内参矩阵 K:");
        emit LogMessage(QString("  fx = %1 像素").arg(intrinsics.K.at<double>(0,0), 0, 'f', 2));
        emit LogMessage(QString("  fy = %1 像素").arg(intrinsics.K.at<double>(1,1), 0, 'f', 2));
        emit LogMessage(QString("  cx = %1 像素").arg(intrinsics.K.at<double>(0,2), 0, 'f', 2));
        emit LogMessage(QString("  cy = %1 像素").arg(intrinsics.K.at<double>(1,2), 0, 'f', 2));
        int numDistCoeffs = intrinsics.distCoeffs.total();
        emit LogMessage(QString("\n畸变系数: %1 个参数").arg(numDistCoeffs));
        
        // 输出畸变系数的具体值
        QString distStr = "  [";
        for (int i = 0; i < numDistCoeffs; i++) {
            distStr += QString("%1").arg(intrinsics.distCoeffs.at<double>(i), 0, 'e', 4);
            if (i < numDistCoeffs - 1) distStr += ", ";
        }
        distStr += "]";
        emit LogMessage(distStr);
        emit LogMessage("=====================================\n");
    }
    
    qDebug() << "Camera intrinsics set externally";
}

CalibData::CameraIntrinsics CalibrationModule::GetCameraIntrinsics() const
{
    return m_intrinsics;
}

bool CalibrationModule::IsIntrinsicsCalibrated() const
{
    return m_isIntrinsicsCalibrated;
}

// ========== PnP位姿估计 ==========

bool CalibrationModule::EstimateBoardPose(const cv::Mat& image, 
                                         CalibData::BoardPose& boardPose,
                                         cv::Mat* imageWithCorners)
{
    if (!m_isIntrinsicsCalibrated) {
        SetLastError("Camera intrinsics not calibrated");
        emit PoseEstimated(false);
        return false;
    }
    
    if (image.empty()) {
        SetLastError("Empty image");
        emit PoseEstimated(false);
        return false;
    }
    
    // 检测角点
    std::vector<cv::Point2f> corners;
    bool found = DetectChessboardCorners(image, corners, imageWithCorners);
    
    if (!found) {
        SetLastError("Failed to detect chessboard corners");
        emit PoseEstimated(false);
        return false;
    }
    
    // PnP求解位姿
    return EstimatePoseFromPoints(corners, boardPose);
}

bool CalibrationModule::EstimatePoseFromPoints(const std::vector<cv::Point2f>& imagePoints,
                                               CalibData::BoardPose& boardPose)
{
    if (!m_isIntrinsicsCalibrated) {
        SetLastError("Camera intrinsics not calibrated");
        return false;
    }
    
    if (imagePoints.size() != m_boardPoints.size()) {
        SetLastError("Image points count mismatch");
        return false;
    }
    
    // 使用solvePnP求解位姿
    cv::Mat rvec, tvec;
    bool success = cv::solvePnP(
        m_boardPoints,
        imagePoints,
        m_intrinsics.K,
        m_intrinsics.distCoeffs,
        rvec,
        tvec,
        false,
        cv::SOLVEPNP_ITERATIVE  // 迭代法，较为稳定
    );
    
    if (!success) {
        SetLastError("solvePnP failed");
        emit PoseEstimated(false);
        return false;
    }
    
    // 转换为旋转矩阵
    cv::Mat R;
    cv::Rodrigues(rvec, R);
    
    // 保存结果
    boardPose.rvec = rvec.clone();
    boardPose.tvec = tvec.clone();
    boardPose.R = R.clone();
    boardPose.T = RvecTvecToTransform(rvec, tvec);
    
    qDebug() << "Board pose estimated:";
    qDebug() << "  Translation:" << tvec.at<double>(0) << "," 
             << tvec.at<double>(1) << "," << tvec.at<double>(2) << "mm";
    
    emit PoseEstimated(true);
    
    return true;
}

// ========== 棋盘格角点检测 ==========

bool CalibrationModule::DetectChessboardCorners(const cv::Mat& image,
                                                std::vector<cv::Point2f>& corners,
                                                cv::Mat* imageWithCorners)
{
    if (image.empty()) {
        SetLastError("Empty image");
        return false;
    }
    
    // 转换为灰度图
    cv::Mat gray;
    if (image.channels() == 3) {
        cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
    } else {
        gray = image.clone();
    }
    
    // 增强对比度（应对曝光过亮的问题）
    cv::Mat enhanced;
    cv::equalizeHist(gray, enhanced);
    
    // 使用增强后的图像和原始图像进行双重检测
    cv::Size patternSize(m_chessboardConfig.cols, m_chessboardConfig.rows);
    
    // 第一次尝试：使用原始灰度图
    bool found = cv::findChessboardCorners(
        gray,
        patternSize,
        corners,
        cv::CALIB_CB_ADAPTIVE_THRESH | 
        cv::CALIB_CB_NORMALIZE_IMAGE
        // 移除 FAST_CHECK 以提高检测成功率
    );
    
    // 如果第一次失败，尝试使用增强后的图像
    if (!found) {
        qDebug() << "First attempt failed, trying with enhanced contrast...";
        found = cv::findChessboardCorners(
            enhanced,
            patternSize,
            corners,
            cv::CALIB_CB_ADAPTIVE_THRESH | 
            cv::CALIB_CB_NORMALIZE_IMAGE
        );
        if (found) {
            qDebug() << "Detection succeeded with enhanced image";
        }
    }
    
    if (found) {
        // 亚像素优化（使用原始灰度图）
        RefineCorners(gray, corners);
        
        // 绘制角点（如果需要）
        if (imageWithCorners) {
            if (image.channels() == 1) {
                cv::cvtColor(image, *imageWithCorners, cv::COLOR_GRAY2BGR);
            } else {
                *imageWithCorners = image.clone();
            }
            cv::drawChessboardCorners(*imageWithCorners, patternSize, corners, found);
        }
        
        qDebug() << "✓ Detected" << corners.size() << "chessboard corners successfully";
    } else {
        qDebug() << "✗ Failed to detect chessboard pattern" << patternSize.width << "x" << patternSize.height;
        qDebug() << "  Image size:" << image.cols << "x" << image.rows;
        qDebug() << "  Tip: Ensure the chessboard is fully visible, well-focused, and has good contrast";
    }
    
    return found;
}

void CalibrationModule::RefineCorners(const cv::Mat& grayImage, std::vector<cv::Point2f>& corners)
{
    if (corners.empty()) {
        return;
    }
    
    cv::Size winSize(11, 11);
    cv::Size zeroZone(-1, -1);
    cv::TermCriteria criteria(cv::TermCriteria::EPS + cv::TermCriteria::COUNT, 30, 0.001);
    
    cv::cornerSubPix(grayImage, corners, winSize, zeroZone, criteria);
}

// ========== 工具函数 ==========

std::vector<cv::Point3f> CalibrationModule::GenerateBoardPoints() const
{
    std::vector<cv::Point3f> points;
    
    float squareSize = m_chessboardConfig.squareSize;
    float offsetX = m_chessboardConfig.borderLeft;
    float offsetY = m_chessboardConfig.borderTop;
    
    // 生成内角点的3D坐标
    // 注意：第一个内角点在(offsetX, offsetY, 0)
    // Z=0表示在棋盘格平面上
    for (int i = 0; i < m_chessboardConfig.rows; i++) {
        for (int j = 0; j < m_chessboardConfig.cols; j++) {
            points.push_back(cv::Point3f(
                offsetX + j * squareSize,
                offsetY + i * squareSize,
                0.0f
            ));
        }
    }
    
    return points;
}

cv::Mat CalibrationModule::UndistortImage(const cv::Mat& image) const
{
    if (!m_isIntrinsicsCalibrated) {
        qDebug() << "Cannot undistort: camera not calibrated";
        return image.clone();
    }
    
    if (image.empty()) {
        return cv::Mat();
    }
    
    cv::Mat undistorted;
    cv::undistort(image, undistorted, m_intrinsics.K, m_intrinsics.distCoeffs);
    
    return undistorted;
}

cv::Point2f CalibrationModule::UndistortPixel(const cv::Point2f& pixel) const
{
    if (!m_isIntrinsicsCalibrated) {
        qDebug() << "Cannot undistort pixel: camera not calibrated";
        return pixel;
    }
    
    std::vector<cv::Point2f> src = {pixel};
    std::vector<cv::Point2f> dst;
    
    // 使用undistortPoints去畸变，然后重新投影到图像平面
    cv::undistortPoints(src, dst, m_intrinsics.K, m_intrinsics.distCoeffs, 
                       cv::noArray(), m_intrinsics.K);
    
    return dst[0];
}

std::vector<cv::Point2f> CalibrationModule::UndistortPixels(const std::vector<cv::Point2f>& pixels) const
{
    if (!m_isIntrinsicsCalibrated) {
        qDebug() << "Cannot undistort pixels: camera not calibrated";
        return pixels;
    }
    
    if (pixels.empty()) {
        return pixels;
    }
    
    std::vector<cv::Point2f> undistorted;
    cv::undistortPoints(pixels, undistorted, m_intrinsics.K, m_intrinsics.distCoeffs,
                       cv::noArray(), m_intrinsics.K);
    
    return undistorted;
}

cv::Mat CalibrationModule::RvecTvecToTransform(const cv::Mat& rvec, const cv::Mat& tvec)
{
    cv::Mat R;
    cv::Rodrigues(rvec, R);
    
    // 创建4x4齐次变换矩阵
    cv::Mat T = cv::Mat::eye(4, 4, CV_64F);
    R.copyTo(T(cv::Rect(0, 0, 3, 3)));
    tvec.copyTo(T(cv::Rect(3, 0, 1, 3)));
    
    return T;
}

void CalibrationModule::TransformToRvecTvec(const cv::Mat& transform, cv::Mat& rvec, cv::Mat& tvec)
{
    // 提取旋转矩阵（左上3x3）
    cv::Mat R = transform(cv::Rect(0, 0, 3, 3)).clone();
    
    // 提取平移向量（右列前3行）
    tvec = transform(cv::Rect(3, 0, 1, 3)).clone();
    
    // 转换为旋转向量
    cv::Rodrigues(R, rvec);
}

// ========== 错误处理 ==========

std::string CalibrationModule::GetLastError() const
{
    return m_lastError;
}

void CalibrationModule::SetLastError(const std::string& error)
{
    m_lastError = error;
    qDebug() << "[CalibrationModule Error]" << error.c_str();
    emit ErrorOccurred(QString::fromStdString(error));
}

} // namespace Calibration

