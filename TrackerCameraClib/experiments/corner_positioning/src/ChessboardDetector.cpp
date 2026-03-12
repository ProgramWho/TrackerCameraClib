#pragma once
#pragma execution_character_set("utf-8")

#include "../include/ChessboardDetector.h"

namespace Experiment {

ChessboardDetector::ChessboardDetector(Calibration::CalibrationModule* calibration)
    : m_calibration(calibration)
{
    qDebug() << "[ChessboardDetector] Detector created";
}

ChessboardDetector::~ChessboardDetector()
{
    qDebug() << "[ChessboardDetector] Detector destroyed";
}

ChessboardDetector::Result ChessboardDetector::Detect(const cv::Mat& image, bool drawCorners)
{
    Result result;
    
    if (image.empty()) {
        result.errorMessage = "Empty image";
        qDebug() << "[ChessboardDetector]" << result.errorMessage;
        return result;
    }
    
    if (!m_calibration) {
        result.errorMessage = "Calibration module not set";
        qDebug() << "[ChessboardDetector]" << result.errorMessage;
        return result;
    }
    
    // 使用CalibrationModule检测棋盘格
    std::vector<cv::Point2f> corners;
    cv::Mat imageWithCorners;
    
    bool detected = m_calibration->DetectChessboardCorners(
        image,
        corners,
        drawCorners ? &imageWithCorners : nullptr
    );
    
    if (!detected) {
        result.errorMessage = "Failed to detect chessboard";
        qDebug() << "[ChessboardDetector]" << result.errorMessage;
        return result;
    }
    
    // 填充结果
    result.detected = true;
    result.corners = corners;
    result.imageWithCorners = imageWithCorners;
    m_lastCorners = corners;
    
    qDebug() << "[ChessboardDetector] Detected" << corners.size() << "corners";
    
    return result;
}

cv::Point2f ChessboardDetector::GetCorner(int cornerIndex) const
{
    if (cornerIndex < 0 || cornerIndex >= static_cast<int>(m_lastCorners.size())) {
        qDebug() << "[ChessboardDetector] Invalid corner index:" << cornerIndex;
        return cv::Point2f(-1, -1);
    }
    
    return m_lastCorners[cornerIndex];
}

int ChessboardDetector::GetCornerCount() const
{
    return static_cast<int>(m_lastCorners.size());
}

CalibData::ChessboardConfig ChessboardDetector::GetChessboardConfig() const
{
    if (m_calibration) {
        return m_calibration->GetChessboardConfig();
    }
    return CalibData::ChessboardConfig();
}

} // namespace Experiment

