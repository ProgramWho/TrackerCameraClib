#pragma once
#pragma execution_character_set("utf-8")

#include "common/DataManager.h"
#include <QDebug>
#include <QDir>
#include <QDateTime>

namespace Common {

// ========== 相机内参 ==========

bool DataManager::SaveCameraIntrinsics(const CalibData::CameraIntrinsics& intrinsics,
                                      const QString& filename)
{
    try {
        cv::FileStorage fs(filename.toStdString(), cv::FileStorage::WRITE);
        if (!fs.isOpened()) {
            qDebug() << "Failed to open file for writing:" << filename;
            return false;
        }
        
        fs << "CameraIntrinsics" << "{";
        fs << "CameraMatrix" << intrinsics.K;
        fs << "DistortionCoefficients" << intrinsics.distCoeffs;
        fs << "ReprojectionError" << intrinsics.reprojectionError;
        fs << "}";
        
        fs.release();
        qDebug() << "Camera intrinsics saved to" << filename;
        return true;
    }
    catch (const cv::Exception& e) {
        qDebug() << "Error saving camera intrinsics:" << e.what();
        return false;
    }
}

bool DataManager::LoadCameraIntrinsics(const QString& filename,
                                      CalibData::CameraIntrinsics& intrinsics)
{
    try {
        cv::FileStorage fs(filename.toStdString(), cv::FileStorage::READ);
        if (!fs.isOpened()) {
            qDebug() << "Failed to open file for reading:" << filename;
            return false;
        }
        
        cv::FileNode node = fs["CameraIntrinsics"];
        if (node.empty()) {
            qDebug() << "CameraIntrinsics node not found in file";
            return false;
        }
        
        node["CameraMatrix"] >> intrinsics.K;
        node["DistortionCoefficients"] >> intrinsics.distCoeffs;
        node["ReprojectionError"] >> intrinsics.reprojectionError;
        
        fs.release();
        qDebug() << "Camera intrinsics loaded from" << filename;
        return true;
    }
    catch (const cv::Exception& e) {
        qDebug() << "Error loading camera intrinsics:" << e.what();
        return false;
    }
}

// ========== 手眼标定结果 ==========

bool DataManager::SaveHandEyeResult(const CalibData::HandEyeResult& result,
                                   const QString& filename)
{
    try {
        cv::FileStorage fs(filename.toStdString(), cv::FileStorage::WRITE);
        if (!fs.isOpened()) {
            qDebug() << "Failed to open file for writing:" << filename;
            return false;
        }
        
        fs << "HandEyeCalibration" << "{";
        fs << "RotationMatrix" << result.R_TC;
        fs << "TranslationVector" << result.t_TC;
        fs << "TransformationMatrix" << result.T_TC;
        fs << "Error" << result.error;
        fs << "Method" << result.method;
        fs << "}";
        
        fs.release();
        qDebug() << "Hand-eye result saved to" << filename;
        return true;
    }
    catch (const cv::Exception& e) {
        qDebug() << "Error saving hand-eye result:" << e.what();
        return false;
    }
}

bool DataManager::LoadHandEyeResult(const QString& filename,
                                   CalibData::HandEyeResult& result)
{
    try {
        cv::FileStorage fs(filename.toStdString(), cv::FileStorage::READ);
        if (!fs.isOpened()) {
            qDebug() << "Failed to open file for reading:" << filename;
            return false;
        }
        
        cv::FileNode node = fs["HandEyeCalibration"];
        if (node.empty()) {
            qDebug() << "HandEyeCalibration node not found in file";
            return false;
        }
        
        node["RotationMatrix"] >> result.R_TC;
        node["TranslationVector"] >> result.t_TC;
        node["TransformationMatrix"] >> result.T_TC;
        node["Error"] >> result.error;
        node["Method"] >> result.method;
        
        fs.release();
        qDebug() << "Hand-eye result loaded from" << filename;
        return true;
    }
    catch (const cv::Exception& e) {
        qDebug() << "Error loading hand-eye result:" << e.what();
        return false;
    }
}

// ========== 标定数据对 ==========

bool DataManager::SaveCalibrationPairs(const std::vector<CalibData::CalibrationPair>& pairs,
                                      const QString& filename)
{
    try {
        cv::FileStorage fs(filename.toStdString(), cv::FileStorage::WRITE);
        if (!fs.isOpened()) {
            qDebug() << "Failed to open file for writing:" << filename;
            return false;
        }
        
        fs << "CalibrationPairs" << "[";
        for (const auto& pair : pairs) {
            fs << "{";
            fs << "PairIndex" << pair.pairIndex;
            SaveBoardPose(fs, "CameraToBoardPose", pair.cameraToBoardPose);
            SaveBoardPose(fs, "TrackerToBoardPose", pair.trackerToBoardPose);
            fs << "}";
        }
        fs << "]";
        
        fs.release();
        qDebug() << "Saved" << pairs.size() << "calibration pairs to" << filename;
        return true;
    }
    catch (const cv::Exception& e) {
        qDebug() << "Error saving calibration pairs:" << e.what();
        return false;
    }
}

bool DataManager::LoadCalibrationPairs(const QString& filename,
                                      std::vector<CalibData::CalibrationPair>& pairs)
{
    try {
        cv::FileStorage fs(filename.toStdString(), cv::FileStorage::READ);
        if (!fs.isOpened()) {
            qDebug() << "Failed to open file for reading:" << filename;
            return false;
        }
        
        cv::FileNode pairsNode = fs["CalibrationPairs"];
        if (pairsNode.empty()) {
            qDebug() << "CalibrationPairs node not found in file";
            return false;
        }
        
        pairs.clear();
        for (const auto& node : pairsNode) {
            CalibData::CalibrationPair pair;
            node["PairIndex"] >> pair.pairIndex;
            LoadBoardPose(node["CameraToBoardPose"], pair.cameraToBoardPose);
            LoadBoardPose(node["TrackerToBoardPose"], pair.trackerToBoardPose);
            pairs.push_back(pair);
        }
        
        fs.release();
        qDebug() << "Loaded" << pairs.size() << "calibration pairs from" << filename;
        return true;
    }
    catch (const cv::Exception& e) {
        qDebug() << "Error loading calibration pairs:" << e.what();
        return false;
    }
}

// ========== 图像保存 ==========

QString DataManager::SaveCalibrationImage(const cv::Mat& image,
                                         const QString& directory,
                                         const QString& imageId)
{
    if (image.empty()) {
        qDebug() << "Cannot save empty image";
        return QString();
    }
    
    // 确保目录存在
    QDir dir(directory);
    if (!dir.exists()) {
        dir.mkpath(".");
    }
    
    // 生成文件名
    QString filename = imageId;
    if (filename.isEmpty()) {
        filename = GenerateTimestampedFilename("image", ".png");
    } else if (!filename.endsWith(".png") && !filename.endsWith(".jpg")) {
        filename += ".png";
    }
    
    QString fullPath = dir.filePath(filename);
    
    try {
        bool success = cv::imwrite(fullPath.toStdString(), image);
        if (success) {
            qDebug() << "Image saved to" << fullPath;
            return fullPath;
        } else {
            qDebug() << "Failed to save image to" << fullPath;
            return QString();
        }
    }
    catch (const cv::Exception& e) {
        qDebug() << "Error saving image:" << e.what();
        return QString();
    }
}

QString DataManager::GenerateTimestampedFilename(const QString& prefix,
                                                const QString& suffix)
{
    QString timestamp = QDateTime::currentDateTime().toString("yyyyMMdd_hhmmss");
    return QString("%1_%2%3").arg(prefix).arg(timestamp).arg(suffix);
}

// ========== 私有函数 ==========

void DataManager::SaveBoardPose(cv::FileStorage& fs, const std::string& name,
                               const CalibData::BoardPose& pose)
{
    fs << name << "{";
    fs << "rvec" << pose.rvec;
    fs << "tvec" << pose.tvec;
    fs << "R" << pose.R;
    fs << "T" << pose.T;
    fs << "}";
}

void DataManager::LoadBoardPose(const cv::FileNode& node, CalibData::BoardPose& pose)
{
    node["rvec"] >> pose.rvec;
    node["tvec"] >> pose.tvec;
    node["R"] >> pose.R;
    node["T"] >> pose.T;
}

} // namespace Common

