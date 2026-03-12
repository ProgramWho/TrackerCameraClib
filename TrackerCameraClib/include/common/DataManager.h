#pragma once
#pragma execution_character_set("utf-8")

#include <QString>
#include <opencv2/opencv.hpp>
#include "common/DataTypes.h"

namespace Common {

/**
 * @brief 标定数据管理模块
 * 
 * 功能：
 * 1. 保存和加载相机内参
 * 2. 保存和加载手眼标定结果
 * 3. 保存和加载标定数据对
 * 4. 图像保存和管理
 * 
 * 使用OpenCV FileStorage (YAML/XML格式)
 */
class DataManager
{
public:
    DataManager() = default;
    ~DataManager() = default;

    // ========== 相机内参 ==========
    /**
     * @brief 保存相机内参到文件
     * @param intrinsics 相机内参
     * @param filename 文件路径
     * @return 是否成功
     */
    static bool SaveCameraIntrinsics(const CalibData::CameraIntrinsics& intrinsics,
                                    const QString& filename);
    
    /**
     * @brief 从文件加载相机内参
     * @param filename 文件路径
     * @param intrinsics 输出的相机内参
     * @return 是否成功
     */
    static bool LoadCameraIntrinsics(const QString& filename,
                                    CalibData::CameraIntrinsics& intrinsics);

    // ========== 手眼标定结果 ==========
    /**
     * @brief 保存手眼标定结果到文件
     * @param result 手眼标定结果
     * @param filename 文件路径
     * @return 是否成功
     */
    static bool SaveHandEyeResult(const CalibData::HandEyeResult& result,
                                 const QString& filename);
    
    /**
     * @brief 从文件加载手眼标定结果
     * @param filename 文件路径
     * @param result 输出的手眼标定结果
     * @return 是否成功
     */
    static bool LoadHandEyeResult(const QString& filename,
                                 CalibData::HandEyeResult& result);

    // ========== 标定数据对 ==========
    /**
     * @brief 保存标定数据对列表到文件
     * @param pairs 标定数据对列表
     * @param filename 文件路径
     * @return 是否成功
     */
    static bool SaveCalibrationPairs(const std::vector<CalibData::CalibrationPair>& pairs,
                                    const QString& filename);
    
    /**
     * @brief 从文件加载标定数据对列表
     * @param filename 文件路径
     * @param pairs 输出的标定数据对列表
     * @return 是否成功
     */
    static bool LoadCalibrationPairs(const QString& filename,
                                    std::vector<CalibData::CalibrationPair>& pairs);

    // ========== 图像保存 ==========
    /**
     * @brief 保存标定图像
     * @param image 图像
     * @param directory 目录
     * @param imageId 图像标识符
     * @return 保存的完整路径
     */
    static QString SaveCalibrationImage(const cv::Mat& image,
                                       const QString& directory,
                                       const QString& imageId);
    
    /**
     * @brief 生成带时间戳的文件名
     * @param prefix 前缀
     * @param suffix 后缀（扩展名）
     * @return 文件名
     */
    static QString GenerateTimestampedFilename(const QString& prefix = "calib",
                                              const QString& suffix = ".yml");

private:
    /**
     * @brief 保存BoardPose到FileNode
     */
    static void SaveBoardPose(cv::FileStorage& fs, const std::string& name,
                             const CalibData::BoardPose& pose);
    
    /**
     * @brief 从FileNode加载BoardPose
     */
    static void LoadBoardPose(const cv::FileNode& node, CalibData::BoardPose& pose);
};

} // namespace Common

