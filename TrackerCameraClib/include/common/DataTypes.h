#pragma once
#pragma execution_character_set("utf-8")

#include <opencv2/opencv.hpp>
#include <vector>
#include <string>

namespace CalibData {
    // 棋盘格参数
    struct ChessboardConfig {
        int rows = 34;              // 内角点行数
        int cols = 42;              // 内角点列数
        float squareSize = 35.0f;   // 格子边长(mm)
        float borderTop = 8.0f;     // 上边框宽度(mm)
        float borderBottom = 8.0f;  // 下边框宽度(mm)
        float borderLeft = 10.0f;   // 左边框宽度(mm) - 更新为10.0mm
        float borderRight = 10.0f;  // 右边框宽度(mm) - 更新为10.0mm
    };
    
    // 靶球参数
    struct TargetBallConfig {
        float ballRadius = 19.05f;      // 靶球半径(mm)
        float seatRadius = 21.0f;       // 球座半径(mm)
        float offset = 25.4f;           // 球心偏置值(mm)
        float depression = 11.0f;       // 靶座凹陷深度(mm)
    };
    
    // 靶球3D坐标（相对于棋盘格坐标系原点 - 第一个角点）
    // 更新日期: 2025-11-11
    struct TargetBallPositions {
        // 棋盘格坐标系（右手系）：
        // - 原点：第一个内角点
        // - X轴：向右（从相机视角）
        // - Y轴：向下（从相机视角）
        // - Z轴：向外（背离相机，进入场景深度）
        // 
        // 靶球粘贴在棋盘格正面（相机侧），所以Z坐标为负值
        cv::Point3f ball1 = cv::Point3f(-24.79f, -64.27f, -16.76f);     // 左上
        cv::Point3f ball2 = cv::Point3f(1457.81f, -64.54f, -16.14f);    // 右上
        cv::Point3f ball3 = cv::Point3f(-65.63f, 1101.25f, -16.41f);    // 左下
        cv::Point3f ball4 = cv::Point3f(1500.38f, 1098.73f, -16.98f);   // 右下
        
        std::vector<cv::Point3f> toVector() const {
            return {ball1, ball2, ball3, ball4};
        }
    };
    
    // 相机内参
    struct CameraIntrinsics {
        cv::Mat K;                  // 内参矩阵 (3x3)
        cv::Mat distCoeffs;         // 畸变系数
        double reprojectionError;   // 重投影误差
        
        CameraIntrinsics() : reprojectionError(0.0) {}
    };
    
    // 标定板位姿
    struct BoardPose {
        cv::Mat rvec;               // 旋转向量
        cv::Mat tvec;               // 平移向量
        cv::Mat R;                  // 旋转矩阵 (3x3)
        cv::Mat T;                  // 齐次变换矩阵 (4x4)
    };
    
    // 标定数据对
    struct CalibrationPair {
        BoardPose cameraToBoardPose;   // T_C_B
        BoardPose trackerToBoardPose;  // T_T_B
        int pairIndex;
        
        CalibrationPair() : pairIndex(0) {}
    };
    
    // 手眼标定结果
    struct HandEyeResult {
        cv::Mat R_TC;               // 旋转矩阵 (3x3)
        cv::Mat t_TC;               // 平移向量 (3x1)
        cv::Mat T_TC;               // 齐次变换矩阵 (4x4)
        double error;               // 标定误差
        int method;                 // 使用的标定方法
        
        HandEyeResult() : error(0.0), method(0) {}
    };
}

namespace DetectionData {
    // 检测框
    struct BoundingBox {
        float x, y, width, height;  // 像素坐标
        float confidence;            // 置信度
        int classId;                 // 类别ID
        std::string label;           // 类别标签
        
        BoundingBox() : x(0), y(0), width(0), height(0), confidence(0), classId(0) {}
    };
    
    // 圆形检测结果
    struct Circle {
        cv::Point2f center;          // 圆心像素坐标
        float radius;                // 半径（像素）
        float confidence;            // 置信度
        
        Circle() : center(0, 0), radius(0), confidence(0) {}
    };
    
    // 红圈检测结果
    struct RedCircleResult {
        BoundingBox boundingBox;     // 红圈区域
        Circle innerCircle;          // 内圆（铆钉孔）
        bool isValid;                // 是否有效检测
        
        RedCircleResult() : isValid(false) {}
    };
    
    // 激光光斑检测结果
    struct LaserSpot {
        cv::Point2f center;          // 光斑中心像素坐标
        float intensity;             // 光斑强度
        bool isDetected;             // 是否检测到
        
        LaserSpot() : center(0, 0), intensity(0), isDetected(false) {}
    };
}

namespace PositioningData {
    // 像素偏差
    struct PixelDeviation {
        float dx, dy;                // 像素偏差
        float distancePixel;         // 欧氏距离（像素）
        
        PixelDeviation() : dx(0), dy(0), distancePixel(0) {}
    };
    
    // 空间偏差
    struct SpatialDeviation {
        cv::Point3f deviation;       // 3D空间偏差（mm）
        float distance;              // 欧氏距离（mm）
        
        SpatialDeviation() : deviation(0, 0, 0), distance(0) {}
    };
    
    // 激光调整指令
    struct LaserAdjustment {
        double azimuth;              // 方位角调整（度）
        double elevation;            // 俯仰角调整（度）
        cv::Point3f targetPoint;     // 目标点坐标（跟踪仪坐标系）
        
        LaserAdjustment() : azimuth(0), elevation(0), targetPoint(0, 0, 0) {}
    };
}

