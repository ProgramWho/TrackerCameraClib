#pragma once
#pragma execution_character_set("utf-8")

#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

namespace PositioningData {

    /**
     * @brief 拟合平面参数
     */
    struct FittedPlane {
        cv::Vec3d normal;           // 平面法向量 (单位向量)
        double d;                   // 平面常数项: n^T * P + d = 0
        double rmsError;            // 拟合残差 (mm)
        int pointCount;             // 用于拟合的点数
        bool isFitted;              // 是否已拟合
        
        FittedPlane() 
            : normal(0, 0, 1)
            , d(0)
            , rmsError(0)
            , pointCount(0)
            , isFitted(false) 
        {}
    };
    
    /**
     * @brief 平面标定点
     */
    struct PlaneCalibPoint {
        cv::Point2f pixel;          // 像素坐标
        cv::Point3d point3D;        // 3D坐标（跟踪仪坐标系，单位mm）
        int id;                     // 点编号
        bool isValid;               // 是否有效
        
        PlaneCalibPoint() 
            : pixel(0, 0)
            , point3D(0, 0, 0)
            , id(-1)
            , isValid(false) 
        {}
        
        PlaneCalibPoint(const cv::Point2f& px, const cv::Point3d& pt3d, int pointId)
            : pixel(px)
            , point3D(pt3d)
            , id(pointId)
            , isValid(true)
        {}
    };
    
    /**
     * @brief 像素到3D转换结果
     */
    struct PixelTo3DResult {
        cv::Point3d point3D_Tracker;    // 跟踪仪坐标系下的3D点 (mm)
        cv::Point3d point3D_Camera;     // 相机坐标系下的3D点 (mm)
        cv::Point3d rayDirection_Camera;// 射线方向（相机坐标系，单位向量）
        double lambda;                  // 射线参数 (P = λ*r)
        bool success;                   // 是否成功
        std::string errorMessage;       // 错误信息
        
        PixelTo3DResult() 
            : point3D_Tracker(0, 0, 0)
            , point3D_Camera(0, 0, 0)
            , rayDirection_Camera(0, 0, 0)
            , lambda(0)
            , success(false)
            , errorMessage("")
        {}
    };
    
    /**
     * @brief 十字检测结果（Phase 2使用）
     */
    struct CrossDetectionResult {
        cv::Point2f center;             // 十字中心（亚像素）
        float angle;                    // 旋转角度（度）
        float confidence;               // 检测置信度 [0, 1]
        std::vector<cv::Vec4f> lines;   // 检测到的直线
        bool detected;                  // 是否检测到
        
        CrossDetectionResult()
            : center(0, 0)
            , angle(0)
            , confidence(0)
            , detected(false)
        {}
    };
    
    /**
     * @brief 激光斑检测结果（Phase 3使用）
     */
    struct LaserSpotResult {
        cv::Point2f center;             // 光斑中心（亚像素）
        float intensity;                // 光斑强度
        float radius;                   // 光斑半径（像素）
        bool detected;                  // 是否检测到
        
        LaserSpotResult()
            : center(0, 0)
            , intensity(0)
            , radius(0)
            , detected(false)
        {}
    };
    
    /**
     * @brief 闭环控制结果（Phase 3使用）
     */
    struct ClosedLoopResult {
        bool converged;                 // 是否收敛
        int iterations;                 // 迭代次数
        double finalPixelError;         // 最终像素误差
        cv::Point2f finalLaserPosition; // 最终激光斑位置
        std::vector<double> errorHistory; // 误差历史
        
        ClosedLoopResult()
            : converged(false)
            , iterations(0)
            , finalPixelError(0)
            , finalLaserPosition(0, 0)
        {}
    };

} // namespace PositioningData

