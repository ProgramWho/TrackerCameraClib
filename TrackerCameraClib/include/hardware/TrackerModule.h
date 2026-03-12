#pragma once
#pragma execution_character_set("utf-8")

#include <QObject>
#include <QString>
#include <QMap>
#include <memory>
#include <vector>
#include <opencv2/opencv.hpp>
#include "common/DataTypes.h"
#include <rpc/RpcUtil.hpp>

// 前置声明RPC client
namespace rpc {
    class client;
}

namespace Hardware {

/**
 * @brief 跟踪仪操作状态
 */
enum class TrackerStatus {
    Idle = 0,              // 空闲
    Connecting = 10,       // 正在连接
    Disconnecting = 20,    // 正在断开
    Initializing = 30,     // 正在初始化
    Homing = 40,           // 正在回鸟巢
    PointingAt = 60,       // 正在指向
    Measuring = 70         // 正在测量
};

/**
 * @brief 仪器类型
 */
enum class InstrumentType {
    Leica_AT960_930 = 0,   // Leica AT960/930
    Leica_ATS600 = 1,      // Leica ATS600
    Leica_AT901 = 2        // Leica AT901
};

/**
 * @brief 跟踪仪连接配置
 */
struct TrackerConfig {
    // RPC服务器配置（固定值，连接到ME软件）
    std::string rpcServerIP = "127.0.0.1";            // RPC服务器IP
    int rpcPort = 8080;                                // RPC服务器端口
    
    // 跟踪仪硬件配置（从setting.ini读取）
    std::string trackerIP = "192.168.0.1";            // 跟踪仪IP地址
    int trackerPort = 101;                             // 跟踪仪通讯端口
    bool isSimulator = false;                          // 是否使用模拟器
    
    // ME软件配置
    std::string collectionName = "A";                  // 集合名称
    std::string instrumentName = "Tracker1";           // 仪器名称
    int trackerID = 1;                                 // 跟踪仪ID，用于生成仪器名称 "stn1", "stn2" 等
    InstrumentType instrumentType = InstrumentType::Leica_AT960_930;
};

/**
 * @brief 测量点信息
 */
struct MeasurePoint {
    std::string pointName;      // 点名称
    cv::Point3d position;       // 3D坐标（mm）
    double timestamp;           // 时间戳
    bool isValid;               // 是否有效
};

/**
 * @brief 跟踪仪控制模块
 * 
 * 功能：
 * 1. 跟踪仪连接和初始化
 * 2. 点测量
 * 3. 坐标系管理
 * 4. 基于RPC通信
 */
class TrackerModule : public QObject
{
    Q_OBJECT

public:
    explicit TrackerModule(QObject* parent = nullptr);
    ~TrackerModule();

    // ========== 连接管理 ==========
    /**
     * @brief 设置跟踪仪配置
     */
    void SetConfig(const TrackerConfig& config);
    
    /**
     * @brief 获取当前配置
     */
    TrackerConfig GetConfig() const;
    
    /**
     * @brief 初始化RPC连接（连接到ME软件）
     * @return 是否成功
     */
    bool InitializeRPC();
    
    /**
     * @brief 等待RPC连接建立
     * @param timeoutMs 超时时间（毫秒）
     * @return 是否成功连接
     */
    bool WaitForRPCConnection(int timeoutMs = 10000);
    
    /**
     * @brief 检查RPC是否已连接
     * @return 是否已连接
     */
    bool IsRPCConnected() const;
    
    /**
     * @brief 连接跟踪仪（通过RPC调用ME软件）
     * @return 是否成功
     */
    bool Connect();
    
    /**
     * @brief 断开连接
     * @return 是否成功
     */
    bool Disconnect();
    
    /**
     * @brief 检查是否已连接
     */
    bool IsConnected() const;
    
    /**
     * @brief 获取当前状态
     */
    TrackerStatus GetStatus() const;

    // ========== 仪器操作 ==========
    /**
     * @brief 初始化跟踪仪
     * @return 是否成功
     */
    bool InitializeTracker();
    
    /**
     * @brief 回鸟巢
     * @return 是否成功
     */
    bool Home();
    
    /**
     * @brief 指向某个点（通过点名称）
     * @param pointName 点名称
     * @return 是否成功
     */
    bool PointAt(const std::string& pointName);
    
    /**
     * @brief 指向指定的3D坐标点
     * @param targetPoint 目标点坐标（跟踪仪坐标系，单位mm）
     * @return 是否成功
     */
    bool PointAt(const cv::Point3d& targetPoint);

    // ========== 点测量 ==========
    /**
     * @brief 手动测量单个点（靶球中心）
     * @param pointName 点名称
     * @param point 输出测量结果
     * @return 是否成功
     * @note 使用manualMeasure RPC接口，需要激光对准靶球中心
     */
    bool MeasureSinglePoint(const std::string& pointName, MeasurePoint& point);
    
    /**
     * @brief 手动测量单个表面点（物体表面，无靶球）
     * @param pointName 点名称
     * @param point 输出测量结果
     * @return 是否成功
     * @note 使用manualMeasureSurface RPC接口，可以测量任意物体表面
     */
    bool MeasureSurfacePoint(const std::string& pointName, MeasurePoint& point);
    
    /**
     * @brief 测量一组点（靶球）
     * @param pointNames 点名称列表
     * @param points 输出测量结果列表
     * @return 是否成功
     */
    bool MeasureMultiplePoints(const std::vector<std::string>& pointNames, 
                               std::vector<MeasurePoint>& points);
    
    /**
     * @brief 获取点的坐标
     * @param pointName 点名称
     * @param position 输出坐标
     * @return 是否成功
     */
    bool GetPointPosition(const std::string& pointName, cv::Point3d& position);

    // ========== 点管理 ==========
    /**
     * @brief 添加点到集合
     * @param pointName 点名称
     * @return 是否成功
     */
    bool AddPoint(const std::string& pointName);
    
    /**
     * @brief 删除点
     * @param pointName 点名称
     * @return 是否成功
     */
    bool DeletePoint(const std::string& pointName);
    
    /**
     * @brief 获取所有点的信息
     * @return 点信息列表
     */
    std::vector<MeasurePoint> GetAllPointsInfo();

    // ========== 标定板测量 ==========
    /**
     * @brief 测量标定板上的四个靶球，并计算标定板位姿
     * @param ballNames 四个靶球的名称
     * @param boardPose 输出标定板位姿（T_T_B）
     * @return 是否成功
     */
    bool MeasureBoardPose(const std::vector<std::string>& ballNames,
                         CalibData::BoardPose& boardPose);
    
    /**
     * @brief 从已测量的靶球坐标计算标定板位姿
     * @param ballPositions 四个靶球在跟踪仪坐标系下的坐标
     * @param ballPositionsInBoard 四个靶球在标定板坐标系下的坐标
     * @param boardPose 输出标定板位姿（T_T_B）
     * @return 是否成功
     */
    bool CalculateBoardPoseFromBalls(const std::vector<cv::Point3d>& ballPositions,
                                     const std::vector<cv::Point3f>& ballPositionsInBoard,
                                     CalibData::BoardPose& boardPose);

    // ========== 错误处理 ==========
    /**
     * @brief 获取最后一次错误信息
     */
    std::string GetLastError() const;

signals:
    /**
     * @brief 连接状态变化信号
     */
    void ConnectionStatusChanged(bool connected);
    
    /**
     * @brief 状态变化信号
     */
    void StatusChanged(TrackerStatus status);
    
    /**
     * @brief 测量完成信号
     */
    void MeasurementCompleted(const QString& pointName, bool success);
    
    /**
     * @brief 错误信号
     */
    void ErrorOccurred(const QString& error);
    
    /**
     * @brief 日志信息信号
     */
    void LogMessage(const QString& message);

private:
    /**
     * @brief 设置错误信息
     */
    void SetLastError(const std::string& error);
    
    /**
     * @brief 设置状态
     */
    void SetStatus(TrackerStatus status);
    
    /**
     * @brief 记录日志
     */
    void Log(const std::string& message);
    
    // RPC辅助方法
    std::string toStdString(const QString& data);
    QString fromStdString(const std::string& data);
    bool isRpcConnected() const;
    bool isInstruConnected(const std::string& colName, const std::string& instruName);
    
    /**
     * @brief 计算3D-3D刚体变换（Kabsch算法）
     * @param srcPoints 源坐标系的点集
     * @param dstPoints 目标坐标系的点集
     * @param R 输出旋转矩阵 (3x3)
     * @param t 输出平移向量 (3x1)
     * @return 是否成功
     */
    bool Compute3DTransform(const std::vector<cv::Point3f>& srcPoints,
                           const std::vector<cv::Point3f>& dstPoints,
                           cv::Mat& R, cv::Mat& t);
        
    // ME点组管理辅助方法
    /**
     * @brief 创建点组并添加点
     * @param points 点列表
     * @param pointNames 点名列表
     * @param colName 集合名
     * @param groupName 点组名
     * @return 是否成功
     */
    bool CreateGroupByPoints(const std::vector<cv::Point3f>& points,
                            const std::vector<std::string>& pointNames,
                            const std::string& colName,
                            const std::string& groupName);
    
    /**
     * @brief 删除点组
     * @param colName 集合名
     * @param groupName 点组名
     * @return 是否成功
     */
    bool DeleteGroup(const std::string& colName, const std::string& groupName);
    
    /**
     * @brief 将TransformResult转换为cv::Mat (4x4齐次矩阵)
     * @param transResult ME返回的变换结果
     * @param T 输出的4x4齐次变换矩阵
     * @return 是否成功
     */
    bool ParseTransformResult(const TransformResult& transResult, cv::Mat& T);

private:
    TrackerConfig m_config;                    // 配置
    TrackerStatus m_status;                    // 当前状态
    bool m_isConnected;                        // 是否已连接
    std::string m_lastError;                   // 最后错误信息
    
    // RPC客户端（使用原始指针）
    rpc::client* m_rpcClient;
    
    // 仪器类型映射
    QMap<InstrumentType, QString> m_instrumentTypeNames;
};

} // namespace Hardware

