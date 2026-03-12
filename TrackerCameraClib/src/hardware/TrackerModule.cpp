#pragma once
#pragma execution_character_set("utf-8")

#include "hardware/TrackerModule.h"
#include <QDebug>
#include <QDateTime>
#include <QThread>
#include <sstream>
#include <iomanip>

// RPC库已配置，启用RPC功能
#include "rpc/client.h"
#include "rpc/RPCInterface.h"
#include "rpc/RpcUtil.hpp"

namespace Hardware {

TrackerModule::TrackerModule(QObject* parent)
    : QObject(parent)
    , m_status(TrackerStatus::Idle)
    , m_isConnected(false)
    , m_rpcClient(nullptr)
{
    // 初始化仪器类型名称映射
    m_instrumentTypeNames[InstrumentType::Leica_AT960_930] = "960/930";
    m_instrumentTypeNames[InstrumentType::Leica_ATS600] = "ATS600";
    m_instrumentTypeNames[InstrumentType::Leica_AT901] = "Leica_AT901";
    
    qDebug() << "TrackerModule initialized";
}

TrackerModule::~TrackerModule()
{
    if (m_isConnected) {
        Disconnect();
    }
    
    // 删除RPC客户端
    if (m_rpcClient) {
        delete m_rpcClient;
        m_rpcClient = nullptr;
    }
}

// ========== 连接管理 ==========

void TrackerModule::SetConfig(const TrackerConfig& config)
{
    m_config = config;
    Log("Configuration updated: TrackerIP=" + config.trackerIP + 
        ":" + std::to_string(config.trackerPort) +
        ", RPC=" + config.rpcServerIP + ":" + std::to_string(config.rpcPort));
}

TrackerConfig TrackerModule::GetConfig() const
{
    return m_config;
}

bool TrackerModule::InitializeRPC()
{
    Log("Initializing RPC connection to ME software...");
    
    // 如果已有RPC客户端，先删除
    if (m_rpcClient) {
        delete m_rpcClient;
        m_rpcClient = nullptr;
    }
    
    try {
        // 创建RPC客户端连接到ME软件
        // 注意：rpc::client的构造函数会异步启动连接
        m_rpcClient = new rpc::client(m_config.rpcServerIP, m_config.rpcPort);
        
        // 设置超时时间（30秒）- 增加超时以支持手动测量操作
        m_rpcClient->set_timeout(30000);
        
        Log("RPC client created, address: " + m_config.rpcServerIP + 
            ":" + std::to_string(m_config.rpcPort));
        
        // 等待一小段时间让连接建立（rpc::client是异步连接）
        QThread::msleep(200);
        
        // 测试连接
        if (IsRPCConnected()) {
            Log("RPC connected to ME software successfully");
            return true;
        } else {
            Log("RPC connection is being established asynchronously");
            Log("Connection will be verified when first RPC call is made");
            // 不返回false，因为连接可能还在建立中
            // 实际连接状态会在第一次RPC调用时确定
            return true;
        }
    }
    catch (const std::exception& e) {
        SetLastError(std::string("RPC initialization failed: ") + e.what());
        Log("RPC initialization exception: " + std::string(e.what()));
        
        if (m_rpcClient) {
            delete m_rpcClient;
            m_rpcClient = nullptr;
        }
        
        return false;
    }
}

bool TrackerModule::WaitForRPCConnection(int timeoutMs)
{
    Log("Waiting for RPC connection (timeout: " + std::to_string(timeoutMs) + "ms)...");
    
    int elapsed = 0;
    int interval = 500; // 每500ms检查一次
    
    while (elapsed < timeoutMs) {
        // 检查是否已连接
        if (IsRPCConnected()) {
            Log("RPC connection established");
            return true;
        }
        
        // 等待
        QThread::msleep(interval);
        elapsed += interval;
        
        // 每2秒尝试重新连接一次
        if (elapsed % 2000 == 0) {
            Log("Retrying RPC connection...");
            try {
                if (m_rpcClient) {
                    delete m_rpcClient;
                }
                m_rpcClient = new rpc::client(m_config.rpcServerIP, m_config.rpcPort);
                m_rpcClient->set_timeout(30000);  // 保持30秒超时，与InitializeRPC一致
            }
            catch (...) {
                // 忽略连接错误，继续等待
            }
        }
    }
    
    SetLastError("RPC connection timeout");
    Log("RPC connection timeout after " + std::to_string(timeoutMs) + "ms");
    return false;
}

bool TrackerModule::IsRPCConnected() const
{
    if (!m_rpcClient) {
        return false;
    }
    
    return isRpcConnected();
}

bool TrackerModule::Connect()
{
    if (m_isConnected) {
        SetLastError("Already connected");
        return false;
    }
    
    // 检查RPC客户端是否已创建
    if (!m_rpcClient) {
        SetLastError("RPC client not initialized. Please call InitializeRPC() first.");
        Log("RPC client is null");
        return false;
    }
    
    // 检查RPC连接状态（可能还在异步连接中）
    Log("Checking RPC connection state...");
    if (!IsRPCConnected()) {
        Log("RPC not connected yet, waiting...");
        // 等待最多3秒让RPC连接建立
        if (!WaitForRPCConnection(3000)) {
            SetLastError("RPC server not connected. Please ensure ME software is running.");
            Log("RPC connection timeout");
            return false;
        }
    }
    Log("RPC connection verified");
    
    SetStatus(TrackerStatus::Connecting);
    Log("Connecting to tracker at " + m_config.trackerIP + ":" + std::to_string(m_config.trackerPort) +
        (m_config.isSimulator ? " (Simulation)" : " (Real Hardware)"));
    
    try {
        // 生成仪器名称：stn1, stn2 等
        QString instruName = QString("stn%1").arg(m_config.trackerID);
        std::string colName = m_config.collectionName;
        std::string instruType = "stn";  // 固定为"stn"
        std::string instruNameStd = toStdString(instruName);
        
        // 检查仪器是否存在，不存在则添加
        bool isHasInstrument = m_rpcClient->call("isHasInstrument", colName, instruNameStd).as<bool>();
        if (!isHasInstrument) {
            Log("Adding instrument: " + instruNameStd);
            std::string instruTypeForAdd = toStdString(m_instrumentTypeNames[m_config.instrumentType]);
            m_rpcClient->call("addInstrument", colName, instruNameStd, instruTypeForAdd);
        }
        
        // 检查是否已连接
        bool isConnected = m_rpcClient->call("isInstrumentConnected", colName, instruNameStd).as<bool>();
        if (!isConnected) {
            Log("Connecting instrument via RPC: " + instruNameStd);
            
            // 通过RPC调用ME软件连接跟踪仪硬件
            // 参数：集合名, 仪器名, 跟踪仪IP, 是否模拟
            auto result = m_rpcClient->call("connectInstrument", 
                                           colName,
                                           instruNameStd,
                                           m_config.trackerIP,
                                           m_config.isSimulator);
            
            // 检查连接结果
            if (!result.as<bool>()) {
                SetLastError("ME software failed to connect to tracker");
                SetStatus(TrackerStatus::Idle);
                return false;
            }
        }
        
        // 再次检查连接状态
        isConnected = m_rpcClient->call("isInstrumentConnected", colName, instruNameStd).as<bool>();
        if (!isConnected) {
            SetLastError("Failed to verify tracker connection");
            SetStatus(TrackerStatus::Idle);
            return false;
        }
        
        m_isConnected = true;
        SetStatus(TrackerStatus::Idle);
        emit ConnectionStatusChanged(true);
        
        Log("Tracker connected successfully: " + instruNameStd + " at " + 
            m_config.trackerIP + ":" + std::to_string(m_config.trackerPort));
        return true;
    }
    catch (const std::exception& e) {
        SetLastError(std::string("Connection failed: ") + e.what());
        Log("Connection exception: " + std::string(e.what()));
        SetStatus(TrackerStatus::Idle);
        return false;
    }
}

bool TrackerModule::Disconnect()
{
    if (!m_isConnected) {
        return true;
    }
    
    SetStatus(TrackerStatus::Disconnecting);
    Log("Disconnecting from tracker");
    
    try {
        // 断开仪器连接
        if (isRpcConnected()) {
            QString instruName = QString("stn%1").arg(m_config.trackerID);
            std::string colName = "A";
            std::string instruNameStd = toStdString(instruName);
            
            m_rpcClient->call("disconnectInstrument", colName, instruNameStd);
            Log("Instrument disconnected: " + instruNameStd);
        }
        
        // 删除RPC客户端
        if (m_rpcClient) {
            delete m_rpcClient;
            m_rpcClient = nullptr;
        }
        
        m_isConnected = false;
        SetStatus(TrackerStatus::Idle);
        emit ConnectionStatusChanged(false);
        
        Log("Disconnected successfully");
        return true;
    }
    catch (const std::exception& e) {
        SetLastError(std::string("Disconnect failed: ") + e.what());
        return false;
    }
}

bool TrackerModule::IsConnected() const
{
    return m_isConnected;
}

TrackerStatus TrackerModule::GetStatus() const
{
    return m_status;
}

// ========== 仪器操作 ==========

bool TrackerModule::InitializeTracker()
{
    if (!m_isConnected) {
        SetLastError("Not connected");
        return false;
    }
    
    if (!isRpcConnected()) {
        SetLastError("RPC not connected");
        return false;
    }
    
    SetStatus(TrackerStatus::Initializing);
    Log("Initializing tracker");
    
    try {
        // 初始化仪器
        QString instruName = QString("stn%1").arg(m_config.trackerID);
        std::string colName = "A";
        std::string instruNameStd = toStdString(instruName);
        
        m_rpcClient->async_call("initInstrument", colName, instruNameStd);
        
        SetStatus(TrackerStatus::Idle);
        Log("Tracker initialized successfully");
        return true;
    }
    catch (const std::exception& e) {
        SetLastError(std::string("Initialize failed: ") + e.what());
        SetStatus(TrackerStatus::Idle);
        return false;
    }
}

bool TrackerModule::Home()
{
    if (!m_isConnected) {
        SetLastError("Not connected");
        return false;
    }
    
    if (!isRpcConnected()) {
        SetLastError("RPC not connected");
        return false;
    }
    
    SetStatus(TrackerStatus::Homing);
    Log("Homing tracker");
    
    try {
        // 回鸟巢
        QString instruName = QString("stn%1").arg(m_config.trackerID);
        std::string colName = "A";
        std::string instruNameStd = toStdString(instruName);
        
        m_rpcClient->async_call("home", colName, instruNameStd);
        
        SetStatus(TrackerStatus::Idle);
        Log("Homing completed");
        return true;
    }
    catch (const std::exception& e) {
        SetLastError(std::string("Home failed: ") + e.what());
        SetStatus(TrackerStatus::Idle);
        return false;
    }
}

bool TrackerModule::PointAt(const std::string& pointName)
{
    if (!m_isConnected) {
        SetLastError("Not connected");
        return false;
    }
    
    if (!isRpcConnected()) {
        SetLastError("RPC not connected");
        return false;
    }
    
    SetStatus(TrackerStatus::PointingAt);
    Log("Pointing at: " + pointName);
    
    try {
        // 首先需要获取点的坐标
        // 这里假设点已经存在于某个点组中，需要先获取坐标
        // 实际使用时需要从数据库或配置中获取点的XYZ坐标
        // 这里暂时使用占位实现，实际应该从点组中查询
        
        QString instruName = QString("stn%1").arg(m_config.trackerID);
        std::string colName = "A";
        std::string instruNameStd = toStdString(instruName);
        
        // TODO: 需要先获取点的XYZ坐标，然后调用pointAt
        // 参考TcpSAOperator.h中的pointAt2方法实现
        // m_rpcClient->call("pointAt", colName, instruNameStd, x, y, z);
        
        SetLastError("PointAt by name not fully implemented - need XYZ coordinates");
        SetStatus(TrackerStatus::Idle);
        return false;
    }
    catch (const std::exception& e) {
        SetLastError(std::string("Point at failed: ") + e.what());
        SetStatus(TrackerStatus::Idle);
        return false;
    }
}

bool TrackerModule::PointAt(const cv::Point3d& targetPoint)
{
    if (!m_isConnected) {
        SetLastError("Not connected");
        return false;
    }
    
    if (!isRpcConnected()) {
        SetLastError("RPC not connected");
        return false;
    }
    
    SetStatus(TrackerStatus::Measuring);
    Log(QString("Pointing to 3D coordinate: (%1, %2, %3)")
        .arg(targetPoint.x, 8, 'f', 3).arg(targetPoint.y, 8, 'f', 3).arg(targetPoint.z, 8, 'f', 3)
        .toStdString());
    
    try {
        std::string colName = m_config.collectionName;
        QString instruName = QString("stn%1").arg(m_config.trackerID);
        std::string instruNameStd = toStdString(instruName);
        
        // 调用RPC的pointAt方法，传入3D坐标（该方法返回void，不返回bool）
        m_rpcClient->call("pointAt", 
                         colName, 
                         instruNameStd,
                         targetPoint.x,
                         targetPoint.y,
                         targetPoint.z);
        
        SetStatus(TrackerStatus::Idle);
        Log("Point-to command sent successfully");
        return true;
    }
    catch (const std::exception& e) {
        SetLastError(std::string("PointAt(3D) failed: ") + e.what());
        Log("PointAt(3D) exception: " + std::string(e.what()));
        SetStatus(TrackerStatus::Idle);
        return false;
    }
}

// ========== 点测量 ==========

bool TrackerModule::MeasureSinglePoint(const std::string& pointName, MeasurePoint& point)
{
    if (!m_isConnected) {
        SetLastError("Not connected");
        return false;
    }
    
    if (!isRpcConnected()) {
        SetLastError("RPC not connected");
        return false;
    }
    
    SetStatus(TrackerStatus::Measuring);
    Log("Measuring point: " + pointName);
    
    try {
        QString instruName = QString("stn%1").arg(m_config.trackerID);
        std::string colName = "A";
        std::string instruNameStd = toStdString(instruName);
        std::string groupName = "CalibrationPoints";  // 默认点组名称
        
        // 检查跟踪仪是否仍然连接
        if (!isInstruConnected(colName, instruNameStd)) {
            SetLastError("Tracker instrument not connected");
            SetStatus(TrackerStatus::Idle);
            emit MeasurementCompleted(QString::fromStdString(pointName), false);
            Log("Tracker instrument not connected, measurement aborted");
            return false;
        }
        
        // 删除已存在的点
        m_rpcClient->call("deletePoint", colName, groupName, pointName);
        
        // 手动测量点（这是一个阻塞调用，等待用户在ME中确认测量）
        Log("Waiting for manual measurement in ME software...");
        m_rpcClient->call("manualMeasure", 
            colName, 
            instruNameStd,
            colName, 
            groupName, 
            pointName);
        Log("Manual measurement completed");
        
        // 获取测量结果
        std::vector<RpcPoint> points = m_rpcClient->call("getAllPointInfo", colName, groupName).as<std::vector<RpcPoint>>();
        
        // 查找测量的点
        bool found = false;
        for (const auto& rpcPt : points) {
            if (rpcPt.Name == pointName) {
                point.pointName = pointName;
                point.position = cv::Point3d(rpcPt.X, rpcPt.Y, rpcPt.Z);
                point.timestamp = QDateTime::currentMSecsSinceEpoch() / 1000.0;
                point.isValid = true;
                found = true;
                break;
            }
        }
        
        if (!found) {
            SetLastError("Point not found after measurement: " + pointName);
            SetStatus(TrackerStatus::Idle);
            emit MeasurementCompleted(QString::fromStdString(pointName), false);
            return false;
        }
        
        SetStatus(TrackerStatus::Idle);
        emit MeasurementCompleted(QString::fromStdString(pointName), true);
        
        Log("Measured point " + pointName + ": (" + 
            std::to_string(point.position.x) + ", " + 
            std::to_string(point.position.y) + ", " + 
            std::to_string(point.position.z) + ")");
        
        return true;
    }
    catch (const std::exception& e) {
        SetLastError(std::string("Measure failed: ") + e.what());
        SetStatus(TrackerStatus::Idle);
        emit MeasurementCompleted(QString::fromStdString(pointName), false);
        return false;
    }
}

bool TrackerModule::MeasureSurfacePoint(const std::string& pointName, MeasurePoint& point)
{
    if (!m_isConnected) {
        SetLastError("Not connected");
        return false;
    }
    
    if (!isRpcConnected()) {
        SetLastError("RPC not connected");
        return false;
    }
    
    SetStatus(TrackerStatus::Measuring);
    //Log("Measuring surface point: " + pointName);
    
    try {
        QString instruName = QString("stn%1").arg(m_config.trackerID);
        std::string colName = "A";
        std::string instruNameStd = toStdString(instruName);
        std::string groupName = "CalibrationPoints";  // 默认点组名称
        
        // 检查跟踪仪是否仍然连接
        if (!isInstruConnected(colName, instruNameStd)) {
            SetLastError("Tracker instrument not connected");
            SetStatus(TrackerStatus::Idle);
            emit MeasurementCompleted(QString::fromStdString(pointName), false);
            //Log("Tracker instrument not connected, measurement aborted");
            return false;
        }
        
        // 删除已存在的点
        m_rpcClient->call("deletePoint", colName, groupName, pointName);
        
        // 手动测量表面点（这是一个阻塞调用，等待用户在ME中确认测量）
        // 使用manualMeasureSurface接口，可以测量任意物体表面，无需靶球
        //Log("Waiting for manual surface measurement in ME software...");
        m_rpcClient->call("manualMeasureSurface", 
            colName, 
            instruNameStd,
            colName, 
            groupName, 
            pointName);
        //Log("Manual surface measurement completed");
        
        // 获取测量结果
        std::vector<RpcPoint> points = m_rpcClient->call("getAllPointInfo", colName, groupName).as<std::vector<RpcPoint>>();
        
        // 查找测量的点
        bool found = false;
        for (const auto& rpcPt : points) {
            if (rpcPt.Name == pointName) {
                point.pointName = pointName;
                point.position = cv::Point3d(rpcPt.X, rpcPt.Y, rpcPt.Z);
                point.timestamp = QDateTime::currentMSecsSinceEpoch() / 1000.0;
                point.isValid = true;
                found = true;
                break;
            }
        }
        
        if (!found) {
            SetLastError("Point not found after measurement: " + pointName);
            SetStatus(TrackerStatus::Idle);
            emit MeasurementCompleted(QString::fromStdString(pointName), false);
            return false;
        }
        
        SetStatus(TrackerStatus::Idle);
        emit MeasurementCompleted(QString::fromStdString(pointName), true);
        
        /*Log("Measured surface point " + pointName + ": (" + 
            std::to_string(point.position.x) + ", " + 
            std::to_string(point.position.y) + ", " + 
            std::to_string(point.position.z) + ")");*/
        
        return true;
    }
    catch (const std::exception& e) {
        SetLastError(std::string("Measure surface failed: ") + e.what());
        SetStatus(TrackerStatus::Idle);
        emit MeasurementCompleted(QString::fromStdString(pointName), false);
        return false;
    }
}

bool TrackerModule::MeasureMultiplePoints(const std::vector<std::string>& pointNames, 
                                          std::vector<MeasurePoint>& points)
{
    points.clear();
    
    for (const auto& name : pointNames) {
        MeasurePoint measuredPoint;
        if (!MeasureSinglePoint(name, measuredPoint)) {
            SetLastError("Failed to measure point: " + name);
            return false;
        }
        points.push_back(measuredPoint);
    }
    
    Log("Measured " + std::to_string(points.size()) + " points successfully");
    return true;
}

bool TrackerModule::GetPointPosition(const std::string& pointName, cv::Point3d& position)
{
    if (!m_isConnected) {
        SetLastError("Not connected");
        return false;
    }
    
    try {
        // 获取所有点信息
        std::vector<MeasurePoint> allPoints = GetAllPointsInfo();
        
        // 查找指定点
        for (const auto& pt : allPoints) {
            if (pt.pointName == pointName) {
                if (!pt.isValid) {
                    SetLastError("Point is not valid: " + pointName);
                    return false;
                }
                position = pt.position;
                return true;
            }
        }
        
        SetLastError("Point not found: " + pointName);
        return false;
    }
    catch (const std::exception& e) {
        SetLastError(std::string("Get point position failed: ") + e.what());
        return false;
    }
}

// ========== 点管理 ==========

bool TrackerModule::AddPoint(const std::string& pointName)
{
    if (!m_isConnected) {
        SetLastError("Not connected");
        return false;
    }
    
    if (!isRpcConnected()) {
        SetLastError("RPC not connected");
        return false;
    }
    
    try {
        std::string colName = "A";
        std::string groupName = "CalibrationPoints";
        
        // 添加点（需要XYZ坐标，这里使用默认值0,0,0）
        m_rpcClient->call("addPoint", colName, groupName, pointName, 0.0, 0.0, 0.0);
        
        Log("Added point: " + pointName);
        return true;
    }
    catch (const std::exception& e) {
        SetLastError(std::string("Add point failed: ") + e.what());
        return false;
    }
}

bool TrackerModule::DeletePoint(const std::string& pointName)
{
    if (!m_isConnected) {
        SetLastError("Not connected");
        return false;
    }
    
    if (!isRpcConnected()) {
        SetLastError("RPC not connected");
        return false;
    }
    
    try {
        std::string colName = "A";
        std::string groupName = "CalibrationPoints";
        
        // 删除点
        m_rpcClient->call("deletePoint", colName, groupName, pointName);
        
        Log("Deleted point: " + pointName);
        return true;
    }
    catch (const std::exception& e) {
        SetLastError(std::string("Delete point failed: ") + e.what());
        return false;
    }
}

std::vector<MeasurePoint> TrackerModule::GetAllPointsInfo()
{
    std::vector<MeasurePoint> points;
    
    if (!m_isConnected) {
        SetLastError("Not connected");
        return points;
    }
    
    if (!isRpcConnected()) {
        SetLastError("RPC not connected");
        return points;
    }
    
    try {
        std::string colName = "A";
        std::string groupName = "CalibrationPoints";
        
        // 获取所有点信息
        std::vector<RpcPoint> allRpcPoints = m_rpcClient->call("getAllPointInfo", colName, groupName).as<std::vector<RpcPoint>>();
        
        // 转换为MeasurePoint
        for (const auto& rpcPoint : allRpcPoints) {
            MeasurePoint point;
            point.pointName = rpcPoint.Name;
            point.position = cv::Point3d(rpcPoint.X, rpcPoint.Y, rpcPoint.Z);
            point.timestamp = 0;  // RPC不提供时间戳
            point.isValid = true;
            points.push_back(point);
        }
        
        Log("Retrieved " + std::to_string(points.size()) + " points");
        return points;
    }
    catch (const std::exception& e) {
        SetLastError(std::string("Get all points failed: ") + e.what());
        return points;
    }
}

// ========== 标定板测量 ==========

bool TrackerModule::MeasureBoardPose(const std::vector<std::string>& ballNames,
                                    CalibData::BoardPose& boardPose)
{
    if (ballNames.size() != 4) {
        SetLastError("Need exactly 4 ball names");
        return false;
    }
    
    Log("Measuring board pose from 4 target balls");
    
    // 测量四个靶球
    std::vector<MeasurePoint> measuredBalls;
    if (!MeasureMultiplePoints(ballNames, measuredBalls)) {
        return false;
    }
    
    // 提取靶球坐标
    std::vector<cv::Point3d> ballPositions;
    for (const auto& ball : measuredBalls) {
        if (!ball.isValid) {
            SetLastError("Invalid ball measurement: " + ball.pointName);
            return false;
        }
        ballPositions.push_back(ball.position);
    }
    
    // 靶球在标定板坐标系下的坐标（从DataTypes获取）
    CalibData::TargetBallPositions ballConfig;
    std::vector<cv::Point3f> ballPositionsInBoard = ballConfig.toVector();
    
    // 计算标定板位姿
    return CalculateBoardPoseFromBalls(ballPositions, ballPositionsInBoard, boardPose);
}

bool TrackerModule::CalculateBoardPoseFromBalls(const std::vector<cv::Point3d>& ballPositions,
                                                const std::vector<cv::Point3f>& ballPositionsInBoard,
                                                CalibData::BoardPose& boardPose)
{
    // 1. 参数检查
    if (ballPositions.size() != 4 || ballPositionsInBoard.size() != 4) {
        SetLastError("Need exactly 4 ball positions");
        return false;
    }
    
    // 2. RPC连接检查
    if (!isRpcConnected()) {
        SetLastError("RPC not connected");
        return false;
    }
    
    try {
        // 3. 准备靶球名称（与测量时使用的名称一致）
        std::vector<std::string> ballNames = {"Ball1", "Ball2", "Ball3", "Ball4"};
        
        // 4. 创建临时点组存放标定板坐标系下的靶球坐标
        std::string colName = m_config.collectionName;
        std::string tempBoardGroup = "tempBoardCalibGroup";
        
        Log("Creating temporary board reference group");
        DeleteGroup(colName, tempBoardGroup);  // 清理旧数据
        
        if (!CreateGroupByPoints(ballPositionsInBoard, ballNames, colName, tempBoardGroup)) {
            SetLastError("Failed to create board reference group");
            return false;
        }
        
        // 5. 获取实测靶球点组名（在测量时已添加到CalibrationPoints）
        std::string actualBallGroup = "CalibrationPoints";
        
        // 6. 调用ME的最佳拟合RPC接口计算变换矩阵
        // 注意：ME参数顺序为 (refCol, refGroup, actualCol, actualGroup)
        // 返回：将actual变换到ref的矩阵，即 T_ref_actual
        Log("Calling calculateTransformMatrix RPC");
        TransformResult transResult = m_rpcClient->call("calculateTransformMatrix",
            colName, tempBoardGroup,      // 参考点组（标定板理论坐标）
            colName, actualBallGroup      // 实测点组（跟踪仪测量坐标）
        ).as<TransformResult>();
        // ME返回的是 T_B_T（标定板←跟踪仪），需要求逆得到 T_T_B（跟踪仪→标定板）
        
        // 7. 清理临时点组
        DeleteGroup(colName, tempBoardGroup);
        
        // 8. 解析TransformResult，获取4×4齐次变换矩阵 T_B_T
        cv::Mat T_B_T_raw;
        if (!ParseTransformResult(transResult, T_B_T_raw)) {
            SetLastError("Failed to parse transform result");
            return false;
        }
        
        // (调试日志已简化 - ME返回的原始矩阵格式为行优先，平移在第4行)
        
        // 9. ME返回的矩阵格式：平移在第4行（行优先）
        // 需要转置才能得到OpenCV格式（列优先）
        // T_B_T (Board <- Tracker): 将跟踪仪坐标系下的点变换到标定板坐标系
        cv::Mat T_B_T = T_B_T_raw.t();  // 转置
        
        // (调试日志已简化 - 转置后的矩阵T_B_T)
        
        // 10. 求逆得到 T_T_B (Tracker → Board)
        cv::Mat T_T_B_from_ME = T_B_T.inv();
        
        // (调试日志已简化 - 最终的T_T_B矩阵)
        
        // 11. 使用ME的结果
        boardPose.T = T_T_B_from_ME;
        Log("Using T_T_B from ME best-fit transform");
        
        // 12. 从 T_T_B 提取旋转矩阵和平移向量
        boardPose.R = boardPose.T(cv::Rect(0, 0, 3, 3)).clone();
        boardPose.tvec = boardPose.T(cv::Rect(3, 0, 1, 3)).clone();
        
        // 13. 转换为旋转向量
        cv::Rodrigues(boardPose.R, boardPose.rvec);
        
        Log("Board pose calculated successfully using ME calculateTransformMatrix");
        return true;
    }
    catch (const std::exception& e) {
        SetLastError(std::string("Calculate board pose failed: ") + e.what());
        DeleteGroup(m_config.collectionName, "tempBoardCalibGroup");  // 异常时也要清理
        return false;
    }
}

// ========== 错误处理 ==========

std::string TrackerModule::GetLastError() const
{
    return m_lastError;
}

void TrackerModule::SetLastError(const std::string& error)
{
    m_lastError = error;
    qDebug() << "[TrackerModule Error]" << error.c_str();
    emit ErrorOccurred(QString::fromStdString(error));
}

void TrackerModule::SetStatus(TrackerStatus status)
{
    if (m_status != status) {
        m_status = status;
        emit StatusChanged(status);
    }
}

void TrackerModule::Log(const std::string& message)
{
    QString timestamp = QDateTime::currentDateTime().toString("yyyy-MM-dd hh:mm:ss.zzz");
    QString logMsg = timestamp + ": " + QString::fromStdString(message);
    
    qDebug() << "[TrackerModule]" << message.c_str();
    emit LogMessage(logMsg);
}

// ========== RPC辅助方法 ==========

std::string TrackerModule::toStdString(const QString& data)
{
    return std::string(data.toLocal8Bit().data());
}

QString TrackerModule::fromStdString(const std::string& data)
{
    return QString::fromLocal8Bit(data.data());
}

bool TrackerModule::isRpcConnected() const
{
    if (m_rpcClient == nullptr) return false;
    try {
        return (m_rpcClient->get_connection_state() == rpc::client::connection_state::connected);
    }
    catch(...){
        return false;
    }
}

bool TrackerModule::isInstruConnected(const std::string& colName, const std::string& instruName)
{
    if (!isRpcConnected()) return false;
    if (!m_rpcClient->call("isHasInstrument", colName, instruName).as<bool>())
        return false;
    return m_rpcClient->call("isInstrumentConnected", colName, instruName).as<bool>();
}

// ========== ME点组管理辅助方法 ==========

bool TrackerModule::CreateGroupByPoints(const std::vector<cv::Point3f>& points,
                                       const std::vector<std::string>& pointNames,
                                       const std::string& colName,
                                       const std::string& groupName)
{
    if (points.size() != pointNames.size() || points.empty()) {
        SetLastError("Points and names size mismatch or empty");
        return false;
    }
    
    if (!isRpcConnected()) {
        SetLastError("RPC not connected");
        return false;
    }
    
    try {
        // 转换为RpcPoint格式
        std::vector<RpcPoint> rpcPoints;
        for (size_t i = 0; i < points.size(); i++) {
            RpcPoint pt;
            pt.Name = pointNames[i];
            pt.X = points[i].x;
            pt.Y = points[i].y;
            pt.Z = points[i].z;
            rpcPoints.push_back(pt);
        }
        
        // 调用RPC接口添加点到点组
        m_rpcClient->call("addPoints", colName, groupName, rpcPoints);
        
        Log("Created group '" + groupName + "' with " + std::to_string(points.size()) + " points");
        return true;
    }
    catch (const std::exception& e) {
        SetLastError(std::string("CreateGroupByPoints failed: ") + e.what());
        return false;
    }
}

bool TrackerModule::DeleteGroup(const std::string& colName, const std::string& groupName)
{
    if (colName.empty() || groupName.empty()) {
        return true;  // 空名称，无需删除
    }
    
    if (!isRpcConnected()) {
        return false;
    }
    
    try {
        // 先检查点组是否存在
        bool hasGroup = m_rpcClient->call("isHasGroup", colName, groupName).as<bool>();
        
        if (hasGroup) {
            m_rpcClient->call("deleteGroup", colName, groupName);
            Log("Deleted group: " + groupName);
        }
        
        return true;
    }
    catch (const std::exception& e) {
        Log("DeleteGroup warning: " + std::string(e.what()));
        return true;  // 删除失败不算严重错误
    }
}

bool TrackerModule::ParseTransformResult(const TransformResult& transResult, cv::Mat& T)
{
    try {
        // TransformResult.TransformMatrix 格式: "r11,r12,r13,tx;r21,r22,r23,ty;r31,r32,r33,tz;0,0,0,1"
        std::string matrixStr = transResult.TransformMatrix;
        
        if (matrixStr.empty()) {
            SetLastError("Empty transform matrix");
            return false;
        }
        
        // 创建4×4齐次变换矩阵
        T = cv::Mat::eye(4, 4, CV_64F);
        
        // 分割行（用';'分隔）
        std::vector<std::string> rows;
        std::stringstream ss(matrixStr);
        std::string row;
        while (std::getline(ss, row, ';')) {
            rows.push_back(row);
        }
        
        if (rows.size() != 4) {
            SetLastError("Invalid matrix format: expected 4 rows, got " + std::to_string(rows.size()));
            return false;
        }
        
        // 解析每一行
        for (int i = 0; i < 4; i++) {
            std::vector<std::string> cols;
            std::stringstream rowStream(rows[i]);
            std::string col;
            while (std::getline(rowStream, col, ',')) {
                cols.push_back(col);
            }
            
            if (cols.size() != 4) {
                SetLastError("Invalid matrix format: expected 4 columns in row " + std::to_string(i) + 
                           ", got " + std::to_string(cols.size()));
                return false;
            }
            
            // 填充矩阵
            for (int j = 0; j < 4; j++) {
                T.at<double>(i, j) = std::stod(cols[j]);
            }
        }
        
        Log("Transform matrix parsed successfully");
        Log("Scale factor: " + std::to_string(transResult.Scale));
        
        return true;
    }
    catch (const std::exception& e) {
        SetLastError(std::string("ParseTransformResult failed: ") + e.what());
        return false;
    }
}

// ========== Kabsch算法：计算3D-3D刚体变换 ==========

bool TrackerModule::Compute3DTransform(const std::vector<cv::Point3f>& srcPoints,
                                      const std::vector<cv::Point3f>& dstPoints,
                                      cv::Mat& R, cv::Mat& t)
{
    if (srcPoints.size() != dstPoints.size() || srcPoints.size() < 3) {
        SetLastError("Need at least 3 point correspondences");
        return false;
    }
    
    int n = (int)srcPoints.size();
    
    // 1. 计算质心
    cv::Point3f srcCentroid(0, 0, 0);
    cv::Point3f dstCentroid(0, 0, 0);
    
    for (int i = 0; i < n; i++) {
        srcCentroid += srcPoints[i];
        dstCentroid += dstPoints[i];
    }
    srcCentroid.x /= n;
    srcCentroid.y /= n;
    srcCentroid.z /= n;
    dstCentroid.x /= n;
    dstCentroid.y /= n;
    dstCentroid.z /= n;
    
    // 2. 去质心
    std::vector<cv::Point3f> srcCentered(n);
    std::vector<cv::Point3f> dstCentered(n);
    
    for (int i = 0; i < n; i++) {
        srcCentered[i] = srcPoints[i] - srcCentroid;
        dstCentered[i] = dstPoints[i] - dstCentroid;
    }
    
    // 3. 构建相关矩阵 H = Σ(src_i * dst_i^T)
    cv::Mat H = cv::Mat::zeros(3, 3, CV_64F);
    
    for (int i = 0; i < n; i++) {
        cv::Mat src = (cv::Mat_<double>(3, 1) << srcCentered[i].x, srcCentered[i].y, srcCentered[i].z);
        cv::Mat dst = (cv::Mat_<double>(1, 3) << dstCentered[i].x, dstCentered[i].y, dstCentered[i].z);
        H += src * dst;
    }
    
    // 4. SVD分解
    cv::Mat w, u, vt;
    cv::SVD::compute(H, w, u, vt, cv::SVD::FULL_UV);
    
    // 5. 计算旋转矩阵 R = V * U^T
    R = vt.t() * u.t();
    
    // 6. 处理反射情况（det(R) < 0）
    if (cv::determinant(R) < 0) {
        vt.at<double>(2, 0) *= -1;
        vt.at<double>(2, 1) *= -1;
        vt.at<double>(2, 2) *= -1;
        R = vt.t() * u.t();
    }
    
    // 7. 计算平移向量 t = dst_centroid - R * src_centroid
    cv::Mat srcCentroidMat = (cv::Mat_<double>(3, 1) << srcCentroid.x, srcCentroid.y, srcCentroid.z);
    cv::Mat dstCentroidMat = (cv::Mat_<double>(3, 1) << dstCentroid.x, dstCentroid.y, dstCentroid.z);
    t = dstCentroidMat - R * srcCentroidMat;
    
    // 8. 验证变换精度
    double totalError = 0.0;
    for (int i = 0; i < n; i++) {
        cv::Mat srcPt = (cv::Mat_<double>(3, 1) << srcPoints[i].x, srcPoints[i].y, srcPoints[i].z);
        cv::Mat transformed = R * srcPt + t;
        
        double dx = transformed.at<double>(0) - dstPoints[i].x;
        double dy = transformed.at<double>(1) - dstPoints[i].y;
        double dz = transformed.at<double>(2) - dstPoints[i].z;
        double error = std::sqrt(dx*dx + dy*dy + dz*dz);
        totalError += error;
    }
    double avgError = totalError / n;
    
    Log("Kabsch algorithm: average fitting error = " + std::to_string(avgError) + " mm");
    
    return true;
}

} // namespace Hardware

