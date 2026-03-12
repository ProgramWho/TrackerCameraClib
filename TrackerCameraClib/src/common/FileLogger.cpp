#pragma once
#pragma execution_character_set("utf-8")

#include "common/FileLogger.h"
#include <QMutexLocker>

namespace Common {

FileLogger::FileLogger()
    : m_initialized(false)
{
}

FileLogger::~FileLogger()
{
    Close();
}

FileLogger& FileLogger::Instance()
{
    static FileLogger instance;
    return instance;
}

bool FileLogger::Initialize(const QString& logDir)
{
    QMutexLocker locker(&m_mutex);
    
    // 如果已经初始化，先关闭
    if (m_initialized) {
        if (m_logFile.isOpen()) {
            m_logStream.flush();
            m_logFile.close();
        }
    }
    
    // 创建日志目录
    QDir dir;
    if (!dir.exists(logDir)) {
        if (!dir.mkpath(logDir)) {
            return false;
        }
    }
    
    // 生成日志文件名（包含日期时间）
    QString timestamp = QDateTime::currentDateTime().toString("yyyyMMdd_hhmmss");
    m_logFilePath = QString("%1/log_%2.txt").arg(logDir).arg(timestamp);
    
    // 打开日志文件
    m_logFile.setFileName(m_logFilePath);
    if (!m_logFile.open(QIODevice::WriteOnly | QIODevice::Text | QIODevice::Append)) {
        return false;
    }
    
    m_logStream.setDevice(&m_logFile);
    m_logStream.setCodec("UTF-8");  // 设置UTF-8编码
    
    m_initialized = true;
    
    // 写入日志头
    m_logStream << "========================================" << Qt::endl;
    m_logStream << "TrackerCameraClib Log File" << Qt::endl;
    m_logStream << "Started at: " << QDateTime::currentDateTime().toString("yyyy-MM-dd hh:mm:ss") << Qt::endl;
    m_logStream << "========================================" << Qt::endl << Qt::endl;
    m_logStream.flush();
    
    return true;
}

void FileLogger::Log(const QString& level, const QString& module, const QString& message)
{
    if (!m_initialized) {
        return;
    }
    
    QMutexLocker locker(&m_mutex);
    
    QString timestamp = QDateTime::currentDateTime().toString("yyyy-MM-dd hh:mm:ss.zzz");
    m_logStream << QString("[%1] [%2] [%3] %4")
        .arg(timestamp)
        .arg(level)
        .arg(module)
        .arg(message) << Qt::endl;
    m_logStream.flush();
}

void FileLogger::Info(const QString& module, const QString& message)
{
    Log("INFO", module, message);
}

void FileLogger::Debug(const QString& module, const QString& message)
{
    Log("DEBUG", module, message);
}

void FileLogger::Warning(const QString& module, const QString& message)
{
    Log("WARNING", module, message);
}

void FileLogger::Error(const QString& module, const QString& message)
{
    Log("ERROR", module, message);
}

void FileLogger::Close()
{
    QMutexLocker locker(&m_mutex);
    
    if (m_initialized && m_logFile.isOpen()) {
        m_logStream << Qt::endl << "========================================" << Qt::endl;
        m_logStream << "Log closed at: " << QDateTime::currentDateTime().toString("yyyy-MM-dd hh:mm:ss") << Qt::endl;
        m_logStream << "========================================" << Qt::endl;
        m_logStream.flush();
        m_logFile.close();
    }
    
    m_initialized = false;
}

} // namespace Common

