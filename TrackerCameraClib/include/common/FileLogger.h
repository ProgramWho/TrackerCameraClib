#pragma once
#pragma execution_character_set("utf-8")

#include <QString>
#include <QFile>
#include <QTextStream>
#include <QDateTime>
#include <QDir>
#include <QMutex>

namespace Common {

/**
 * @brief 文件日志类
 * 
 * 将详细的日志信息保存到文件，UI只显示关键信息
 */
class FileLogger
{
public:
    static FileLogger& Instance();
    
    /**
     * @brief 初始化日志文件
     * @param logDir 日志目录
     * @return 是否成功
     */
    bool Initialize(const QString& logDir = "data/logs");
    
    /**
     * @brief 写入日志
     * @param level 日志级别 (INFO, DEBUG, WARNING, ERROR)
     * @param module 模块名称
     * @param message 日志消息
     */
    void Log(const QString& level, const QString& module, const QString& message);
    
    /**
     * @brief 写入信息日志
     */
    void Info(const QString& module, const QString& message);
    
    /**
     * @brief 写入调试日志
     */
    void Debug(const QString& module, const QString& message);
    
    /**
     * @brief 写入警告日志
     */
    void Warning(const QString& module, const QString& message);
    
    /**
     * @brief 写入错误日志
     */
    void Error(const QString& module, const QString& message);
    
    /**
     * @brief 关闭日志文件
     */
    void Close();
    
    /**
     * @brief 获取当前日志文件路径
     */
    QString GetLogFilePath() const { return m_logFilePath; }

private:
    FileLogger();
    ~FileLogger();
    FileLogger(const FileLogger&) = delete;
    FileLogger& operator=(const FileLogger&) = delete;
    
    QString m_logFilePath;
    QFile m_logFile;
    QTextStream m_logStream;
    QMutex m_mutex;
    bool m_initialized;
};

} // namespace Common

