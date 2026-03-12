#pragma once
#pragma execution_character_set("utf-8")

#include "CornerPositioningWidget.h"
#include "ui_CornerPositioningWidget.h"
#include <QMessageBox>
#include <QFileDialog>
#include <QTextStream>
#include <QDateTime>

namespace Experiment {

CornerPositioningWidget::CornerPositioningWidget(
    Hardware::CameraModule* camera,
    Hardware::TrackerModule* tracker,
    Calibration::CalibrationModule* calibration,
    QWidget* parent)
    : QWidget(parent)
    , ui(new Ui::CornerPositioningWidget)
    , m_camera(camera)
    , m_tracker(tracker)
    , m_calibration(calibration)
    , m_experiment(nullptr)
{
    ui->setupUi(this);
    
    // 创建实验对象
    m_experiment = new CornerPositioningExperiment(camera, tracker, calibration, this);
    
    // 连接信号
    connect(m_experiment, &CornerPositioningExperiment::ExperimentStarted,
            this, &CornerPositioningWidget::onExperimentStarted);
    connect(m_experiment, &CornerPositioningExperiment::IterationStarted,
            this, &CornerPositioningWidget::onIterationStarted);
    connect(m_experiment, &CornerPositioningExperiment::IterationCompleted,
            this, &CornerPositioningWidget::onIterationCompleted);
    connect(m_experiment, &CornerPositioningExperiment::ExperimentFinished,
            this, &CornerPositioningWidget::onExperimentFinished);
    connect(m_experiment, &CornerPositioningExperiment::LogMessage,
            this, &CornerPositioningWidget::onLogMessage);
    connect(m_experiment, &CornerPositioningExperiment::ImageUpdated,
            this, &CornerPositioningWidget::onImageUpdated);
    connect(m_experiment, &CornerPositioningExperiment::StatusUpdated,
            this, &CornerPositioningWidget::onStatusUpdated);
    
    // 创建定时器
    m_updateTimer = new QTimer(this);
    connect(m_updateTimer, &QTimer::timeout, this, &CornerPositioningWidget::onTimerUpdate);
    
    // 初始化UI
    InitializeUI();
    
    qDebug() << "[CornerPositioningWidget] Widget created";
}

CornerPositioningWidget::~CornerPositioningWidget()
{
    if (m_experiment && m_experiment->IsRunning()) {
        m_experiment->StopExperiment();
    }
    delete ui;
    qDebug() << "[CornerPositioningWidget] Widget destroyed";
}

void CornerPositioningWidget::SetHandEyeResult(const CalibData::HandEyeResult& handEye)
{
    if (m_experiment) {
        m_experiment->SetHandEyeResult(handEye);
        AppendLog("手眼标定结果已加载");
    }
}

void CornerPositioningWidget::InitializeUI()
{
    // 初始化目标角点下拉框
    InitializeCornerComboBox();
    
    // 设置像素阈值默认值
    ui->comboThreshold->setCurrentIndex(1);  // 2 px (推荐)
    
    // 初始状态
    UpdateUIState(false);
}

void CornerPositioningWidget::InitializeCornerComboBox()
{
    ui->comboTargetCorner->clear();
    
    if (!m_calibration) {
        return;
    }
    
    auto config = m_calibration->GetChessboardConfig();
    int totalCorners = config.rows * config.cols;
    
    // 添加角点选项
    for (int i = 0; i < totalCorners; i++) {
        int row = i / config.cols;
        int col = i % config.cols;
        
        QString cornerName;
        if (i == 0) {
            cornerName = QString("左上角点 (%1,%2) [索引=%3]").arg(row).arg(col).arg(i);
        } else if (i == config.cols - 1) {
            cornerName = QString("右上角点 (%1,%2) [索引=%3]").arg(row).arg(col).arg(i);
        } else if (i == totalCorners - config.cols) {
            cornerName = QString("左下角点 (%1,%2) [索引=%3]").arg(row).arg(col).arg(i);
        } else if (i == totalCorners - 1) {
            cornerName = QString("右下角点 (%1,%2) [索引=%3]").arg(row).arg(col).arg(i);
        } else {
            cornerName = QString("角点 (%1,%2) [索引=%3]").arg(row).arg(col).arg(i);
        }
        
        ui->comboTargetCorner->addItem(cornerName, i);
    }
}

ExperimentConfig CornerPositioningWidget::GetConfigFromUI()
{
    ExperimentConfig config;
    
    // 目标角点
    config.targetCornerIndex = ui->comboTargetCorner->currentData().toInt();
    config.targetCornerName = ui->comboTargetCorner->currentText();
    
    // 像素阈值
    QStringList thresholds = {"1", "2", "3", "5"};
    int thresholdIndex = ui->comboThreshold->currentIndex();
    if (thresholdIndex >= 0 && thresholdIndex < thresholds.size()) {
        config.pixelThreshold = thresholds[thresholdIndex].toFloat();
    }
    
    // 最大迭代
    config.maxIterations = ui->spinMaxIter->value();
    
    // 平面点距离
    config.planePointDistance = static_cast<float>(ui->spinPlaneDistance->value());
    
    // 保存选项
    config.saveImages = ui->checkSaveImages->isChecked();
    config.saveDebugInfo = ui->checkSaveDebug->isChecked();
    
    return config;
}

void CornerPositioningWidget::UpdateUIState(bool isRunning)
{
    // 配置区域
    ui->groupConfig->setEnabled(!isRunning);
    
    // 控制按钮
    ui->btnStart->setEnabled(!isRunning);
    ui->btnStop->setEnabled(isRunning);
    ui->btnViewResult->setEnabled(!isRunning);
    ui->btnExportReport->setEnabled(!isRunning);
}

void CornerPositioningWidget::AppendLog(const QString& message)
{
    QString timestamp = QDateTime::currentDateTime().toString("HH:mm:ss");
    QString logMessage = QString("[%1] %2").arg(timestamp).arg(message);
    ui->textLog->append(logMessage);
    
    // 自动滚动到底部
    QTextCursor cursor = ui->textLog->textCursor();
    cursor.movePosition(QTextCursor::End);
    ui->textLog->setTextCursor(cursor);
}

void CornerPositioningWidget::on_btnStart_clicked()
{
    // 检查硬件连接
    if (!m_camera || !m_camera->IsConnected()) {
        QMessageBox::warning(this, "警告", "相机未连接！");
        return;
    }
    
    if (!m_tracker || !m_tracker->IsConnected()) {
        QMessageBox::warning(this, "警告", "跟踪仪未连接！");
        return;
    }
    
    if (!m_calibration || !m_calibration->IsIntrinsicsCalibrated()) {
        QMessageBox::warning(this, "警告", "相机内参未标定！");
        return;
    }
    
    // 显示实验说明
    QMessageBox::information(this, "实验说明",
        "角点定位实验流程：\n\n"
        "1. 确保标定板稳定放置在相机视野内\n"
        "2. 将激光移动到随机位置（保证在视野内）\n"
        "3. 点击\"确定\"开始实验\n"
        "4. 实验过程中，系统会自动：\n"
        "   - 检测棋盘格和激光红点\n"
        "   - 选择4个平面标定点\n"
        "   - 提示您手动将激光打到这4个点\n"
        "   - 在ME软件中确认测量\n"
        "   - 拟合平面并计算目标3D坐标\n"
        "   - 驱动激光指向目标角点\n"
        "5. 重复迭代直到收敛或达到最大迭代次数\n\n"
        "注意：\n"
        "- 每次迭代都会重新拟合平面（适应曲面）\n"
        "- 请按照日志提示操作\n"
        "- 可随时点击\"停止\"按钮终止实验");
    
    // 获取配置
    ExperimentConfig config = GetConfigFromUI();
    m_experiment->SetConfig(config);
    
    // 清空日志
    ui->textLog->clear();
    
    // 重置状态显示
    ui->labelStatus->setText("实验开始");
    ui->labelIter->setText(QString("0 / %1").arg(config.maxIterations));
    ui->labelError->setText("-- px");
    ui->labelTime->setText("--");
    
    // 启动定时器
    m_elapsedTimer.start();
    m_updateTimer->start(100);  // 100ms更新一次
    
    // 更新UI状态
    UpdateUIState(true);
    
    // 开始实验
    m_experiment->StartExperiment();
}

void CornerPositioningWidget::on_btnStop_clicked()
{
    if (m_experiment && m_experiment->IsRunning()) {
        m_experiment->StopExperiment();
        AppendLog("用户请求停止实验");
    }
}

void CornerPositioningWidget::on_btnViewResult_clicked()
{
    ShowResultDialog();
}

void CornerPositioningWidget::on_btnExportReport_clicked()
{
    ExportReport();
}

void CornerPositioningWidget::onExperimentStarted()
{
    AppendLog("========== 实验开始 ==========");
}

void CornerPositioningWidget::onIterationStarted(int iteration)
{
    auto config = m_experiment->GetConfig();
    ui->labelIter->setText(QString("%1 / %2").arg(iteration + 1).arg(config.maxIterations));
}

void CornerPositioningWidget::onIterationCompleted(int iteration, float pixelError)
{
    ui->labelError->setText(QString("%1 px").arg(pixelError, 0, 'f', 2));
    
    // 检查是否收敛
    auto config = m_experiment->GetConfig();
    if (pixelError < config.pixelThreshold) {
        ui->labelError->setStyleSheet("color: green; font-weight: bold;");
    } else {
        ui->labelError->setStyleSheet("color: orange;");
    }
}

void CornerPositioningWidget::onExperimentFinished(bool success)
{
    // 停止定时器
    m_updateTimer->stop();
    
    // 更新UI状态
    UpdateUIState(false);
    
    // 获取结果
    auto result = m_experiment->GetResult();
    
    // 更新状态显示
    if (success) {
        ui->labelStatus->setText("✓ 实验成功");
        ui->labelStatus->setStyleSheet("color: green; font-weight: bold;");
    } else {
        ui->labelStatus->setText("✗ 实验失败");
        ui->labelStatus->setStyleSheet("color: red; font-weight: bold;");
    }
    
    ui->labelIter->setText(QString("%1 / %2")
        .arg(result.totalIterations)
        .arg(m_experiment->GetConfig().maxIterations));
    
    ui->labelError->setText(QString("%1 px").arg(result.finalPixelError, 0, 'f', 2));
    
    ui->labelTime->setText(QString("%1 秒").arg(result.totalTime, 0, 'f', 1));
    
    AppendLog("========== 实验结束 ==========");
    AppendLog(QString("总耗时: %1 秒").arg(result.totalTime, 0, 'f', 2));
    AppendLog(QString("总迭代: %1 次").arg(result.totalIterations));
    AppendLog(QString("最终误差: %1 px").arg(result.finalPixelError, 0, 'f', 2));
    AppendLog(QString("结果: %1").arg(success ? "✓ 成功" : "✗ 失败"));
    
    // 显示结果对话框
    if (success) {
        QMessageBox::information(this, "实验成功",
            QString("角点定位实验成功完成！\n\n"
                   "总迭代次数: %1\n"
                   "最终像素误差: %2 px\n"
                   "总耗时: %3 秒\n"
                   "平均迭代时间: %4 秒\n"
                   "平均平面RMS: %5 mm")
            .arg(result.totalIterations)
            .arg(result.finalPixelError, 0, 'f', 2)
            .arg(result.totalTime, 0, 'f', 2)
            .arg(result.averageIterationTime, 0, 'f', 2)
            .arg(result.averagePlaneRMS, 0, 'f', 3));
    } else {
        QMessageBox::warning(this, "实验失败",
            QString("角点定位实验失败！\n\n"
                   "错误信息: %1\n"
                   "已完成迭代: %2\n"
                   "总耗时: %3 秒")
            .arg(result.errorMessage)
            .arg(result.totalIterations)
            .arg(result.totalTime, 0, 'f', 2));
    }
}

void CornerPositioningWidget::onLogMessage(const QString& message)
{
    AppendLog(message);
}

void CornerPositioningWidget::onImageUpdated(const QImage& image)
{
    if (image.isNull()) {
        return;
    }
    
    // 缩放图像以适应显示区域
    QPixmap pixmap = QPixmap::fromImage(image);
    QPixmap scaledPixmap = pixmap.scaled(
        ui->labelImage->size(),
        Qt::KeepAspectRatio,
        Qt::SmoothTransformation
    );
    
    ui->labelImage->setPixmap(scaledPixmap);
}

void CornerPositioningWidget::onStatusUpdated(const QString& status)
{
    ui->labelStatus->setText(status);
}

void CornerPositioningWidget::onTimerUpdate()
{
    // 更新耗时显示
    double elapsed = m_elapsedTimer.elapsed() / 1000.0;
    ui->labelTime->setText(QString("%1 秒").arg(elapsed, 0, 'f', 1));
}

void CornerPositioningWidget::ShowResultDialog()
{
    auto result = m_experiment->GetResult();
    
    if (result.totalIterations == 0) {
        QMessageBox::information(this, "提示", "尚未进行实验");
        return;
    }
    
    QString resultText;
    resultText += QString("实验ID: %1\n\n").arg(result.experimentId);
    resultText += QString("开始时间: %1\n").arg(result.startTime.toString("yyyy-MM-dd HH:mm:ss"));
    resultText += QString("结束时间: %1\n").arg(result.endTime.toString("yyyy-MM-dd HH:mm:ss"));
    resultText += QString("总耗时: %1 秒\n\n").arg(result.totalTime, 0, 'f', 2);
    
    resultText += QString("结果: %1\n").arg(result.success ? "✓ 成功" : "✗ 失败");
    if (!result.success && !result.errorMessage.isEmpty()) {
        resultText += QString("错误信息: %1\n").arg(result.errorMessage);
    }
    resultText += "\n";
    
    resultText += QString("总迭代次数: %1\n").arg(result.totalIterations);
    resultText += QString("最终像素误差: %1 px\n").arg(result.finalPixelError, 0, 'f', 2);
    resultText += QString("平均迭代时间: %1 秒\n").arg(result.averageIterationTime, 0, 'f', 2);
    resultText += QString("平均平面RMS: %1 mm\n\n").arg(result.averagePlaneRMS, 0, 'f', 3);
    
    resultText += QString("目标角点像素: (%.1f, %.1f)\n")
        .arg(result.targetPixel.x).arg(result.targetPixel.y);
    resultText += QString("最终激光像素: (%.1f, %.1f)\n")
        .arg(result.finalLaserPixel.x).arg(result.finalLaserPixel.y);
    resultText += QString("目标3D坐标: (%.3f, %.3f, %.3f) mm\n")
        .arg(result.targetPoint3D.x).arg(result.targetPoint3D.y).arg(result.targetPoint3D.z);
    
    if (!result.errorHistory.empty()) {
        resultText += "\n误差历史:\n";
        for (size_t i = 0; i < result.errorHistory.size(); i++) {
            resultText += QString("  迭代%1: %2 px\n")
                .arg(i + 1).arg(result.errorHistory[i], 0, 'f', 2);
        }
    }
    
    QMessageBox msgBox(this);
    msgBox.setWindowTitle("实验结果");
    msgBox.setText(resultText);
    msgBox.setStandardButtons(QMessageBox::Ok);
    msgBox.exec();
}

void CornerPositioningWidget::ExportReport()
{
    auto result = m_experiment->GetResult();
    
    if (result.totalIterations == 0) {
        QMessageBox::information(this, "提示", "尚未进行实验");
        return;
    }
    
    QString fileName = QFileDialog::getSaveFileName(
        this,
        "导出实验报告",
        QString("实验报告_%1.txt").arg(result.experimentId),
        "文本文件 (*.txt);;所有文件 (*.*)"
    );
    
    if (fileName.isEmpty()) {
        return;
    }
    
    QFile file(fileName);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) {
        QMessageBox::warning(this, "错误", "无法创建文件！");
        return;
    }
    
    QTextStream out(&file);
    out.setCodec("UTF-8");
    
    // 写入报告
    out << "========================================\n";
    out << "角点定位实验报告\n";
    out << "========================================\n\n";
    
    out << "实验ID: " << result.experimentId << "\n";
    out << "开始时间: " << result.startTime.toString("yyyy-MM-dd HH:mm:ss") << "\n";
    out << "结束时间: " << result.endTime.toString("yyyy-MM-dd HH:mm:ss") << "\n";
    out << "总耗时: " << QString::number(result.totalTime, 'f', 2) << " 秒\n\n";
    
    out << "实验配置:\n";
    auto config = m_experiment->GetConfig();
    out << "  目标角点: " << config.targetCornerName << "\n";
    out << "  像素阈值: " << config.pixelThreshold << " px\n";
    out << "  最大迭代: " << config.maxIterations << "\n";
    out << "  平面点距离: " << config.planePointDistance << " mm\n\n";
    
    out << "实验结果:\n";
    out << "  状态: " << (result.success ? "成功" : "失败") << "\n";
    if (!result.success && !result.errorMessage.isEmpty()) {
        out << "  错误信息: " << result.errorMessage << "\n";
    }
    out << "  总迭代次数: " << result.totalIterations << "\n";
    out << "  最终像素误差: " << QString::number(result.finalPixelError, 'f', 2) << " px\n";
    out << "  平均迭代时间: " << QString::number(result.averageIterationTime, 'f', 2) << " 秒\n";
    out << "  平均平面RMS: " << QString::number(result.averagePlaneRMS, 'f', 3) << " mm\n\n";
    
    out << "目标信息:\n";
    out << "  目标角点像素: (" << result.targetPixel.x << ", " << result.targetPixel.y << ")\n";
    out << "  最终激光像素: (" << result.finalLaserPixel.x << ", " << result.finalLaserPixel.y << ")\n";
    out << "  目标3D坐标: (" << result.targetPoint3D.x << ", " 
        << result.targetPoint3D.y << ", " << result.targetPoint3D.z << ") mm\n\n";
    
    if (!result.errorHistory.empty()) {
        out << "误差历史:\n";
        for (size_t i = 0; i < result.errorHistory.size(); i++) {
            out << "  迭代" << (i + 1) << ": " 
                << QString::number(result.errorHistory[i], 'f', 2) << " px\n";
        }
        out << "\n";
    }
    
    if (!result.iterations.empty()) {
        out << "详细迭代记录:\n";
        for (const auto& iter : result.iterations) {
            out << "----------------------------------------\n";
            out << "迭代 " << iter.iteration << ":\n";
            out << "  时间戳: " << QString::number(iter.timestamp, 'f', 2) << " 秒\n";
            out << "  状态: " << iter.statusMessage << "\n";
            out << "  像素误差: " << QString::number(iter.pixelErrorNorm, 'f', 2) << " px\n";
            if (iter.planeResult.success) {
                out << "  平面RMS: " << QString::number(iter.planeResult.rmsError, 'f', 3) << " mm\n";
            }
            out << "\n";
        }
    }
    
    out << "========================================\n";
    out << "报告生成时间: " << QDateTime::currentDateTime().toString("yyyy-MM-dd HH:mm:ss") << "\n";
    out << "========================================\n";
    
    file.close();
    
    QMessageBox::information(this, "成功", 
        QString("实验报告已导出至:\n%1").arg(fileName));
}

} // namespace Experiment

