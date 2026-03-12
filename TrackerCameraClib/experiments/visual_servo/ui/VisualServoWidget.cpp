#pragma execution_character_set("utf-8")

#include "VisualServoWidget.h"
#include "ui_VisualServoWidget.h"
#include <QThread>

namespace VisualServo {

VisualServoWidget::VisualServoWidget(
    Hardware::CameraModule* camera,
    Hardware::TrackerModule* tracker,
    QWidget* parent)
    : QWidget(parent)
    , ui(new Ui::VisualServoWidget)
    , m_camera(camera)
    , m_tracker(tracker)
    , m_waitingForClick(false)
    , m_maxIterations(30)
    , m_pixelThreshold(2.0f)
{
    ui->setupUi(this);
    
    // 创建实验对象
    m_experiment = new VisualServoExperiment(camera, tracker, this);
    
    // 连接信号：实验 → 插件窗口
    connect(m_experiment, &VisualServoExperiment::IterationCompleted,
            this, &VisualServoWidget::onIterationCompleted);
    connect(m_experiment, &VisualServoExperiment::ExperimentFinished,
            this, &VisualServoWidget::onExperimentFinished);
    connect(m_experiment, &VisualServoExperiment::LogMessage,
            this, &VisualServoWidget::onLogMessage);
    
    // 连接信号：实验 → 主窗口（通过插件窗口转发）
    connect(m_experiment, &VisualServoExperiment::RequestShowLaserPixel,
            this, &VisualServoWidget::RequestShowLaserPixel);
    
    InitializeUI();
}

VisualServoWidget::~VisualServoWidget()
{
    delete ui;
}

void VisualServoWidget::InitializeUI()
{
    // 设置窗口属性
    setWindowTitle("视觉伺服实验");
    
    // 初始化状态显示
    ui->labelTargetPixel->setText("(---, ---)");
    ui->labelIteration->setText("0/30");
    ui->labelError->setText("-- px");
}

void VisualServoWidget::on_btnAutoFind_clicked()
{
    emit ForwardLogMessage("[实验] 请在主窗口图像上点击目标位置...");
    
    // 设置等待点击状态
    m_waitingForClick = true;
    
    // 通知主窗口启用点击模式
    emit RequestEnableClickMode(true);
    
    // 禁用按钮
    ui->btnAutoFind->setEnabled(false);
}

void VisualServoWidget::on_btnStop_clicked()
{
    m_experiment->Stop();
    ui->btnStop->setEnabled(false);
}

void VisualServoWidget::SetTargetPixel(const cv::Point2f& pixel)
{
    if (!m_waitingForClick) {
        return;
    }
    
    emit ForwardLogMessage(QString("[实验] 目标像素: (%1, %2)")
        .arg(pixel.x, 0, 'f', 1).arg(pixel.y, 0, 'f', 1));
    
    // 保存目标像素
    m_experiment->SetTargetPixel(pixel);
    
    // 更新UI显示
    ui->labelTargetPixel->setText(QString("(%1, %2)")
        .arg(pixel.x, 0, 'f', 1).arg(pixel.y, 0, 'f', 1));
    
    // 通知主窗口显示目标像素
    emit RequestShowTargetPixel(pixel);
    
    // 禁用点击模式
    emit RequestEnableClickMode(false);
    m_waitingForClick = false;
    
    // 自动启动视觉伺服
    emit ForwardLogMessage("[实验] 目标像素已设置，开始视觉伺服...");
    StartServo();
}

void VisualServoWidget::StartServo()
{
    // 在新线程中启动伺服
    QThread* workerThread = QThread::create([this]() {
        try {
            m_experiment->StartServo(m_maxIterations, m_pixelThreshold);
        }
        catch (const cv::Exception& e) {
            QMetaObject::invokeMethod(this, [this, e]() {
                emit ForwardLogMessage(QString("[实验] [ERROR] OpenCV异常: %1").arg(e.what()));
            }, Qt::QueuedConnection);
        }
        catch (const std::exception& e) {
            QMetaObject::invokeMethod(this, [this, e]() {
                emit ForwardLogMessage(QString("[实验] [ERROR] 异常: %1").arg(e.what()));
            }, Qt::QueuedConnection);
        }
    });
    
    connect(workerThread, &QThread::finished, workerThread, &QThread::deleteLater);
    workerThread->start();
    
    // 更新UI状态
    ui->btnStop->setEnabled(true);
}

void VisualServoWidget::onIterationCompleted(int iteration, float pixelError)
{
    // 更新状态显示
    ui->labelIteration->setText(QString("%1/%2")
        .arg(iteration).arg(m_maxIterations));
    ui->labelError->setText(QString("%1 px").arg(pixelError, 0, 'f', 2));
}

void VisualServoWidget::onExperimentFinished(bool success)
{
    // 恢复按钮状态
    ui->btnAutoFind->setEnabled(true);
    ui->btnStop->setEnabled(false);
    
    if (success) {
        emit ForwardLogMessage("[实验] ✓✓✓ 视觉伺服成功！");
        QMessageBox::information(this, "成功", "激光已精确指向目标像素！");
    } else {
        emit ForwardLogMessage("[实验] 视觉伺服未完全收敛");
        QMessageBox::warning(this, "警告", "未达到收敛阈值，但已达到最大迭代次数");
    }
}

void VisualServoWidget::onLogMessage(const QString& message)
{
    // 转发日志到主窗口（添加 [实验] 前缀）
    emit ForwardLogMessage("[实验] " + message);
}

void VisualServoWidget::UpdateStatus()
{
    // 预留方法，用于更新状态显示
}

} // namespace VisualServo

