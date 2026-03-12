#pragma execution_character_set("utf-8")

#include "Settings/SettingsDialog.h"
#include "ui_SettingsDialog.h"
#include <QMessageBox>
#include <QPushButton>

// 默认值常量
namespace {
    constexpr int DEFAULT_MAX_ITERATIONS = 20;
    constexpr double DEFAULT_PIXEL_THRESHOLD = 0.5;
}

SettingsDialog::SettingsDialog(QWidget *parent)
    : QDialog(parent)
    , ui(new Ui::SettingsDialog)
{
    ui->setupUi(this);
    
    // 设置对话框属性
    setWindowTitle("系统设置");
    setModal(true);
    
    // 连接信号槽
    connect(ui->buttonBox, &QDialogButtonBox::clicked,
            this, &SettingsDialog::on_buttonBox_clicked);
    connect(ui->buttonBox, &QDialogButtonBox::accepted,
            this, &SettingsDialog::accept);
    connect(ui->buttonBox, &QDialogButtonBox::rejected,
            this, &SettingsDialog::reject);
}

SettingsDialog::~SettingsDialog()
{
    delete ui;
}

void SettingsDialog::SetRivetMaxIterations(int value)
{
    ui->spinBoxMaxIterations->setValue(value);
}

int SettingsDialog::GetRivetMaxIterations() const
{
    return ui->spinBoxMaxIterations->value();
}

void SettingsDialog::SetRivetPixelThreshold(double value)
{
    ui->doubleSpinBoxThreshold->setValue(value);
}

double SettingsDialog::GetRivetPixelThreshold() const
{
    return ui->doubleSpinBoxThreshold->value();
}

// ========== 检测模式参数实现 ==========

void SettingsDialog::SetDetectionMode(const QString& mode)
{
    if (mode == "Multiple") {
        ui->radioMultipleDetection->setChecked(true);
    } else {
        ui->radioOnceDetection->setChecked(true);
    }
}

QString SettingsDialog::GetDetectionMode() const
{
    if (ui->radioMultipleDetection->isChecked()) {
        return "Multiple";
    } else {
        return "Once";
    }
}

// ========== 激光点检测方法参数实现 ==========

void SettingsDialog::SetLaserDetectionMethod(const QString& method)
{
    if (method == "Traditional") {
        ui->radioTraditionalMethod->setChecked(true);
    } else {
        ui->radioDeepLearningMethod->setChecked(true);
    }
}

QString SettingsDialog::GetLaserDetectionMethod() const
{
    if (ui->radioTraditionalMethod->isChecked()) {
        return "Traditional";
    } else {
        return "DeepLearning";
    }
}

// ========== 铆钉检测方法参数实现 ==========

void SettingsDialog::SetRivetDetectionMethod(const QString& method)
{
    if (method == "Traditional") {
        ui->radioRivetTraditional->setChecked(true);
    } else {
        ui->radioRivetDeepLearning->setChecked(true);
    }
}

QString SettingsDialog::GetRivetDetectionMethod() const
{
    if (ui->radioRivetTraditional->isChecked()) {
        return "Traditional";
    } else {
        return "DeepLearning";
    }
}

void SettingsDialog::on_buttonBox_clicked(QAbstractButton* button)
{
    QDialogButtonBox::StandardButton stdButton = ui->buttonBox->standardButton(button);
    
    if (stdButton == QDialogButtonBox::RestoreDefaults) {
        RestoreDefaults();
    }
}

void SettingsDialog::RestoreDefaults()
{
    QMessageBox::StandardButton reply = QMessageBox::question(
        this,
        "恢复默认设置",
        "确定要恢复所有设置为默认值吗？",
        QMessageBox::Yes | QMessageBox::No
    );
    
    if (reply == QMessageBox::Yes) {
        ui->spinBoxMaxIterations->setValue(DEFAULT_MAX_ITERATIONS);
        ui->doubleSpinBoxThreshold->setValue(DEFAULT_PIXEL_THRESHOLD);
        ui->radioOnceDetection->setChecked(true);  // 检测模式默认为"一次检测"
        ui->radioDeepLearningMethod->setChecked(true);  // 激光点检测方法默认为深度学习
        ui->radioRivetDeepLearning->setChecked(true);  // 铆钉检测方法默认为深度学习
        
        QMessageBox::information(this, "提示", "已恢复默认设置");
    }
}

bool SettingsDialog::ValidateParameters()
{
    // 验证最大迭代次数
    int maxIter = GetRivetMaxIterations();
    if (maxIter < 5 || maxIter > 50) {
        QMessageBox::warning(this, "参数错误", 
            "最大迭代次数必须在5-50之间！");
        return false;
    }
    
    // 验证收敛阈值
    double threshold = GetRivetPixelThreshold();
    if (threshold < 0.1 || threshold > 5.0) {
        QMessageBox::warning(this, "参数错误", 
            "收敛阈值必须在0.1-5.0像素之间！");
        return false;
    }
    
    return true;
}

