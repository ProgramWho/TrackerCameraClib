#pragma once
#pragma execution_character_set("utf-8")

#include <QDialog>
#include <QAbstractButton>

namespace Ui {
    class SettingsDialog;
}

/**
 * @brief 系统设置对话框
 * 
 * 提供各种参数的配置界面，包括：
 * - 铆钉圆心定位参数
 * - 其他模块参数（预留）
 */
class SettingsDialog : public QDialog
{
    Q_OBJECT

public:
    explicit SettingsDialog(QWidget *parent = nullptr);
    ~SettingsDialog();

    // ========== 铆钉定位参数 ==========
    /**
     * @brief 设置最大迭代次数
     */
    void SetRivetMaxIterations(int value);
    
    /**
     * @brief 获取最大迭代次数
     */
    int GetRivetMaxIterations() const;
    
    /**
     * @brief 设置收敛阈值（像素）
     */
    void SetRivetPixelThreshold(double value);
    
    /**
     * @brief 获取收敛阈值（像素）
     */
    double GetRivetPixelThreshold() const;
    
    // ========== 检测模式参数 ==========
    /**
     * @brief 设置检测模式
     * @param mode "Once" 或 "Multiple"
     */
    void SetDetectionMode(const QString& mode);
    
    /**
     * @brief 获取检测模式
     * @return "Once" 或 "Multiple"
     */
    QString GetDetectionMode() const;
    
    // ========== 激光点检测方法参数 ==========
    /**
     * @brief 设置激光点检测方法
     * @param method "Traditional" 或 "DeepLearning"
     */
    void SetLaserDetectionMethod(const QString& method);
    
    /**
     * @brief 获取激光点检测方法
     * @return "Traditional" 或 "DeepLearning"
     */
    QString GetLaserDetectionMethod() const;
    
    // ========== 铆钉检测方法参数 ==========
    /**
     * @brief 设置铆钉检测方法
     * @param method "Traditional" 或 "DeepLearning"
     */
    void SetRivetDetectionMethod(const QString& method);
    
    /**
     * @brief 获取铆钉检测方法
     * @return "Traditional" 或 "DeepLearning"
     */
    QString GetRivetDetectionMethod() const;

private slots:
    /**
     * @brief 对话框按钮点击处理
     */
    void on_buttonBox_clicked(QAbstractButton* button);

private:
    Ui::SettingsDialog *ui;
    
    /**
     * @brief 恢复默认设置
     */
    void RestoreDefaults();
    
    /**
     * @brief 验证参数有效性
     */
    bool ValidateParameters();
};

