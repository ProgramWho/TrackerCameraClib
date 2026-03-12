#include "common/DiagnosticLogger.h"
#include <QFile>
#include <QTextStream>
#include <QDir>
#include <cmath>
#include <algorithm>
#include <numeric>

namespace Common {

DiagnosticLogger::DiagnosticLogger()
    : m_sessionActive(false)
{
}

DiagnosticLogger::~DiagnosticLogger()
{
}

void DiagnosticLogger::StartSession()
{
    m_data = DiagnosticData();
    m_data.startTime = QDateTime::currentDateTime();
    m_sessionActive = true;
}

void DiagnosticLogger::SetResult(bool success, const QString& failureReason)
{
    m_data.success = success;
    m_data.failureReason = failureReason;
    m_data.endTime = QDateTime::currentDateTime();
}

void DiagnosticLogger::RecordPlaneMeasurement(const PlaneMeasurementData& data)
{
    m_data.planeMeasurement = data;
}

void DiagnosticLogger::RecordIntersection(const RayPlaneIntersectionData& data)
{
    m_data.intersection = data;
}

void DiagnosticLogger::RecordJacobian(const JacobianData& data)
{
    m_data.jacobian = data;
}

void DiagnosticLogger::AddIteration(const IterationData& data)
{
    m_data.iterations.push_back(data);
    m_data.errorSequence.push_back(data.errorMagnitude);
}

void DiagnosticLogger::AnalyzeConvergence()
{
    if (m_data.errorSequence.size() < 2) {
        return;
    }
    
    // 计算误差变化率
    m_data.errorChangeRates.clear();
    for (size_t i = 1; i < m_data.errorSequence.size(); ++i) {
        double prevError = m_data.errorSequence[i-1];
        double currError = m_data.errorSequence[i];
        if (prevError > 0.0) {
            double changeRate = (currError - prevError) / prevError;
            m_data.errorChangeRates.push_back(changeRate);
        }
    }
    
    // 检测振荡：连续3次误差符号变化
    int signChangeCount = 0;
    for (size_t i = 0; i < m_data.errorChangeRates.size(); ++i) {
        if (i > 0) {
            if ((m_data.errorChangeRates[i] > 0 && m_data.errorChangeRates[i-1] < 0) ||
                (m_data.errorChangeRates[i] < 0 && m_data.errorChangeRates[i-1] > 0)) {
                signChangeCount++;
            }
        }
    }
    m_data.hasOscillation = (signChangeCount >= 3);
    
    // 检测发散：最后3次误差都在增大
    if (m_data.errorChangeRates.size() >= 3) {
        bool lastThreeIncreasing = true;
        for (size_t i = m_data.errorChangeRates.size() - 3; i < m_data.errorChangeRates.size(); ++i) {
            if (m_data.errorChangeRates[i] <= 0) {
                lastThreeIncreasing = false;
                break;
            }
        }
        m_data.hasDivergence = lastThreeIncreasing;
    }
    
    // 收敛迭代次数
    m_data.convergenceIterations = static_cast<int>(m_data.iterations.size());
}

bool DiagnosticLogger::WriteDiagnosticReport(const QString& filename)
{
    if (!m_sessionActive) {
        return false;
    }
    
    // 确保目录存在
    QFileInfo fileInfo(filename);
    QDir dir = fileInfo.absoluteDir();
    if (!dir.exists()) {
        dir.mkpath(".");
    }
    
    QFile file(filename);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) {
        return false;
    }
    
    QTextStream out(&file);
    out.setCodec("UTF-8");
    
    // 写入报告各部分
    out << FormatHeader();
    out << FormatPlaneMeasurement();
    out << FormatIntersection();
    out << FormatJacobian();
    out << FormatIterations();
    out << FormatConvergenceAnalysis();
    out << FormatConclusion();
    out << FormatFooter();
    
    file.close();
    m_sessionActive = false;
    
    return true;
}

QString DiagnosticLogger::FormatHeader() const
{
    QString header;
    header += "========================================\n";
    header += "铆钉定位诊断日志\n";
    header += "========================================\n";
    header += QString("开始时间: %1\n").arg(m_data.startTime.toString("yyyy-MM-dd HH:mm:ss.zzz"));
    header += QString("结束时间: %1\n").arg(m_data.endTime.toString("yyyy-MM-dd HH:mm:ss.zzz"));
    header += QString("耗时: %1 秒\n").arg(m_data.startTime.msecsTo(m_data.endTime) / 1000.0, 0, 'f', 3);
    header += QString("结果: %1\n").arg(m_data.success ? "✓ SUCCESS" : "✗ FAILURE");
    if (!m_data.success && !m_data.failureReason.isEmpty()) {
        header += QString("失败原因: %1\n").arg(m_data.failureReason);
    }
    header += "========================================\n\n";
    
    return header;
}

QString DiagnosticLogger::FormatPlaneMeasurement() const
{
    QString output;
    output += "[1] 平面测量与拟合\n";
    output += "----------------------------------------\n";
    
    const auto& pm = m_data.planeMeasurement;
    
    // 1.1 测量点3D坐标
    output += "1.1 测量点3D坐标:\n";
    if (pm.points.size() >= 5) {
        output += QString("  Point #0 (中心): (%1, %2, %3) mm\n")
            .arg(pm.points[0].x, 10, 'f', 3).arg(pm.points[0].y, 10, 'f', 3).arg(pm.points[0].z, 10, 'f', 3);
        output += QString("  Point #1 (+X方向): (%1, %2, %3) mm\n")
            .arg(pm.points[1].x, 10, 'f', 3).arg(pm.points[1].y, 10, 'f', 3).arg(pm.points[1].z, 10, 'f', 3);
        output += QString("  Point #2 (-X方向): (%1, %2, %3) mm\n")
            .arg(pm.points[2].x, 10, 'f', 3).arg(pm.points[2].y, 10, 'f', 3).arg(pm.points[2].z, 10, 'f', 3);
        output += QString("  Point #3 (+Y方向): (%1, %2, %3) mm\n")
            .arg(pm.points[3].x, 10, 'f', 3).arg(pm.points[3].y, 10, 'f', 3).arg(pm.points[3].z, 10, 'f', 3);
        output += QString("  Point #4 (-Y方向): (%1, %2, %3) mm\n")
            .arg(pm.points[4].x, 10, 'f', 3).arg(pm.points[4].y, 10, 'f', 3).arg(pm.points[4].z, 10, 'f', 3);
    }
    
    // 1.2 测量点偏移量
    output += QString("\n1.2 测量点偏移量: %1 mm\n").arg(pm.offsetDistance, 0, 'f', 3);
    
    // 1.3 Z坐标统计
    output += "\n1.3 Z坐标统计:\n";
    output += QString("  - 最小值: %1 mm\n").arg(pm.zMin, 0, 'f', 3);
    output += QString("  - 最大值: %1 mm\n").arg(pm.zMax, 0, 'f', 3);
    output += QString("  - 极差: %1 mm\n").arg(pm.zRange, 0, 'f', 3);
    output += QString("  - 标准差: %1 mm\n").arg(pm.zStd, 0, 'f', 6);
    
    // 1.4 平面拟合结果
    output += "\n1.4 平面拟合结果:\n";
    output += QString("  - 平面方程: %1·x + %2·y + %3·z + %4 = 0\n")
        .arg(pm.planeCoeffs[0], 0, 'f', 6)
        .arg(pm.planeCoeffs[1], 0, 'f', 6)
        .arg(pm.planeCoeffs[2], 0, 'f', 6)
        .arg(pm.planeCoeffs[3], 0, 'f', 6);
    output += QString("  - 法向量: (%1, %2, %3)\n")
        .arg(pm.normal.x, 0, 'f', 6).arg(pm.normal.y, 0, 'f', 6).arg(pm.normal.z, 0, 'f', 6);
    output += QString("  - 平面倾斜角: %1°\n").arg(pm.tiltAngle, 0, 'f', 2);
    output += QString("  - RMS误差: %1 mm\n").arg(pm.rmsError, 0, 'f', 6);
    
    // 1.5 各点残差
    if (!pm.residuals.empty()) {
        output += "\n1.5 各点残差:\n";
        for (size_t i = 0; i < pm.residuals.size(); ++i) {
            output += QString("  Point #%1: %2 mm\n").arg(i).arg(pm.residuals[i], 10, 'f', 6);
        }
    }
    
    output += "\n";
    return output;
}

QString DiagnosticLogger::FormatIntersection() const
{
    QString output;
    output += "[2] 铆钉圆心定位\n";
    output += "----------------------------------------\n";
    
    const auto& inter = m_data.intersection;
    
    // 2.1 2D检测结果
    output += "2.1 2D检测结果:\n";
    output += QString("  - 红圈bbox: (x=%1, y=%2, w=%3, h=%4)\n")
        .arg(inter.redCircleBBox.x, 0, 'f', 2)
        .arg(inter.redCircleBBox.y, 0, 'f', 2)
        .arg(inter.redCircleBBox.width, 0, 'f', 2)
        .arg(inter.redCircleBBox.height, 0, 'f', 2);
    output += QString("  - 铆钉圆心像素: (u=%1, v=%2)\n")
        .arg(inter.rivetCenterPixel.x, 0, 'f', 2)
        .arg(inter.rivetCenterPixel.y, 0, 'f', 2);
    output += QString("  - 检测置信度: %1\n").arg(inter.confidence, 0, 'f', 6);
    output += QString("  - 铆钉半径: %1 px\n").arg(inter.rivetRadius, 0, 'f', 2);
    
    // 2.2 射线-平面交点
    output += "\n2.2 射线-平面交点计算:\n";
    output += QString("  - 射线起点(相机): (%1, %2, %3) mm\n")
        .arg(inter.rayOrigin.x, 10, 'f', 3)
        .arg(inter.rayOrigin.y, 10, 'f', 3)
        .arg(inter.rayOrigin.z, 10, 'f', 3);
    output += QString("  - 射线方向(归一化): (%1, %2, %3)\n")
        .arg(inter.rayDirection.x, 0, 'f', 6)
        .arg(inter.rayDirection.y, 0, 'f', 6)
        .arg(inter.rayDirection.z, 0, 'f', 6);
    output += QString("  - 交点3D坐标: (%1, %2, %3) mm\n")
        .arg(inter.intersection.x, 10, 'f', 3)
        .arg(inter.intersection.y, 10, 'f', 3)
        .arg(inter.intersection.z, 10, 'f', 3);
    output += QString("  - 交点到平面距离: %1 mm\n").arg(inter.distanceToPlane, 0, 'f', 6);
    output += QString("  - 外推距离(交点到测量区域): %1 mm\n").arg(inter.extrapolationDistance, 0, 'f', 3);
    
    output += "\n";
    return output;
}

QString DiagnosticLogger::FormatJacobian() const
{
    QString output;
    output += "[3] Jacobian矩阵估计\n";
    output += "----------------------------------------\n";
    
    const auto& jac = m_data.jacobian;
    
    // 3.1 基准点
    output += "3.1 基准点:\n";
    output += QString("  - 3D坐标: (%1, %2, %3) mm\n")
        .arg(jac.basePoint.x, 10, 'f', 3)
        .arg(jac.basePoint.y, 10, 'f', 3)
        .arg(jac.basePoint.z, 10, 'f', 3);
    output += QString("  - 像素坐标: (u=%1, v=%2)\n")
        .arg(jac.basePixel.x, 0, 'f', 2)
        .arg(jac.basePixel.y, 0, 'f', 2);
    
    // 3.2 扰动测量
    output += "\n3.2 扰动测量:\n";
    output += QString("  - X方向扰动: +%1 mm\n").arg(jac.deltaX, 0, 'f', 3);
    output += QString("    → 像素变化: Δu=%1, Δv=%2\n")
        .arg(jac.deltaPixelX.x, 0, 'f', 3)
        .arg(jac.deltaPixelX.y, 0, 'f', 3);
    output += QString("  - Y方向扰动: +%1 mm\n").arg(jac.deltaY, 0, 'f', 3);
    output += QString("    → 像素变化: Δu=%1, Δv=%2\n")
        .arg(jac.deltaPixelY.x, 0, 'f', 3)
        .arg(jac.deltaPixelY.y, 0, 'f', 3);
    
    // 3.3 Jacobian矩阵
    output += "\n3.3 Jacobian矩阵 J = [∂u/∂X  ∂u/∂Y; ∂v/∂X  ∂v/∂Y]:\n";
    output += QString("      [%1  %2]\n")
        .arg(jac.jacobian(0, 0), 10, 'f', 6)
        .arg(jac.jacobian(0, 1), 10, 'f', 6);
    output += QString("  J = [%1  %2]\n")
        .arg(jac.jacobian(1, 0), 10, 'f', 6)
        .arg(jac.jacobian(1, 1), 10, 'f', 6);
    output += QString("  - 行列式 det(J): %1\n").arg(jac.determinant, 0, 'e', 6);
    output += QString("  - 条件数 cond(J): %1\n").arg(jac.conditionNumber, 0, 'f', 2);
    
    // 3.4 Jacobian逆矩阵
    output += "\n3.4 Jacobian逆矩阵 J⁻¹ = [∂X/∂u  ∂X/∂v; ∂Y/∂u  ∂Y/∂v]:\n";
    output += QString("        [%1  %2]\n")
        .arg(jac.jacobianInv(0, 0), 10, 'f', 6)
        .arg(jac.jacobianInv(0, 1), 10, 'f', 6);
    output += QString("  J⁻¹ = [%1  %2]\n")
        .arg(jac.jacobianInv(1, 0), 10, 'f', 6)
        .arg(jac.jacobianInv(1, 1), 10, 'f', 6);
    
    output += "\n";
    return output;
}

QString DiagnosticLogger::FormatIterations() const
{
    QString output;
    output += "[4] 迭代过程\n";
    output += "----------------------------------------\n";
    
    for (const auto& iter : m_data.iterations) {
        output += QString("Iteration #%1 [%2]:\n")
            .arg(iter.iteration)
            .arg(iter.timestamp.toString("HH:mm:ss.zzz"));
        output += QString("  铆钉圆心像素: (u=%1, v=%2)\n")
            .arg(iter.rivetPixel.x, 0, 'f', 2)
            .arg(iter.rivetPixel.y, 0, 'f', 2);
        output += QString("  激光点像素: (u=%1, v=%2)\n")
            .arg(iter.laserPixel.x, 0, 'f', 2)
            .arg(iter.laserPixel.y, 0, 'f', 2);
        output += QString("  像素误差: dx=%1, dy=%2, |error|=%3 px\n")
            .arg(iter.pixelError.x, 0, 'f', 2)
            .arg(iter.pixelError.y, 0, 'f', 2)
            .arg(iter.errorMagnitude, 0, 'f', 2);
        output += QString("  → 3D位移: ΔX=%1, ΔY=%2 mm\n")
            .arg(iter.delta3D.x, 0, 'f', 3)
            .arg(iter.delta3D.y, 0, 'f', 3);
        output += QString("  → 目标坐标: (%1, %2, %3) mm\n")
            .arg(iter.targetPoint.x, 0, 'f', 3)
            .arg(iter.targetPoint.y, 0, 'f', 3)
            .arg(iter.targetPoint.z, 0, 'f', 3);
        output += QString("  移动状态: %1\n\n").arg(iter.moveSuccess ? "✓ 成功" : "✗ 失败");
    }
    
    return output;
}

QString DiagnosticLogger::FormatConvergenceAnalysis() const
{
    QString output;
    output += "[5] 收敛性分析\n";
    output += "----------------------------------------\n";
    
    // 5.1 误差序列
    output += "5.1 误差序列 (px):\n  ";
    for (size_t i = 0; i < m_data.errorSequence.size(); ++i) {
        output += QString("%1").arg(m_data.errorSequence[i], 0, 'f', 2);
        if (i < m_data.errorSequence.size() - 1) {
            output += " → ";
        }
    }
    output += "\n\n";
    
    // 5.2 误差变化率
    if (!m_data.errorChangeRates.empty()) {
        output += "5.2 误差变化率:\n  ";
        for (size_t i = 0; i < m_data.errorChangeRates.size(); ++i) {
            output += QString("%1%%").arg(m_data.errorChangeRates[i] * 100, 0, 'f', 1);
            if (i < m_data.errorChangeRates.size() - 1) {
                output += ", ";
            }
        }
        output += "\n\n";
    }
    
    // 5.3 收敛特征
    output += "5.3 收敛特征:\n";
    output += QString("  - 振荡检测: %1\n").arg(m_data.hasOscillation ? "✗ 检测到振荡" : "✓ 无振荡");
    output += QString("  - 发散检测: %1\n").arg(m_data.hasDivergence ? "✗ 检测到发散" : "✓ 无发散");
    output += QString("  - 收敛迭代数: %1\n").arg(m_data.convergenceIterations);
    
    output += "\n";
    return output;
}

QString DiagnosticLogger::FormatConclusion() const
{
    QString output;
    output += "[6] 诊断结论\n";
    output += "----------------------------------------\n";
    
    if (m_data.success) {
        output += "✓ 定位成功\n\n";
        output += "成功因素分析:\n";
        output += QString("  - 平面拟合质量良好 (RMS=%1 mm)\n").arg(m_data.planeMeasurement.rmsError, 0, 'f', 6);
        output += QString("  - Jacobian矩阵条件良好 (cond=%1)\n").arg(m_data.jacobian.conditionNumber, 0, 'f', 2);
        output += QString("  - 迭代过程稳定收敛 (%1次迭代)\n").arg(m_data.convergenceIterations);
    } else {
        output += "✗ 定位失败\n\n";
        output += "失败原因分析:\n";
        
        // 分析平面拟合问题
        if (m_data.planeMeasurement.rmsError > 0.1) {
            output += QString("  ⚠ 平面拟合质量较差 (RMS=%1 mm > 0.1 mm)\n").arg(m_data.planeMeasurement.rmsError, 0, 'f', 6);
        }
        if (m_data.planeMeasurement.zRange > 5.0) {
            output += QString("  ⚠ Z坐标极差过大 (%1 mm > 5.0 mm)\n").arg(m_data.planeMeasurement.zRange, 0, 'f', 3);
        }
        
        // 分析交点计算问题
        if (m_data.intersection.distanceToPlane > 0.01) {
            output += QString("  ⚠ 交点到平面距离过大 (%1 mm > 0.01 mm)\n").arg(m_data.intersection.distanceToPlane, 0, 'f', 6);
        }
        if (m_data.intersection.extrapolationDistance > 10.0) {
            output += QString("  ⚠ 外推距离过大 (%1 mm > 10.0 mm)\n").arg(m_data.intersection.extrapolationDistance, 0, 'f', 3);
        }
        
        // 分析Jacobian矩阵问题
        if (std::abs(m_data.jacobian.determinant) < 1e-6) {
            output += QString("  ⚠ Jacobian矩阵接近奇异 (det=%1)\n").arg(m_data.jacobian.determinant, 0, 'e', 6);
        }
        if (m_data.jacobian.conditionNumber > 100) {
            output += QString("  ⚠ Jacobian矩阵病态 (cond=%1 > 100)\n").arg(m_data.jacobian.conditionNumber, 0, 'f', 2);
        }
        
        // 分析收敛性问题
        if (m_data.hasOscillation) {
            output += "  ⚠ 检测到振荡现象\n";
        }
        if (m_data.hasDivergence) {
            output += "  ⚠ 检测到发散现象\n";
        }
        
        if (!m_data.failureReason.isEmpty()) {
            output += QString("\n直接失败原因: %1\n").arg(m_data.failureReason);
        }
    }
    
    output += "\n";
    return output;
}

QString DiagnosticLogger::FormatFooter() const
{
    QString footer;
    footer += "========================================\n";
    footer += "诊断报告结束\n";
    footer += "========================================\n";
    return footer;
}

} // namespace Common
