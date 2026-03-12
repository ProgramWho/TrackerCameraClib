#pragma once
#pragma execution_character_set("utf-8")

#include "ui/InteractiveImageLabel.h"
#include <QDebug>
#include <corecrt_math_defines.h>

InteractiveImageLabel::InteractiveImageLabel(QWidget* parent)
    : QLabel(parent)
    , m_overlayItems(NONE)
    , m_clickModeEnabled(false)
    , m_hasTargetPixel(false)
    , m_hasLaserSpot(false)
    , m_hasPixelError(false)
    , m_hasRivetDetection(false)
    , m_rivetRadius(0.0f)
    , m_zoomFactor(1.0)
    , m_imageOffset(0, 0)
    , m_isDragging(false)
{
    setAlignment(Qt::AlignCenter);
    setScaledContents(false);
    setMouseTracking(true);  // 启用鼠标追踪（用于拖动）
}

InteractiveImageLabel::~InteractiveImageLabel()
{
}

// ========== 显示模式设置 ==========

void InteractiveImageLabel::SetOverlayItems(OverlayItems items)
{
    m_overlayItems = items;
    update();  // 触发重绘
}

void InteractiveImageLabel::EnableClickMode(bool enable)
{
    m_clickModeEnabled = enable;
    
    if (enable) {
        setCursor(Qt::CrossCursor);
    } else {
        setCursor(Qt::ArrowCursor);
    }
}

// ========== 绘制元素管理 ==========

void InteractiveImageLabel::ClearPlanePoints()
{
    m_planePoints.clear();
    update();
}

void InteractiveImageLabel::AddPlanePoint(const cv::Point2f& point, int id)
{
    m_planePoints.push_back(std::make_pair(point, id));
    update();
}

void InteractiveImageLabel::SetTargetPixel(const cv::Point2f& pixel)
{
    m_targetPixel = pixel;
    m_hasTargetPixel = true;
    update();
}

void InteractiveImageLabel::SetLaserSpot(const cv::Point2f& spot)
{
    m_laserSpot = spot;
    m_hasLaserSpot = true;
    update();
}

void InteractiveImageLabel::SetPixelError(const cv::Point2f& from, const cv::Point2f& to)
{
    m_errorFrom = from;
    m_errorTo = to;
    m_hasPixelError = true;
    update();
}

void InteractiveImageLabel::SetRivetDetection(const cv::Rect& redCircleBBox, 
                                               const cv::Point2f& rivetCenter, 
                                               float rivetRadius,
                                               const cv::Point2f& laserSpot)
{
    m_redCircleBBox = redCircleBBox;
    m_rivetCenter = rivetCenter;
    m_rivetRadius = rivetRadius;
    m_rivetLaserSpot = laserSpot;
    m_hasRivetDetection = true;
    update();
}

void InteractiveImageLabel::UpdateImage(const QImage& image)
{
    m_baseImage = image;
    update();  // 触发重绘
}

void InteractiveImageLabel::ClearAllOverlays()
{
    m_planePoints.clear();
    m_hasTargetPixel = false;
    m_hasLaserSpot = false;
    m_hasPixelError = false;
    m_hasRivetDetection = false;
    update();
}

void InteractiveImageLabel::ResetZoom()
{
    m_zoomFactor = 1.0;
    m_imageOffset = QPointF(0, 0);  // 重置偏移量
    update();  // 触发重绘
    qDebug() << "[InteractiveImageLabel] Zoom reset to 1.0";
}

// ========== 事件处理 ==========

void InteractiveImageLabel::mousePressEvent(QMouseEvent* event)
{
    if (m_baseImage.isNull()) {
        QLabel::mousePressEvent(event);
        return;
    }
    
    // 右键拖动
    if (event->button() == Qt::RightButton) {
        m_isDragging = true;
        m_lastMousePos = event->pos();
        setCursor(Qt::ClosedHandCursor);
        qDebug() << "[InteractiveImageLabel] Start dragging at:" << m_lastMousePos;
        event->accept();
        return;
    }
    
    // 左键点击（需要启用点击模式）
    if (event->button() == Qt::LeftButton && m_clickModeEnabled) {
        QPoint widgetPos = event->pos();
        
        // 检查点击是否在图像区域内
        if (m_imageRect.contains(widgetPos)) {
            // 转换为图像坐标
            cv::Point2f imagePos = WidgetToImage(widgetPos);
            
            // 发射信号
            emit PixelClicked(QPoint(static_cast<int>(imagePos.x), 
                                    static_cast<int>(imagePos.y)));
            
            qDebug() << "[InteractiveImageLabel] Pixel clicked:" 
                     << imagePos.x << imagePos.y;
        }
    }
    
    QLabel::mousePressEvent(event);
}

void InteractiveImageLabel::mouseMoveEvent(QMouseEvent* event)
{
    if (m_isDragging) {
        // 计算鼠标移动距离
        QPoint delta = event->pos() - m_lastMousePos;
        
        // 更新图像偏移量
        m_imageOffset += QPointF(delta);
        
        // 更新上一次鼠标位置
        m_lastMousePos = event->pos();
        
        // 触发重绘
        update();
        
        qDebug() << "[InteractiveImageLabel] Dragging, offset:" << m_imageOffset;
        
        event->accept();
    } else {
        QLabel::mouseMoveEvent(event);
    }
}

void InteractiveImageLabel::mouseReleaseEvent(QMouseEvent* event)
{
    if (event->button() == Qt::RightButton && m_isDragging) {
        m_isDragging = false;
        
        // 恢复光标
        if (m_clickModeEnabled) {
            setCursor(Qt::CrossCursor);
        } else {
            setCursor(Qt::ArrowCursor);
        }
        
        event->accept();
    } else {
        QLabel::mouseReleaseEvent(event);
    }
}

void InteractiveImageLabel::wheelEvent(QWheelEvent* event)
{
    if (m_baseImage.isNull()) {
        QLabel::wheelEvent(event);
        return;
    }
    
    // 获取滚轮滚动角度
    int delta = event->angleDelta().y();
    
    if (delta != 0) {
        // 计算缩放因子变化
        double zoomChange = delta > 0 ? 1.1 : 0.9;  // 向上滚动放大10%，向下缩小10%
        double oldZoomFactor = m_zoomFactor;
        double newZoomFactor = m_zoomFactor * zoomChange;
        
        // 限制缩放范围：0.1x ~ 10x
        if (newZoomFactor >= 0.1 && newZoomFactor <= 10.0) {
            // 获取鼠标位置（控件坐标）
            QPointF mousePos = event->position();
            
            // 计算鼠标位置相对于控件中心的偏移
            QPointF centerPos(width() / 2.0, height() / 2.0);
            QPointF mouseOffset = mousePos - centerPos;
            
            // 计算以鼠标为中心缩放需要的偏移量调整
            // 缩放后，为了保持鼠标下的点不变，需要调整图像偏移量
            double scaleFactor = newZoomFactor / oldZoomFactor;
            QPointF offsetAdjustment = mouseOffset * (1 - scaleFactor);
            
            // 更新缩放因子
            m_zoomFactor = newZoomFactor;
            
            // 调整偏移量（以鼠标为中心缩放）
            m_imageOffset += offsetAdjustment;
            
            // 触发重绘
            update();
            
            qDebug() << "[InteractiveImageLabel] Zoom factor:" << m_zoomFactor 
                     << "Offset:" << m_imageOffset;
        }
        
        event->accept();
    } else {
        QLabel::wheelEvent(event);
    }
}

void InteractiveImageLabel::paintEvent(QPaintEvent* event)
{
    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing);
    painter.setRenderHint(QPainter::SmoothPixmapTransform);
    
    // 填充背景
    painter.fillRect(rect(), Qt::black);
    
    if (m_baseImage.isNull()) {
        return;
    }
    
    // 计算图像的显示尺寸（先适配控件大小，再应用缩放因子）
    QSize labelSize = size();
    QSize imageSize = m_baseImage.size();
    
    // 计算适配控件的缩放比例（保持宽高比）
    double fitScaleX = static_cast<double>(labelSize.width()) / imageSize.width();
    double fitScaleY = static_cast<double>(labelSize.height()) / imageSize.height();
    double fitScale = qMin(fitScaleX, fitScaleY);
    
    // 应用用户的缩放因子
    double totalScale = fitScale * m_zoomFactor;
    
    // 计算缩放后的图像尺寸
    QSizeF scaledSize(imageSize.width() * totalScale, imageSize.height() * totalScale);
    
    // 计算图像的绘制位置（居中 + 用户偏移）
    QPointF centerPos((labelSize.width() - scaledSize.width()) / 2.0,
                      (labelSize.height() - scaledSize.height()) / 2.0);
    QPointF drawPos = centerPos + m_imageOffset;
    
    // 绘制图像
    QRectF targetRect(drawPos, scaledSize);
    painter.drawImage(targetRect, m_baseImage);
    
    // 更新图像区域（用于坐标转换）
    m_imageRect = targetRect.toRect();
    
    // 绘制叠加层
    if (m_overlayItems & PLANE_POINTS) {
        DrawPlanePoints(painter);
    }
    
    if (m_overlayItems & TARGET_PIXEL) {
        DrawTargetPixel(painter);
    }
    
    if (m_overlayItems & LASER_SPOT) {
        DrawLaserSpot(painter);
    }
    
    if (m_overlayItems & PIXEL_ERROR) {
        DrawPixelError(painter);
    }
    
    if (m_overlayItems & RIVET_DETECTION) {
        DrawRivetDetection(painter);
    }
}

// ========== 坐标转换 ==========

QPoint InteractiveImageLabel::ImageToWidget(const cv::Point2f& imagePoint) const
{
    if (m_baseImage.isNull()) {
        return QPoint(0, 0);
    }
    
    // 计算缩放比例
    double scaleX = static_cast<double>(m_imageRect.width()) / m_baseImage.width();
    double scaleY = static_cast<double>(m_imageRect.height()) / m_baseImage.height();
    
    // 转换坐标
    int x = m_imageRect.x() + static_cast<int>(imagePoint.x * scaleX);
    int y = m_imageRect.y() + static_cast<int>(imagePoint.y * scaleY);
    
    return QPoint(x, y);
}

cv::Point2f InteractiveImageLabel::WidgetToImage(const QPoint& widgetPoint) const
{
    if (m_baseImage.isNull()) {
        return cv::Point2f(0, 0);
    }
    
    // 计算缩放比例
    double scaleX = static_cast<double>(m_baseImage.width()) / m_imageRect.width();
    double scaleY = static_cast<double>(m_baseImage.height()) / m_imageRect.height();
    
    // 转换坐标
    float x = (widgetPoint.x() - m_imageRect.x()) * scaleX;
    float y = (widgetPoint.y() - m_imageRect.y()) * scaleY;
    
    return cv::Point2f(x, y);
}

QRect InteractiveImageLabel::GetImageRect() const
{
    return m_imageRect;
}

// ========== 绘制方法 ==========

void InteractiveImageLabel::DrawPlanePoints(QPainter& painter)
{
    if (m_planePoints.empty()) {
        return;
    }
    
    // 设置绘制样式
    QPen pen(QColor(0, 255, 0), 2);  // 绿色
    painter.setPen(pen);
    
    QFont font = painter.font();
    font.setPointSize(10);
    font.setBold(true);
    painter.setFont(font);
    
    // 绘制每个平面点
    for (const auto& pointPair : m_planePoints) {
        const cv::Point2f& imagePoint = pointPair.first;
        int id = pointPair.second;
        
        QPoint widgetPoint = ImageToWidget(imagePoint);
        
        // 绘制圆圈
        painter.drawEllipse(widgetPoint, 8, 8);
        
        // 绘制十字
        painter.drawLine(widgetPoint.x() - 12, widgetPoint.y(), 
                        widgetPoint.x() + 12, widgetPoint.y());
        painter.drawLine(widgetPoint.x(), widgetPoint.y() - 12, 
                        widgetPoint.x(), widgetPoint.y() + 12);
        
        // 绘制编号
        painter.drawText(widgetPoint.x() + 15, widgetPoint.y() - 5, 
                        QString::number(id));
    }
}

void InteractiveImageLabel::DrawTargetPixel(QPainter& painter)
{
    if (!m_hasTargetPixel) {
        return;
    }
    
    QPoint widgetPoint = ImageToWidget(m_targetPixel);
    
    // 设置绘制样式 - 黄色
    QPen pen(QColor(255, 255, 0), 3);
    painter.setPen(pen);
    
    // 绘制圆圈
    painter.drawEllipse(widgetPoint, 10, 10);
    
    // 绘制十字
    painter.drawLine(widgetPoint.x() - 15, widgetPoint.y(), 
                    widgetPoint.x() + 15, widgetPoint.y());
    painter.drawLine(widgetPoint.x(), widgetPoint.y() - 15, 
                    widgetPoint.x(), widgetPoint.y() + 15);
    
    // 绘制标签
    QFont font = painter.font();
    font.setPointSize(10);
    font.setBold(true);
    painter.setFont(font);
    painter.drawText(widgetPoint.x() + 20, widgetPoint.y() - 10, "目标");
}

void InteractiveImageLabel::DrawLaserSpot(QPainter& painter)
{
    if (!m_hasLaserSpot) {
        return;
    }
    
    QPoint widgetPoint = ImageToWidget(m_laserSpot);
    
    // 设置绘制样式 - 蓝色
    QPen pen(QColor(0, 150, 255), 3);
    painter.setPen(pen);
    
    // 绘制圆圈
    painter.drawEllipse(widgetPoint, 8, 8);
    
    // 绘制十字
    painter.drawLine(widgetPoint.x() - 12, widgetPoint.y(), 
                    widgetPoint.x() + 12, widgetPoint.y());
    painter.drawLine(widgetPoint.x(), widgetPoint.y() - 12, 
                    widgetPoint.x(), widgetPoint.y() + 12);
    
    // 绘制标签
    QFont font = painter.font();
    font.setPointSize(10);
    font.setBold(true);
    painter.setFont(font);
    painter.drawText(widgetPoint.x() + 20, widgetPoint.y() - 10, "激光");
}

void InteractiveImageLabel::DrawPixelError(QPainter& painter)
{
    if (!m_hasPixelError) {
        return;
    }
    
    QPoint fromPoint = ImageToWidget(m_errorFrom);
    QPoint toPoint = ImageToWidget(m_errorTo);
    
    // 设置绘制样式 - 红色箭头
    QPen pen(QColor(255, 0, 0), 2);
    painter.setPen(pen);
    painter.setBrush(QBrush(QColor(255, 0, 0)));
    
    // 绘制箭头线
    painter.drawLine(fromPoint, toPoint);
    
    // 计算箭头头部
    double angle = std::atan2(toPoint.y() - fromPoint.y(), 
                             toPoint.x() - fromPoint.x());
    double arrowSize = 10.0;
    
    QPointF arrowP1 = toPoint - QPointF(arrowSize * std::cos(angle - M_PI / 6),
                                        arrowSize * std::sin(angle - M_PI / 6));
    QPointF arrowP2 = toPoint - QPointF(arrowSize * std::cos(angle + M_PI / 6),
                                        arrowSize * std::sin(angle + M_PI / 6));
    
    // 绘制箭头头部
    QPolygonF arrowHead;
    arrowHead << toPoint << arrowP1 << arrowP2;
    painter.drawPolygon(arrowHead);
    
    // 绘制误差值
    double dx = m_errorTo.x - m_errorFrom.x;
    double dy = m_errorTo.y - m_errorFrom.y;
    double error = std::sqrt(dx*dx + dy*dy);
    
    QFont font = painter.font();
    font.setPointSize(9);
    painter.setFont(font);
    
    QPoint midPoint = (fromPoint + toPoint) / 2;
    painter.drawText(midPoint.x() + 10, midPoint.y() - 5, 
                    QString("误差: %1 px").arg(error, 0, 'f', 1));
}

void InteractiveImageLabel::DrawRivetDetection(QPainter& painter)
{
    if (!m_hasRivetDetection) {
        return;
    }
    
    // 1. 绘制红圈边界框（绿色矩形）
    {
        cv::Point2f topLeft(m_redCircleBBox.x, m_redCircleBBox.y);
        cv::Point2f bottomRight(m_redCircleBBox.x + m_redCircleBBox.width, 
                                m_redCircleBBox.y + m_redCircleBBox.height);
        
        QPoint widgetTopLeft = ImageToWidget(topLeft);
        QPoint widgetBottomRight = ImageToWidget(bottomRight);
        
        QPen pen(QColor(0, 255, 0), 3);  // 绿色，3像素宽
        painter.setPen(pen);
        painter.setBrush(Qt::NoBrush);
        painter.drawRect(QRect(widgetTopLeft, widgetBottomRight));
        
        // 绘制标签
        QFont font = painter.font();
        font.setPointSize(10);
        font.setBold(true);
        painter.setFont(font);
        painter.drawText(widgetTopLeft.x(), widgetTopLeft.y() - 5, "红圈");
    }
    
    // 2. 绘制目标铆钉圆心（红色大圆点）- 仅当铆钉有效时绘制
    if (m_rivetCenter.x >= 0 && m_rivetCenter.y >= 0) {
        QPoint centerWidget = ImageToWidget(m_rivetCenter);
        
        QPen pen(QColor(255, 0, 0), 1);
        painter.setPen(pen);
        painter.setBrush(QBrush(QColor(255, 0, 0)));
        painter.drawEllipse(centerWidget, 8, 8);  // 8像素半径的实心圆
        
        // 绘制标签
        QFont font = painter.font();
        font.setPointSize(10);
        font.setBold(true);
        painter.setFont(font);
        painter.drawText(centerWidget.x() + 15, centerWidget.y() - 5, "铆钉中心");
    }
    
    // 3. 绘制激光红点（红色十字）- 仅当激光点有效时绘制
    if (m_rivetLaserSpot.x >= 0 && m_rivetLaserSpot.y >= 0) {
        QPoint laserWidget = ImageToWidget(m_rivetLaserSpot);
        
        QPen pen(QColor(255, 0, 0), 3);  // 红色，3像素宽
        painter.setPen(pen);
        
        int crossSize = 15;
        // 水平线
        painter.drawLine(laserWidget.x() - crossSize, laserWidget.y(),
                        laserWidget.x() + crossSize, laserWidget.y());
        // 垂直线
        painter.drawLine(laserWidget.x(), laserWidget.y() - crossSize,
                        laserWidget.x(), laserWidget.y() + crossSize);
        
        // 绘制标签
        QFont font = painter.font();
        font.setPointSize(10);
        font.setBold(true);
        painter.setFont(font);
        painter.drawText(laserWidget.x() + 20, laserWidget.y() - 5, "激光");
    }
}

