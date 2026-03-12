#pragma once
#pragma execution_character_set("utf-8")

#include <QLabel>
#include <QMouseEvent>
#include <QWheelEvent>
#include <QPaintEvent>
#include <QPainter>
#include <QImage>
#include <QPoint>
#include <opencv2/opencv.hpp>
#include <vector>

/**
 * @brief 交互式图像显示标签
 * 
 * 功能：
 * 1. 显示图像
 * 2. 支持鼠标点击获取像素坐标
 * 3. 在图像上绘制标注（平面点、目标点、激光斑等）
 */
class InteractiveImageLabel : public QLabel
{
    Q_OBJECT
    
public:
    /**
     * @brief 叠加显示项标志
     */
    enum OverlayItem {
        NONE                = 0x00,
        PLANE_POINTS        = 0x01,     // 平面标定点
        TARGET_PIXEL        = 0x02,     // 目标像素
        LASER_SPOT          = 0x04,     // 激光斑
        PIXEL_ERROR         = 0x08,     // 像素误差向量
        RIVET_DETECTION     = 0x10,     // 铆钉检测（红圈框+铆钉圆+圆心）
        ALL                 = 0xFF
    };
    Q_DECLARE_FLAGS(OverlayItems, OverlayItem)
    
    explicit InteractiveImageLabel(QWidget* parent = nullptr);
    ~InteractiveImageLabel();
    
    // ========== 显示模式设置 ==========
    /**
     * @brief 设置要显示的叠加项
     * @param items 叠加项标志组合
     */
    void SetOverlayItems(OverlayItems items);
    
    /**
     * @brief 启用/禁用点击模式
     * @param enable true=启用，false=禁用
     */
    void EnableClickMode(bool enable);
    
    // ========== 绘制元素管理 ==========
    /**
     * @brief 清空所有平面点
     */
    void ClearPlanePoints();
    
    /**
     * @brief 添加平面标定点
     * @param point 像素坐标
     * @param id 点编号
     */
    void AddPlanePoint(const cv::Point2f& point, int id);
    
    /**
     * @brief 设置目标像素
     * @param pixel 像素坐标
     */
    void SetTargetPixel(const cv::Point2f& pixel);
    
    /**
     * @brief 设置激光斑位置
     * @param spot 像素坐标
     */
    void SetLaserSpot(const cv::Point2f& spot);
    
    /**
     * @brief 设置像素误差向量
     * @param from 起点（目标）
     * @param to 终点（激光斑）
     */
    void SetPixelError(const cv::Point2f& from, const cv::Point2f& to);
    
    /**
     * @brief 设置铆钉检测结果
     * @param redCircleBBox 红圈边界框
     * @param rivetCenter 铆钉圆心
     * @param rivetRadius 铆钉半径
     * @param laserSpot 激光红点
     */
    void SetRivetDetection(const cv::Rect& redCircleBBox, 
                           const cv::Point2f& rivetCenter, 
                           float rivetRadius,
                           const cv::Point2f& laserSpot);
    
    /**
     * @brief 更新显示图像
     * @param image Qt图像
     */
    void UpdateImage(const QImage& image);
    
    /**
     * @brief 清空所有标注
     */
    void ClearAllOverlays();
    
    /**
     * @brief 重置缩放（恢复1:1比例）
     */
    void ResetZoom();
    
signals:
    /**
     * @brief 像素被点击
     * @param pixel 图像坐标系下的像素坐标
     */
    void PixelClicked(const QPoint& pixel);
    
protected:
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;
    void paintEvent(QPaintEvent* event) override;
    
private:
    // ========== 坐标转换 ==========
    /**
     * @brief 图像坐标转换为控件坐标
     * @param imagePoint 图像坐标
     * @return 控件坐标
     */
    QPoint ImageToWidget(const cv::Point2f& imagePoint) const;
    
    /**
     * @brief 控件坐标转换为图像坐标
     * @param widgetPoint 控件坐标
     * @return 图像坐标
     */
    cv::Point2f WidgetToImage(const QPoint& widgetPoint) const;
    
    /**
     * @brief 获取图像显示区域
     * @return 图像在控件中的矩形区域
     */
    QRect GetImageRect() const;
    
    // ========== 绘制方法 ==========
    void DrawPlanePoints(QPainter& painter);
    void DrawTargetPixel(QPainter& painter);
    void DrawLaserSpot(QPainter& painter);
    void DrawPixelError(QPainter& painter);
    void DrawRivetDetection(QPainter& painter);
    
    // ========== 成员变量 ==========
    OverlayItems m_overlayItems;                            // 显示的叠加项
    bool m_clickModeEnabled;                                // 是否启用点击模式
    
    QImage m_baseImage;                                     // 基础图像
    QRect m_imageRect;                                      // 图像显示区域
    
    // 缩放和平移相关
    double m_zoomFactor;                                    // 缩放因子（1.0 = 原始大小）
    QPointF m_imageOffset;                                  // 图像偏移量（用于平移）
    
    // 拖动相关
    bool m_isDragging;                                      // 是否正在拖动
    QPoint m_lastMousePos;                                  // 上一次鼠标位置
    
    std::vector<std::pair<cv::Point2f, int>> m_planePoints;// 平面点列表（坐标+编号）
    cv::Point2f m_targetPixel;                              // 目标像素
    cv::Point2f m_laserSpot;                                // 激光斑位置
    cv::Point2f m_errorFrom;                                // 误差向量起点
    cv::Point2f m_errorTo;                                  // 误差向量终点
    
    bool m_hasTargetPixel;                                  // 是否有目标像素
    bool m_hasLaserSpot;                                    // 是否有激光斑
    bool m_hasPixelError;                                   // 是否有像素误差
    
    // 铆钉检测相关
    cv::Rect m_redCircleBBox;                               // 红圈边界框
    cv::Point2f m_rivetCenter;                              // 铆钉圆心
    float m_rivetRadius;                                    // 铆钉半径
    cv::Point2f m_rivetLaserSpot;                           // 激光红点（铆钉模式）
    bool m_hasRivetDetection;                               // 是否有铆钉检测结果
};

Q_DECLARE_OPERATORS_FOR_FLAGS(InteractiveImageLabel::OverlayItems)

