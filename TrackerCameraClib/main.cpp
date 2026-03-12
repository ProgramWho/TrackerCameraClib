#pragma once
#pragma execution_character_set("utf-8")

#include "TrackerCameraClib.h"
#include <QApplication>
#include <QDebug>
#include <opencv2/opencv.hpp>
#include "common/DataTypes.h"

int main(int argc, char *argv[])
{
    QApplication app(argc, argv);
    
    // 打印OpenCV版本以验证配置
    qDebug() << "OpenCV Version:" << CV_VERSION;
    
    // 示例：使用自定义数据类型
    CalibData::ChessboardConfig config;
    qDebug() << "Chessboard rows:" << config.rows << ", cols:" << config.cols;
    
    TrackerCameraClib window;
    window.setWindowTitle("TrackerCameraClib - 相机+跟踪仪标定系统");
    window.resize(800, 600);
    window.show();
    
    return app.exec();
}
