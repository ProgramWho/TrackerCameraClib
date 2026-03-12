#pragma once
#pragma execution_character_set("utf-8")

#include "hardware/CameraModule.h"
#include "MvCameraControl.h"
#include <QDebug>
#include <sstream>
#include <iomanip>

namespace Hardware {

// 静态成员初始化
MV_CC_DEVICE_INFO_LIST* CameraModule::m_pDeviceList = nullptr;

CameraModule::CameraModule(QObject* parent)
    : QObject(parent)
    , m_hCamera(nullptr)
    , m_isConnected(false)
    , m_isGrabbing(false)
    , m_pGrabThread(nullptr)
    , m_bContinuousGrab(false)
{
}

CameraModule::~CameraModule()
{
    if (m_bContinuousGrab) {
        StopContinuousGrab();
    }
    if (m_isGrabbing) {
        StopGrabbing();
    }
    if (m_isConnected) {
        CloseDevice();
    }
}

// ========== 静态初始化函数 ==========

bool CameraModule::InitializeSDK()
{
    int nRet = MV_CC_Initialize();
    if (MV_OK != nRet) {
        qDebug() << "Failed to initialize MVS SDK, error code:" << nRet;
        return false;
    }
    qDebug() << "MVS SDK initialized successfully";
    return true;
}

bool CameraModule::FinalizeSDK()
{
    int nRet = MV_CC_Finalize();
    if (MV_OK != nRet) {
        qDebug() << "Failed to finalize MVS SDK, error code:" << nRet;
        return false;
    }
    qDebug() << "MVS SDK finalized successfully";
    return true;
}

std::string CameraModule::GetSDKVersion()
{
    unsigned int nVersion = MV_CC_GetSDKVersion();
    std::stringstream ss;
    ss << ((nVersion & 0xff000000) >> 24) << "."
       << ((nVersion & 0x00ff0000) >> 16) << "."
       << ((nVersion & 0x0000ff00) >> 8) << "."
       << (nVersion & 0x000000ff);
    return ss.str();
}

// ========== 设备枚举和连接 ==========

std::vector<CameraDeviceInfo> CameraModule::EnumerateDevices()
{
    std::vector<CameraDeviceInfo> devices;
    
    MV_CC_DEVICE_INFO_LIST stDeviceList;
    memset(&stDeviceList, 0, sizeof(MV_CC_DEVICE_INFO_LIST));
    
    // 枚举GigE和USB设备
    int nRet = MV_CC_EnumDevices(MV_GIGE_DEVICE | MV_USB_DEVICE, &stDeviceList);
    if (MV_OK != nRet) {
        SetLastError("Failed to enumerate devices: " + GetMVErrorDescription(nRet));
        return devices;
    }
    
    qDebug() << "Found" << stDeviceList.nDeviceNum << "camera(s)";
    
    for (unsigned int i = 0; i < stDeviceList.nDeviceNum; i++) {
        MV_CC_DEVICE_INFO* pDeviceInfo = stDeviceList.pDeviceInfo[i];
        if (!pDeviceInfo) continue;
        
        CameraDeviceInfo info;
        info.deviceIndex = i;
        
        if (pDeviceInfo->nTLayerType == MV_GIGE_DEVICE) {
            // GigE相机
            info.serialNumber = std::string((char*)pDeviceInfo->SpecialInfo.stGigEInfo.chSerialNumber);
            info.modelName = std::string((char*)pDeviceInfo->SpecialInfo.stGigEInfo.chModelName);
            info.userDefinedName = std::string((char*)pDeviceInfo->SpecialInfo.stGigEInfo.chUserDefinedName);
            
            // IP地址
            unsigned int nIp = pDeviceInfo->SpecialInfo.stGigEInfo.nCurrentIp;
            std::stringstream ss;
            ss << ((nIp & 0xff000000) >> 24) << "."
               << ((nIp & 0x00ff0000) >> 16) << "."
               << ((nIp & 0x0000ff00) >> 8) << "."
               << (nIp & 0x000000ff);
            info.ipAddress = ss.str();
        }
        else if (pDeviceInfo->nTLayerType == MV_USB_DEVICE) {
            // USB相机
            info.serialNumber = std::string((char*)pDeviceInfo->SpecialInfo.stUsb3VInfo.chSerialNumber);
            info.modelName = std::string((char*)pDeviceInfo->SpecialInfo.stUsb3VInfo.chModelName);
            info.userDefinedName = std::string((char*)pDeviceInfo->SpecialInfo.stUsb3VInfo.chUserDefinedName);
            info.ipAddress = "N/A";
        }
        
        info.isAccessible = MV_CC_IsDeviceAccessible(pDeviceInfo, MV_ACCESS_Exclusive);
        
        devices.push_back(info);
        
        qDebug() << "Device" << i << ":"
                 << "SN:" << info.serialNumber.c_str()
                 << "Model:" << info.modelName.c_str()
                 << "IP:" << info.ipAddress.c_str();
    }
    
    // 保存设备列表供后续使用
    if (!m_pDeviceList) {
        m_pDeviceList = new MV_CC_DEVICE_INFO_LIST;
    }
    memcpy(m_pDeviceList, &stDeviceList, sizeof(MV_CC_DEVICE_INFO_LIST));
    
    return devices;
}

bool CameraModule::OpenDevice(int deviceIndex)
{
    if (m_isConnected) {
        SetLastError("Camera already connected");
        return false;
    }
    
    if (!m_pDeviceList || deviceIndex >= (int)m_pDeviceList->nDeviceNum) {
        SetLastError("Invalid device index");
        return false;
    }
    
    MV_CC_DEVICE_INFO* pDeviceInfo = m_pDeviceList->pDeviceInfo[deviceIndex];
    
    // 创建句柄
    int nRet = MV_CC_CreateHandle(&m_hCamera, pDeviceInfo);
    if (MV_OK != nRet) {
        SetLastError("Failed to create camera handle: " + GetMVErrorDescription(nRet));
        return false;
    }
    
    // 打开设备
    nRet = MV_CC_OpenDevice(m_hCamera);
    if (MV_OK != nRet) {
        MV_CC_DestroyHandle(m_hCamera);
        m_hCamera = nullptr;
        SetLastError("Failed to open device: " + GetMVErrorDescription(nRet));
        return false;
    }
    
    m_isConnected = true;
    emit ConnectionStatusChanged(true);
    
    // 获取图像尺寸
    MVCC_INTVALUE_EX stParam;
    memset(&stParam, 0, sizeof(MVCC_INTVALUE_EX));
    MV_CC_GetIntValueEx(m_hCamera, "Width", &stParam);
    m_currentParams.width = (int)stParam.nCurValue;
    
    memset(&stParam, 0, sizeof(MVCC_INTVALUE_EX));
    MV_CC_GetIntValueEx(m_hCamera, "Height", &stParam);
    m_currentParams.height = (int)stParam.nCurValue;
    
    qDebug() << "Camera opened successfully, resolution:" 
             << m_currentParams.width << "x" << m_currentParams.height;
    
    return true;
}

bool CameraModule::OpenDeviceBySerialNumber(const std::string& serialNumber)
{
    std::vector<CameraDeviceInfo> devices = EnumerateDevices();
    
    for (size_t i = 0; i < devices.size(); i++) {
        if (devices[i].serialNumber == serialNumber) {
            return OpenDevice(devices[i].deviceIndex);
        }
    }
    
    SetLastError("Camera with serial number " + serialNumber + " not found");
    return false;
}

void CameraModule::CloseDevice()
{
    if (!m_isConnected) {
        return;
    }
    
    if (m_isGrabbing) {
        StopGrabbing();
    }
    
    if (m_hCamera) {
        MV_CC_CloseDevice(m_hCamera);
        MV_CC_DestroyHandle(m_hCamera);
        m_hCamera = nullptr;
    }
    
    m_isConnected = false;
    emit ConnectionStatusChanged(false);
    
    qDebug() << "Camera closed";
}

bool CameraModule::IsConnected() const
{
    return m_isConnected;
}

// ========== 图像采集 ==========

bool CameraModule::StartGrabbing()
{
    if (!m_isConnected) {
        SetLastError("Camera not connected");
        return false;
    }
    
    if (m_isGrabbing) {
        return true; // 已经在采集
    }
    
    int nRet = MV_CC_StartGrabbing(m_hCamera);
    if (MV_OK != nRet) {
        SetLastError("Failed to start grabbing: " + GetMVErrorDescription(nRet));
        return false;
    }
    
    m_isGrabbing = true;
    qDebug() << "Started grabbing";
    return true;
}

void CameraModule::StopGrabbing()
{
    if (!m_isGrabbing) {
        return;
    }
    
    if (m_hCamera) {
        MV_CC_StopGrabbing(m_hCamera);
    }
    
    m_isGrabbing = false;
    qDebug() << "Stopped grabbing";
}

bool CameraModule::IsGrabbing() const
{
    return m_isGrabbing;
}

cv::Mat CameraModule::GrabFrame(int timeoutMs)
{
    cv::Mat image;
    
    if (!m_isConnected) {
        SetLastError("Camera not connected");
        return image;
    }
    
    if (!m_isGrabbing) {
        SetLastError("Camera not grabbing");
        return image;
    }
    
    MV_FRAME_OUT stFrame;
    memset(&stFrame, 0, sizeof(MV_FRAME_OUT));
    
    int nRet = MV_CC_GetImageBuffer(m_hCamera, &stFrame, timeoutMs);
    if (MV_OK != nRet) {
        SetLastError("Failed to get image buffer: " + GetMVErrorDescription(nRet));
        return image;
    }
    
    // 转换为OpenCV Mat
    image = ConvertToMat(&stFrame);
    
    // 释放图像缓存
    MV_CC_FreeImageBuffer(m_hCamera, &stFrame);
    
    return image;
}

bool CameraModule::TriggerSoftware()
{
    if (!m_isConnected) {
        SetLastError("Camera not connected");
        return false;
    }
    
    int nRet = MV_CC_SetCommandValue(m_hCamera, "TriggerSoftware");
    if (MV_OK != nRet) {
        SetLastError("Failed to trigger software: " + GetMVErrorDescription(nRet));
        return false;
    }
    
    return true;
}

// ========== 相机参数设置 ==========

CameraParameters CameraModule::GetParameters() const
{
    return m_currentParams;
}

bool CameraModule::SetParameters(const CameraParameters& params)
{
    if (!m_isConnected) {
        SetLastError("Camera not connected");
        return false;
    }
    
    bool success = true;
    
    if (params.exposureTime > 0) {
        success &= SetExposureTime(params.exposureTime);
    }
    
    if (params.gain >= 0) {
        success &= SetGain(params.gain);
    }
    
    success &= SetTriggerMode(params.triggerMode);
    
    return success;
}

bool CameraModule::SetExposureTime(float exposureTimeUs)
{
    if (!m_isConnected) {
        SetLastError("Camera not connected");
        return false;
    }
    
    int nRet = MV_CC_SetFloatValue(m_hCamera, "ExposureTime", exposureTimeUs);
    if (MV_OK != nRet) {
        SetLastError("Failed to set exposure time: " + GetMVErrorDescription(nRet));
        return false;
    }
    
    m_currentParams.exposureTime = exposureTimeUs;
    qDebug() << "Exposure time set to" << exposureTimeUs << "us";
    return true;
}

bool CameraModule::SetGain(float gain)
{
    if (!m_isConnected) {
        SetLastError("Camera not connected");
        return false;
    }
    
    int nRet = MV_CC_SetFloatValue(m_hCamera, "Gain", gain);
    if (MV_OK != nRet) {
        SetLastError("Failed to set gain: " + GetMVErrorDescription(nRet));
        return false;
    }
    
    m_currentParams.gain = gain;
    qDebug() << "Gain set to" << gain;
    return true;
}

bool CameraModule::SetTriggerMode(bool enable)
{
    if (!m_isConnected) {
        SetLastError("Camera not connected");
        return false;
    }
    
    // 设置触发模式
    int nRet = MV_CC_SetEnumValue(m_hCamera, "TriggerMode", enable ? 1 : 0);
    if (MV_OK != nRet) {
        SetLastError("Failed to set trigger mode: " + GetMVErrorDescription(nRet));
        return false;
    }
    
    m_currentParams.triggerMode = enable;
    qDebug() << "Trigger mode" << (enable ? "enabled" : "disabled");
    return true;
}

cv::Size CameraModule::GetImageSize() const
{
    return cv::Size(m_currentParams.width, m_currentParams.height);
}

// ========== 图像保存 ==========

bool CameraModule::SaveImage(const cv::Mat& image, const std::string& filename)
{
    if (image.empty()) {
        SetLastError("Empty image");
        return false;
    }
    
    bool success = cv::imwrite(filename, image);
    if (!success) {
        SetLastError("Failed to save image to " + filename);
        return false;
    }
    
    qDebug() << "Image saved to" << filename.c_str();
    return true;
}

// ========== 错误处理 ==========

std::string CameraModule::GetLastError() const
{
    return m_lastError;
}

void CameraModule::SetLastError(const std::string& error)
{
    m_lastError = error;
    qDebug() << "[CameraModule Error]" << error.c_str();
    emit ErrorOccurred(QString::fromStdString(error));
}

std::string CameraModule::GetMVErrorDescription(int errorCode)
{
    std::stringstream ss;
    ss << "Error code: 0x" << std::hex << std::setw(8) << std::setfill('0') << errorCode;
    return ss.str();
}

// ========== 私有函数 ==========

cv::Mat CameraModule::ConvertToMat(MV_FRAME_OUT* pFrame)
{
    if (!pFrame || !pFrame->pBufAddr) {
        return cv::Mat();
    }
    
    // 根据像素格式转换
    cv::Mat image;
    
    if (pFrame->stFrameInfo.enPixelType == PixelType_Gvsp_Mono8) {
        // 单通道灰度图
        image = cv::Mat(pFrame->stFrameInfo.nHeight, pFrame->stFrameInfo.nWidth, 
                       CV_8UC1, pFrame->pBufAddr).clone();
    }
    else if (pFrame->stFrameInfo.enPixelType == PixelType_Gvsp_RGB8_Packed) {
        // RGB图像
        cv::Mat temp(pFrame->stFrameInfo.nHeight, pFrame->stFrameInfo.nWidth, 
                    CV_8UC3, pFrame->pBufAddr);
        cv::cvtColor(temp, image, cv::COLOR_RGB2BGR);
    }
    else if (pFrame->stFrameInfo.enPixelType == PixelType_Gvsp_BGR8_Packed) {
        // BGR图像
        image = cv::Mat(pFrame->stFrameInfo.nHeight, pFrame->stFrameInfo.nWidth, 
                       CV_8UC3, pFrame->pBufAddr).clone();
    }
    else {
        // 其他格式，尝试转换为BGR8
        MV_CC_PIXEL_CONVERT_PARAM stConvertParam;
        memset(&stConvertParam, 0, sizeof(MV_CC_PIXEL_CONVERT_PARAM));
        stConvertParam.nWidth = pFrame->stFrameInfo.nWidth;
        stConvertParam.nHeight = pFrame->stFrameInfo.nHeight;
        stConvertParam.pSrcData = (unsigned char*)pFrame->pBufAddr;
        stConvertParam.nSrcDataLen = pFrame->stFrameInfo.nFrameLen;
        stConvertParam.enSrcPixelType = pFrame->stFrameInfo.enPixelType;
        stConvertParam.enDstPixelType = PixelType_Gvsp_BGR8_Packed;
        
        unsigned int nDstBufferSize = stConvertParam.nWidth * stConvertParam.nHeight * 3;
        unsigned char* pDstBuffer = new unsigned char[nDstBufferSize];
        stConvertParam.pDstBuffer = pDstBuffer;
        stConvertParam.nDstBufferSize = nDstBufferSize;
        
        int nRet = MV_CC_ConvertPixelType(m_hCamera, &stConvertParam);
        if (MV_OK == nRet) {
            image = cv::Mat(stConvertParam.nHeight, stConvertParam.nWidth, 
                           CV_8UC3, pDstBuffer).clone();
        }
        
        delete[] pDstBuffer;
    }
    
    return image;
}

QImage CameraModule::ConvertToQImage(MV_FRAME_OUT* pFrame)
{
    if (!pFrame || !pFrame->pBufAddr) {
        return QImage();
    }
    
    MV_CC_PIXEL_CONVERT_PARAM_EX stConvertParam = {0};
    
    // 计算RGB24图像大小
    unsigned int nRgbSize = pFrame->stFrameInfo.nWidth * pFrame->stFrameInfo.nHeight * 3;
    unsigned char* pRgbBuf = new unsigned char[nRgbSize];
    
    // 像素格式转换为RGB24
    stConvertParam.nWidth = pFrame->stFrameInfo.nWidth;
    stConvertParam.nHeight = pFrame->stFrameInfo.nHeight;
    stConvertParam.enSrcPixelType = pFrame->stFrameInfo.enPixelType;
    stConvertParam.pSrcData = (unsigned char*)pFrame->pBufAddr;
    stConvertParam.nSrcDataLen = pFrame->stFrameInfo.nFrameLen;
    stConvertParam.enDstPixelType = PixelType_Gvsp_RGB8_Packed;
    stConvertParam.pDstBuffer = pRgbBuf;
    stConvertParam.nDstBufferSize = nRgbSize;
    
    int nRet = MV_CC_ConvertPixelTypeEx(m_hCamera, &stConvertParam);
    
    QImage image;
    if (MV_OK == nRet)
    {
        // 创建QImage（RGB888格式）
        image = QImage(pRgbBuf, 
                      pFrame->stFrameInfo.nWidth, 
                      pFrame->stFrameInfo.nHeight, 
                      pFrame->stFrameInfo.nWidth * 3,
                      QImage::Format_RGB888).copy();
    }
    else
    {
        qDebug() << "Failed to convert pixel format, error:" << nRet;
    }
    
    delete[] pRgbBuf;
    return image;
}

void CameraModule::GrabThreadProcess()
{
    qDebug() << "Grab thread started";
    
    while (m_bContinuousGrab)
    {
        if (!m_isGrabbing) {
            QThread::msleep(10);
            continue;
        }
        
        MV_FRAME_OUT stImageInfo = {0};
        
        // 获取图像缓冲区
        int nRet = MV_CC_GetImageBuffer(m_hCamera, &stImageInfo, 1000);
        if (MV_OK == nRet)
        {
            // 转换为QImage
            QImage image = ConvertToQImage(&stImageInfo);
            
            if (!image.isNull()) {
                // 发送信号到UI线程
                emit NewImageCaptured(image);
            }
            
            // 释放图像缓冲区
            MV_CC_FreeImageBuffer(m_hCamera, &stImageInfo);
        }
        else if (nRet == MV_E_NODATA) {
            // 无数据，短暂休眠
            QThread::msleep(5);
        }
        else {
            qDebug() << "Failed to get image buffer, error:" << nRet;
            QThread::msleep(10);
        }
    }
    
    qDebug() << "Grab thread stopped";
}

bool CameraModule::StartContinuousGrab()
{
    if (!m_isConnected) {
        SetLastError("Camera not connected");
        return false;
    }
    
    if (m_bContinuousGrab) {
        qDebug() << "Continuous grab already started";
        return true;
    }
    
    // 开始采集
    int nRet = MV_CC_StartGrabbing(m_hCamera);
    if (MV_OK != nRet) {
        SetLastError("Failed to start grabbing: " + GetMVErrorDescription(nRet));
        return false;
    }
    
    m_isGrabbing = true;
    m_bContinuousGrab = true;
    
    // 创建并启动采集线程
    m_pGrabThread = QThread::create([this]() { this->GrabThreadProcess(); });
    m_pGrabThread->start();
    
    qDebug() << "Continuous grab started";
    return true;
}

void CameraModule::StopContinuousGrab()
{
    if (!m_bContinuousGrab) {
        return;
    }
    
    // 停止线程
    m_bContinuousGrab = false;
    
    if (m_pGrabThread) {
        m_pGrabThread->wait(3000);  // 等待最多3秒
        if (m_pGrabThread->isRunning()) {
            m_pGrabThread->terminate();
            m_pGrabThread->wait();
        }
        delete m_pGrabThread;
        m_pGrabThread = nullptr;
    }
    
    // 停止采集
    if (m_isGrabbing) {
        MV_CC_StopGrabbing(m_hCamera);
        m_isGrabbing = false;
    }
    
    qDebug() << "Continuous grab stopped";
}

bool CameraModule::IsContinuousGrabbing() const
{
    return m_bContinuousGrab;
}

} // namespace Hardware

