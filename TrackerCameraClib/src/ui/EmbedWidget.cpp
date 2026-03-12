#pragma execution_character_set("utf-8")
#include "ui/EmbedWidget.h"

#include <QResizeEvent>
#include <iostream>
#include <QDebug>
#include <QProcess>
#include <QTimer>
#include <QCoreApplication>
#include <QThread>
#include <QFileInfo>
#include <TlHelp32.h> // 需要包含此头文件来使用 Process Status API 获取进程信息 (如果需要)

#include <chrono>

// 包含 Windows API 头文件 (仅限 Windows 平台)
#ifdef Q_OS_WIN
#include <windows.h>
#endif

// 声明 GetWindowThreadProcessId 函数
extern "C" DWORD __stdcall GetWindowThreadProcessId(HWND hWnd, LPDWORD lpdwProcessId);

// 声明 GetWindowTextA 函数
extern "C" int __stdcall GetWindowTextA(HWND hWnd, LPSTR lpString, int nMaxCount);

// 声明 IsWindowVisible 函数
extern "C" BOOL __stdcall IsWindowVisible(HWND hWnd);


// EnumWindows 的回调函数实现
BOOL CALLBACK EnumWindowsProc(HWND hwnd, LPARAM lParam)
{
	EnumSearchData* searchData = reinterpret_cast<EnumSearchData*>(lParam);

	// 1. 检查窗口是否可见（通常主窗口是可见的）
	if (!IsWindowVisible(hwnd)) {
		return TRUE; // 继续枚举下一个窗口
	}

	// 2. 获取窗口标题
	const int MAX_TITLE_LENGTH = 256;
	char titleBuffer[MAX_TITLE_LENGTH];
	GetWindowTextA(hwnd, titleBuffer, MAX_TITLE_LENGTH);

	QString windowTitle = QString::fromLocal8Bit(titleBuffer);

	// 3. 检查窗口标题是否包含目标字符串 (类似于 C# 的 Contains)
	if (windowTitle.contains(searchData->targetTitlePart, Qt::CaseInsensitive))
	{
		// 4. 找到匹配的窗口
		DWORD processId = 0;
		GetWindowThreadProcessId(hwnd, &processId);

		// 5. 存储结果
		searchData->foundHwnd = hwnd;
		searchData->processId = processId;

		return FALSE; // 停止枚举
	}

	return TRUE; // 继续枚举下一个窗口
}

// 1. 定义 EnumChildWindows 的回调函数
//仅仅用于检查是否有子窗口，如果进入该回调函数，则代表有子窗口（嵌入）
BOOL CALLBACK EnumChildProc(HWND hwnd, LPARAM lParam) 
{
	ChildWindowInfo* info = reinterpret_cast<ChildWindowInfo*>(lParam);
	info->foundEmbeddedApp = true;

	// 返回 FALSE 停止遍历
	return FALSE;
}


// ... 构造函数初始化 ...
EmbedWidget::EmbedWidget(QWidget* parent) : QWidget(parent)
{
	
}

EmbedWidget::~EmbedWidget()
{
	m_isFinished = true;
	floatWindow();
}

void EmbedWidget::resizeEvent(QResizeEvent* event) {
	// 2. 在 resizeEvent 中发射自定义信号
	handleWidgetResize(event->size());

	// 3. 调用父类实现
	QWidget::resizeEvent(event);
}


void EmbedWidget::floatWindow()
{
	if (m_externalWindowHandle != NULL)
	{
		SetParent(m_externalWindowHandle, NULL);
		m_isEmbedded = false;
	}
}

// 查找外部窗口（通过标题，类似于C#中的MainWindowTitle）
HWND EmbedWidget::findExternalWindow(const QString& mainWindowTitle)
{
	EnumSearchData data;
	data.targetTitlePart = mainWindowTitle;

	// 枚举所有顶级窗口，并传递搜索数据
	// EnumWindowsProc 是上面定义的全局回调函数
	EnumWindows(EnumWindowsProc, reinterpret_cast<LPARAM>(&data));

	// 存储进程ID以供后续使用
	m_processId = data.processId;

	return data.foundHwnd;
}

bool EmbedWidget::isHasME()
{
	using std::chrono::high_resolution_clock;
	using std::chrono::milliseconds;

	high_resolution_clock::time_point beginTime = high_resolution_clock::now();


	//判断

	auto whd = findExternalWindow("测量执行");
	bool isHas = whd != NULL;


	high_resolution_clock::time_point endTime = high_resolution_clock::now();
	milliseconds timeInterval = std::chrono::duration_cast<milliseconds>(endTime - beginTime);
	//qDebug() << "查询耗时:" << timeInterval.count() << "ms";

	return isHas;
}

bool EmbedWidget::embed()
{
	// 1. 尝试查找外部窗口
	m_externalWindowHandle = findExternalWindow(m_mainWindowTitle);

	if (m_externalWindowHandle == NULL) return false;

	// 设置外部窗口的父窗口句柄 (SetParent(m_SAProcess.MainWindowHandle, panel.Handle))
		// m_parentWidget->winId() 返回 Qt 窗口的 HWND
	if (SetParent(m_externalWindowHandle, (HWND)this->winId()) == NULL)
	{
		qCritical() << "Failed to set parent window (SetParent failed).";
		return false;
	}


	// 确保外部窗口可见
	ShowWindow(m_externalWindowHandle, SW_MAXIMIZE); // SW_SHOWNA = 8
	

	m_isEmbedded = isHasSubWindow();;

	return m_isEmbedded;
}

// 嵌入外部窗口的核心逻辑
bool EmbedWidget::embedExternalWindow(const QString& exePath, const QString& mainWindowTitle)
{
	//如果有子窗口（嵌入的窗口），则退出
	if (isHasSubWindow()) return true;

	m_exePath = exePath;
	m_mainWindowTitle = mainWindowTitle;

	//if (m_isEmbedded) return false;

	// 1. 尝试查找外部窗口
	m_externalWindowHandle = findExternalWindow(mainWindowTitle);

	if (m_externalWindowHandle == NULL)
	{
		launchExe(exePath);
	}
	else
	{
		qDebug() << "External application found. Embedding...";
		
		return embed();
	}
}

void EmbedWidget::handleWidgetResize(const QSize& newSize)
{
	//static int count = 0;
	//qDebug() << "handleWidgetResize:" << ++count;
	if (m_externalWindowHandle != NULL && m_isEmbedded)
	{
		int width = newSize.width();
		int height = newSize.height();

		// **关键步骤：使用 MoveWindow 调整外部窗口的大小和位置**
		// MoveWindow(HWND hWnd, int X, int Y, int nWidth, int nHeight, BOOL bRepaint)
		// 外部窗口的 (X, Y) 坐标相对于父窗口，通常从 (0, 0) 开始

		MoveWindow(m_externalWindowHandle, 0, 0, width, height, TRUE);
		qDebug() << "External window resized to:" << width << "x" << height;
	}
}

void EmbedWidget::launchExe(QString exePath)
{
	if (!QFile::exists(exePath)) return;

	// 2. 外部程序未启动，启动它 (sa没启动的话就启动exe)

	QProcess* process = new QProcess(this);

	// 设置启动参数
	process->setProgram(exePath);
	process->setArguments(QStringList()); // param is empty

	// 设置工作目录为 exe 所在目录
	QFileInfo fileInfo(exePath);
	process->setWorkingDirectory(fileInfo.absolutePath());

	m_isEmbedded = isHasSubWindow();
	process->startDetached();

	// 为了美观,启动的时候最小化程序 (ProcessWindowStyle.Minimized)
	// 注意: QProcess 启动时不直接支持 WindowStyle，但我们可以在启动后马上用 ShowWindow 实现最小
	std::thread td([&]() {
		while (!m_isFinished && !m_isEmbedded)
		{
			if (isHasME())
			{
				QMetaObject::invokeMethod(this, "on_embedWindow", Qt::QueuedConnection, QGenericArgument());
				break;
			}
			QThread::msleep(10);
		}
		});
	td.detach();

	

}


void EmbedWidget::on_embedWindow()
{
	embed();
}





/**
 * @brief 遍历给定 QWidget 的子窗口，判断是否有嵌入的外部应用窗口。
 * @param hostWidget 宿主 QWidget。
 * @param targetPid 外部嵌入应用的进程 ID (PID)。
 * @return 如果找到匹配的外部应用窗口，返回 true。
 */
bool EmbedWidget::isHasSubWindow() {

	// 2. 获取 Qt QWidget 的 HWND
	HWND hostHwnd = (HWND)this->winId();
	if (hostHwnd == NULL) {
		return false;
	}

	ChildWindowInfo info;

	// 3. 调用 EnumChildWindows
	// 将结构体指针作为 LPARAM 传递给回调函数
	//如果没有子窗口，将不会调用回调函数
	EnumChildWindows(
		hostHwnd,
		EnumChildProc,
		reinterpret_cast<LPARAM>(&info)
	);

	return info.foundEmbeddedApp;
}
