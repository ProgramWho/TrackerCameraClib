#pragma once
/******************  使用方法  ************************/
//说明：该EmbedWidget作为控件使用（已考虑嵌入后被嵌入应用自己关闭的情况）
//1、添加一个QWidget，并提升为EmbedWidget；
//2、嵌入调用embedExternalWindow，悬浮调用floatWindow
//3、在父对象退出时需调用floatWindow（放在重写的closeEvent中），否则可能会出现嵌入应用隐藏于后台的情况。


#include <QWidget>
#include <QSize>
#include <Windows.h>


// 声明 SetParent 函数
extern "C" HWND __stdcall SetParent(HWND hWndChild, HWND hWndNewParent);

// 声明 MoveWindow 函数
extern "C" BOOL __stdcall MoveWindow(HWND hWnd, int X, int Y, int nWidth, int nHeight, BOOL bRepaint);

// 声明 FindWindow 函数（如果选择通过标题查找）
extern "C" HWND __stdcall FindWindowA(LPCSTR lpClassName, LPCSTR lpWindowName);

// 声明 ShowWindow 函数 (用于启动时最小化)
extern "C" BOOL __stdcall ShowWindow(HWND hWnd, int nCmdShow);

// 声明 GetWindowThreadProcessId 函数 (用于获取进程ID)
extern "C" DWORD __stdcall GetWindowThreadProcessId(HWND hWnd, LPDWORD lpdwProcessId);

// 用于在 EnumWindows 循环中传递搜索参数和结果的结构体
struct EnumSearchData {
	QString targetTitlePart; // 目标标题包含的字符串
	HWND foundHwnd = NULL;   // 找到的窗口句柄
	DWORD processId = 0;     // 找到的窗口对应的进程ID
};


// 这是一个结构体，用于在回调函数和主函数之间传递数据
struct ChildWindowInfo {
	bool foundEmbeddedApp = false;
};

// EnumWindows 的回调函数原型
BOOL CALLBACK EnumWindowsProc(HWND hwnd, LPARAM lParam);


class EmbedWidget : public QWidget {
	Q_OBJECT // 宏，必须添加到所有使用信号、槽或属性的类中

public:
	EmbedWidget(QWidget* parent = nullptr);
	~EmbedWidget();


	//嵌入：如果主窗口标题字符串（部分字符串即可）存在则直接嵌入，否则先启动exePath路径对应的应用
	bool embedExternalWindow(const QString& exePath, const QString& mainWindowTitle);

	void floatWindow();//悬浮



	//检查是否有嵌入的窗口，针对嵌入后自己嵌入应用自己关闭的情况
	bool isHasSubWindow();

private:

	DWORD                       m_processId = 0;
	HWND                        m_externalWindowHandle = NULL;
	bool                        m_isEmbedded = false;
	bool                        m_isFinished = false;
	
	QString                     m_exePath = "";
	QString                     m_mainWindowTitle = "";


	HWND findExternalWindow(const QString& mainWindowTitle);
	void handleWidgetResize(const QSize& newSize);
	

	bool isHasME();

	void launchExe(QString exePath);	
	bool embed();

public slots:
	void on_embedWindow();
	

protected:
	void resizeEvent(QResizeEvent* event) override;		
};
