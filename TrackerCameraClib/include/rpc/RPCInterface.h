#ifndef RPCINTERFACE_H
#define RPCINTERFACE_H

// Qt
#include <QObject>

#include "RpcUtil.hpp"
#include <string>
#include <vector>

class RPCInterface {
public:

    //此函数为空函数，用于client检测连接上的server是否是rpc server
    static void  rpcServerCheck();



    /*
     *
     *仪器
     *
     */

    // 查询仪器数量：集合名称
    static int  getInstrumentCount(std::string colName);

    // 查询是否有某仪器：集合名，仪器名称
    static bool isHasInstrument(std::string colName,
                                std::string instrumentName);

    // 获取所有仪器名称：集合名
    static std::vector<std::string> getAllInstrument(std::string colName);

    // 修改仪器名称（重命名）：集合名，旧名称，新名称
    static void                    renameInstrument(std::string colName,
                                                    std::string instrumentName,
                                                    std::string newInstrumentName);

    //删除仪器：集合名，仪器名称;
    static bool deleteInstrument(std::string colName,
                                 std::string instrumentName);

    // 增加仪器：集合名，仪器名称，仪器类型（901或930/960型号）
    //"960/930"
    //"Leica_AT901"
    static bool addInstrument(std::string colName,
                              std::string instrumentName,
                              std::string instrumentType);

    static bool connectAndInitInstrument(std::string colName,
                                         std::string instrumentName,
                                         std::string ipAddr,
                                         bool        isSimulator);

    // 仪器连接：ip地址，集合，仪器名称，是否启动模拟
    // 一般用于中途断开重连，作用是启动副界面
    static bool connectInstrument(std::string colName,
                                  std::string instrumentName,
                                  std::string ipAddr,
                                  bool        isSimulator);

    // 仪器初始化：集合名，仪器名称
    static bool disconnectInstrument(std::string colName,
                               std::string instrumentName);

    // 仪器初始化：集合名，仪器名称
    static bool initInstrument(std::string colName,
                               std::string instrumentName);

    // 回鸟巢：集合名，仪器名称
    static void home(std::string colName,
                     std::string instrumentName);

    // 仪器是否连接：集合名，仪器名称
    static bool isInstrumentConnected(std::string colName,
                                      std::string instrumentName);


    /*
     *
     *点集合、点组合、点
     *
     */

    // 增加一个集合
    static void addCollection(std::string colName);

    // 查询一个集合内是否有某个点组
    static bool isHasGroup(std::string colName,
                                std::string groupName);

    // 增加一个新点组
    static void addNewGroup(std::string colName,
                            std::string groupName);

    // 增加一组点组
    static void addNewGroups(std::string             colName,
                             std::vector<std::string>groupNames);

    // 增加点
    static void addPoint(std::string colName,
                         std::string groupName,
                         std::string pointName,
                         double      X,
                         double      Y,
                         double      Z);
    static void addPoints(std::string          colName,
                          std::string          groupName,
                          std::vector<RpcPoint>pts);


    //删除集合
    static void deleteCollection(std::string colName);

    //删除点组
    static void deleteGroup(std::string colName,
                            std::string groupName);
    static void deleteGroups(std::string             colName,
                             std::vector<std::string>groupNames);

    //删除点
    static void deletePoint(std::string colName,
                            std::string groupName,
                            std::string pointName);
    static void deletePoints(std::string             colName,
                             std::string             groupName,
                             std::vector<std::string>pointNames);

    // 清空一个点组下的所有点
    static void clearGroupPoint(std::string colName,
                                std::string groupName);

    // 获取所有点集合名
    static std::vector<std::string> getAllColNames();

    // 获取所有点组合名称：集合名称
    static std::vector<std::string> getAllGroupNames(std::string colName);

    // 获取一个点组中点的个数
    static int                     getPointCount(std::string colName,
                                                 std::string groupName);

    // 获取某一点组合下的所有点名：点集合、点组合名
    static std::vector<std::string> getAllPointNames(std::string colName,
                                                    std::string groupName);

    // 获取某一点组合下的所有点名：包含点名、XYZ坐标
    static std::vector<RpcPoint> getAllPointInfo(std::string colName,
                                                std::string groupName);


    // 点集合重命名
    static void renameCollection(std::string colName,
                                 std::string newColName);

    // 点组重命名
    static void renameGroup(std::string colName,
                            std::string groupName,
                            std::string newGroupName);

    // 点重命名
    static void renamePoint(std::string colName,
                            std::string groupName,
                            std::string ptName,
                            std::string newPtName);

    //复制点组：旧集合名、旧点组名、新集合、新点组名、如果存在是否覆盖
    static void copyPointGroup(std::string colName,
                               std::string groupName,
                               std::string newColName,
                               std::string newGroupName,
                               bool        isOverwriteIfExist);

    // 从txt中导入点组：txt路径、集合、点组
    static void importPointFromFile(std::string filePath,
                                    std::string colName,
                                    std::string groupName);

    // 从一个实测点获取其温度信息：集合名、点组名、点名，输出信息有温度、压强、湿度
    static AirInfo getAirInfoFromPoint(std::string colName,
                                       std::string groupName,
                                       std::string pointName);


    /*
     *
     *工程
     *
     */

    // 保存工程,不带模型，为避免带模型保存工程需要较长时间
    static void saveProject(std::string prjPath);

   // 保存工程带模型
    static void saveProjectWithModel(std::string prjPath);


    /*
     *
     * 测量
     *
     */

    // 定位：弹出定位界面
    static void locate(std::string instruColName,
                       std::string instruName,
                       std::string refColName,
                       std::string refGpName,
                       std::string actualColName,
                       std::string actualGpName);
                       


                       
    // 定位：弹出定位界面，需要返回结果
    //说明:没有完成最终转换（例如不足三个点，或中途退出）情况下，TransformResult中的TransformMatrix为空、MaxLength为-1
    static TransformResult locateWithResult(std::string instruColName,
                       std::string instruName,
                       std::string refColName,
                       std::string refGpName,
                       std::string actualColName,
                       std::string actualGpName);




    // 手动测量：靶球接到光直接测
    static void manualMeasure(std::string instruColName,
                              std::string instruName,
                              std::string actualColName,
                              std::string actualGpName,
                              std::string actualPtName);

    // 指向
    static void pointAt(std::string instruColName,
                        std::string instruName,
                        double      X,
                        double      Y,
                        double      Z);

    // 测量已存在点：相当于指向+测量，参数有仪器集合、仪器名称、参考集合、参考点组、参考点名称、实测集合、实测点组、实测点名
    static void measureExistingPoint(std::string instruColName,
                                     std::string instruName,
                                     std::string refColName,
                                     std::string refGpName,
                                     std::string refPtName,
                                     std::string actualColName,
                                     std::string actualGpName,
                                     std::string actualPtName);

    // 自动测量：选择一个仪器自动测量一组点，参数有仪器集合、仪器名、参考集合、参考点组、实测集合、实测点组
    static void autoMeasureGroupPoint(std::string instruColName,
                                      std::string instruName,
                                      std::string refColName,
                                      std::string refGpName,
                                      std::string actualColName,
                                      std::string actualGpName);

    // 点组最佳拟合变换：点名一样是点对，否则不参与变换计算，参数有参考集合、参考点组、实测集合、实测点组，输出结果有4*4矩阵（最好还有最大绝对值偏差、RMS偏差、比例系数、XYZ平移值以及Rx、Ry、Rz旋转值（对应Roll、Pitch、Yaw））
    // 返回值为4*4矩阵，放在一个长度为16的list中：结果目前是按列排
    static TransformResult calculateTransformMatrix(std::string refColName,
                                                    std::string refGpName,
                                                    std::string actualColName,
                                                    std::string actualGpName);

    // 根据变换矩阵T变换点组：输入参数有4*4变换矩阵、比例系数；
    static void transformPointGroup(TransformResult tranform,
                                    std::string     colName,
                                    std::string     groupName);


    // 根据参考、实测点组计算带有固定角和平移的转换结果
    static TransformResult getFixedXYZTransformation(std::string refColName,
                                                    std::string refGpName,
                                                    std::string actualColName,
                                                    std::string actualGpName);
    // 根据参考、实测点组计算带有欧拉角和平移的转换结果
    static TransformResult getEulerXYZTransformation(std::string refColName,
                                                    std::string refGpName,
                                                    std::string actualColName,
                                                    std::string actualGpName);       





    // 基于权重的点组最佳拟合变换：点名一样是点对，否则不参与变换计算，参数有参考集合、参考点组、实测集合、实测点组，输出结果有4*4矩阵（最好还有最大绝对值偏差、RMS偏差、比例系数、XYZ平移值以及Rx、Ry、Rz旋转值（对应Roll、Pitch、Yaw））
    //weightPts:各点权重，需要根据点名匹配，如果有点没匹配到，改点XYZ的权重就默认为1
    // 返回值为4*4矩阵，放在一个长度为16的list中
    static TransformResult calculateTransformMatrixWithWeight(std::string refColName,
                                                    std::string refGpName,
                                                    std::string actualColName,
                                                    std::string actualGpName,
                                                    std::vector<RpcPoint> weightPts);

    // 基于权重，根据参考、实测点组计算带有固定角和平移的转换结果
    //weightPts:各点权重，需要根据点名匹配，如果有点没匹配到，改点XYZ的权重就默认为1
    static TransformResult getFixedXYZTransformationWithWeight(std::string refColName,
                                                    std::string refGpName,
                                                    std::string actualColName,
                                                    std::string actualGpName,
                                                    std::vector<RpcPoint> weightPts);
    // 基于权重的，根据参考、实测点组计算带有欧拉角和平移的转换结果
    //weightPts:各点权重，需要根据点名匹配，如果有点没匹配到，改点XYZ的权重就默认为1
    static TransformResult getEulerXYZTransformationWithWeight(std::string refColName,
                                                    std::string refGpName,
                                                    std::string actualColName,
                                                    std::string actualGpName,
                                                    std::vector<RpcPoint> weightPts);       
                                                    
                                                    
                                                    

                                                    




    //通过一组实测点计算表面孔圆心位置
    //planePtsGroupName：用于拟合平面的待测表面靶球点
    //holePoint：孔上测的靶球点
    //distance：为得到最终的孔圆心位置，投影点往法向（孔上测点一侧）偏移的距离
    //holeCenterPointName:最终生成的孔圆心点坐标
    static void calculateHoleCenter(std::string        colName,
                               std::string             planePtsGroupName,
                              std::vector<std::string> planePtNames,
                              std::string              holePointGroupName,
                                 std::string           holePtName,
                                 double                distance,
                                 std::string           resultGroupName,
                                 std::string           holeCenterPointName);
    
  
    //拟合对象，目前只有通过点拟合平面
	// geometryType options: 
	// "Line", "Plane", "Circle", "Sphere", "Cylinder", 
	// "Cone", "Paraboloid", "Ellipse", "Slot", 
    static void geometryFitByGroup(std::string         colName,
                                    std::string    pointGroupName,
                                    std::string    geometryName,
                                    std::string    geometryType);
    
    
    //将点投影到对象得到投影点（放在colName，groupName_resultPt中）
    // 输入点：colName，groupName_inputPt内的点
    // 投影对象：geometryType类型，名称为geometryName的对象，目前只支持Plane
    // 最终的投影点：放在colName，groupName_resultPt点组中
	// geometryType options: 
	// "Line", "Plane", "Circle", "Sphere", "Cylinder", 
	// "Cone", "Paraboloid", "Ellipse", "Slot", 
    static void projectPointOnGeometry(std::string         colName,
		                            std::string    groupName_inputPt,
                                    std::string    geometryName,
		                            std::string    geometryType,		                           
		                            std::string    groupName_resultPt);

    //删除几何体
	// geometryType options: 
	// "Line", "Plane", "Circle", "Sphere", "Cylinder", 
	// "Cone", "Paraboloid", "Ellipse", "Slot", 
	static void deleteGeometry(std::string         colName,
		                        std::string        geometryName,
		                        std::string        geometryType);

                                
     //查询几何体是否存在
	// geometryType options: 
	// "Line", "Plane", "Circle", "Sphere", "Cylinder", 
	// "Cone", "Paraboloid", "Ellipse", "Slot", 
	static bool isGeometryExist(std::string         colName,
                                std::string        geometryName,
		                        std::string        geometryType);



    /*
     *
     * 坐标系
     *
     */

    // 创建坐标系（输入）
    static void addFrame(std::string colName,
                         std::string frameName,
                         double      X,
                         double      Y,
                         double      Z,
                         double      RX,
                         double      RY,
                         double      RZ);

    // 删除坐标系
    static void deleteFrame(std::string colName,
                            std::string frameName);

    // 修改坐标系属性
    static void setFrameProperties(std::string colName,
                                   std::string frameName,
                                   double      dX,
                                   double      dY,
                                   double      dZ,
                                   double      rotX,
                                   double      rotY,
                                   double      rotZ);

    // 复制坐标系
    static void copyFrame(std::string colName,
                          std::string frameName,
                          std::string colNewName,
                          std::string frameNewName);

    // 设置工作坐标系
    static void setWorkingFrame(std::string colName,
                                std::string frameName);

private:

    // 与副界面GBK数据对接使用
    static QString                 transQString(std::string& str);

    static QVector<QString>        transQString(
        const std::vector<std::string>& arrStr);

    static std::string             transStdString(QString str);

    static std::vector<std::string> transStdString(QVector<QString>& arrStr);
};

#endif // RPCINTERFACE_H
