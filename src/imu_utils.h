#ifndef IMU_UTILS_H
#define IMU_UTILS_H

#include <string>
#include <vector>
#include <map>

// 假设这些结构体和类在其他地方定义
// 如果需要，可以包含相应的头文件
struct Vector3 {
    double x, y, z;
};

struct TimeIMU {
    Vector3 gyro;
    Vector3 accl;
    Vector3 magn;
    double timestamp_ms;
};

// IMU方向设置工具函数
void set_imu_orientation(std::vector<TimeIMU>& raw_imu, std::string oriention);

// IMU旋转工具函数
void set_imu_rotation(std::vector<TimeIMU>& raw_imu, double rotX, double rotY, double rotZ);

// 设置平滑强度工具函数
void set_smooth_strength(double& smooth_strength, int perc);

// 字符串分割工具函数
void string_split(std::vector<std::string>& parts, std::string line, std::string delim);

// 从CSV文件加载陀螺仪数据
void load_gyro_data(std::vector<TimeIMU>& raw_imu, std::string url_csv, std::string axis_orientation = "XYZ");

#endif // IMU_UTILS_H
