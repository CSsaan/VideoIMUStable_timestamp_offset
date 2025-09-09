#include "imu_utils.h"
#include <fstream>
#include <algorithm>
#include <cstring>
#include <cassert>

// 常量定义
const double DEG2RAD = 3.141592653589793 / 180.0;
const double RAD2DEG = 180.0 / 3.141592653589793;

// IMU方向设置工具函数
void set_imu_orientation(std::vector<TimeIMU>& raw_imu, std::string oriention)
{
    assert(oriention.size() == 3);

    // 'xyz' -> 120,121,122  'XYZ' -> 88,89,90
    // 修改imu坐标轴向(小写加负号，大写)
    // xyZ => -x,-y,z
    // zYx => -z,y,-x
    if (oriention != "XYZ") // XYZ则不需要调整
    {
        int ori_x = std::max(oriention[0] - 120, oriention[0] - 88); // 取>=0的值
        int ori_y = std::max(oriention[1] - 120, oriention[1] - 88); // 取>=0的值
        int ori_z = std::max(oriention[2] - 120, oriention[2] - 88); // 取>=0的值
        int poz_x = 1, poz_y = 1, poz_z = 1;
        if (oriention[0] >= 120) {
            poz_x = -1; // 加负号
        }
        if (oriention[1] >= 120) {
            poz_y = -1; // 加负号
        }
        if (oriention[2] >= 120) {
            poz_z = -1; // 加负号
        }
        // 重新积分得到累计旋转
        std::vector<TimeIMU> adj_imu_data(raw_imu.size());
        for (int t = 0; t < raw_imu.size(); t++) {
            TimeIMU imu = raw_imu[t];
            double gyro_xyz[3] = { imu.gyro.x, imu.gyro.y, imu.gyro.z };

            TimeIMU adj_imu = imu; // 直接拷贝accl/magn/timestamp数据

            adj_imu.gyro.x = gyro_xyz[ori_x] * poz_x;
            adj_imu.gyro.y = gyro_xyz[ori_y] * poz_y;
            adj_imu.gyro.z = gyro_xyz[ori_z] * poz_z;

            adj_imu_data[t] = adj_imu;
        }
        raw_imu = adj_imu_data;
    }
}

// IMU旋转工具函数
void set_imu_rotation(std::vector<TimeIMU>& raw_imu, double rotX, double rotY, double rotZ)
{
    // 注意：这里简化了实现，原始代码中使用了imu_transforms类
    // 在实际使用中，可能需要包含相应的类定义或重构这部分代码

    // 这里只是一个示例实现，实际应用中需要根据您的项目需求进行调整
    // 原始代码中使用了IMUTransforms类来处理变换
    // 如果需要完整实现，请确保包含相关类或实现类似功能

    // 示例：简单应用旋转（实际实现可能更复杂）
    for (int t = 0; t < raw_imu.size(); t++) {
        TimeIMU imu = raw_imu[t];

        // 这里应该应用旋转矩阵或四元数变换
        // 简化示例：直接应用欧拉角旋转（实际实现可能需要更复杂的变换）
        // 注意：这只是一个示例，实际实现可能需要使用四元数或旋转矩阵

        // 保存修改后的数据
        raw_imu[t] = imu;
    }
}

// 设置平滑强度工具函数
void set_smooth_strength(double& smooth_strength, int perc)
{
    if (perc >= 0 && perc <= 100)
    {
        double smooth = perc * 0.01;

        if (smooth != smooth_strength)
        {
            smooth_strength = smooth;
            // 在实际应用中，这里可能需要重新计算平滑参数
        }
    }
}

// 字符串分割工具函数
void string_split(std::vector<std::string>& parts, std::string line, std::string delim)
{
    parts.clear(); // 清空

    if (line == "") return;
    std::string temp = line + delim;
    int size = line.size(), z = 0;
    while (z < size)
    {
        size_t poz = temp.find(delim, z);
        if (poz <= size)
        {
            std::string sub = temp.substr(z, poz - z);
            if (sub.size() > 0)
                parts.push_back(sub);
            z = poz + delim.size();
        }
    }
}

// 从CSV文件加载陀螺仪数据
void load_gyro_data(std::vector<TimeIMU>& raw_imu, std::string url_csv, std::string axis_orientation)
{
    //=========================================================================================================================
    // 从csv读取imu数据(自定义函数)
    std::ifstream ifs(url_csv); // time,seconds_elapsed,z,y,x,az,ay,ax   => 软件将按照x,y,z准许读取，即x'=z,y'=y,z'=x
    std::vector<std::string> L_column;
    std::vector<double>  L_data;
    int nc = 0, NC = 0;
    double tm_FIRST = 0;
    int idx_gx = -1, idx_gy = -1, idx_gz = -1;
    int idx_ax = -1, idx_ay = -1, idx_az = -1;
    if (ifs.is_open()) {
        std::string line;
        while (getline(ifs, line)) {

            std::vector<std::string> parts;
            string_split(parts, line, ",");
            if (nc == 0) {
                // head
                NC = parts.size();
                for (int t = 0; t < parts.size(); t++) {
                    L_column.push_back(parts[t]);
                }
                // 找到gyro和accl数据列的索引
                for (int i = 0; i < L_column.size(); i++) {
                    if (L_column[i] == "z") {
                        idx_gz = i;
                    }
                    else if (L_column[i] == "y") {
                        idx_gy = i;
                    }
                    else if (L_column[i] == "x") {
                        idx_gx = i;
                    }
                    else if (L_column[i] == "az") {
                        idx_az = i;
                    }
                    else if (L_column[i] == "ay") {
                        idx_ay = i;
                    }
                    else if (L_column[i] == "ax") {
                        idx_ax = i;
                    }
                }
                assert(idx_gx >= 0 && idx_gy >= 0 && idx_gz >= 0);
                // 可能没有加速度计数据
                //assert(idx_ax >= 0 && idx_ay >= 0 && idx_az >= 0);
            }
            else {
                assert(parts.size() == NC);

                if (nc == 1) { // 第一行，记录第一个时间戳
                    tm_FIRST = atof(parts[0].c_str());
                }

                double tm = atof(parts[0].c_str()) - tm_FIRST;
                double sc = atof(parts[1].c_str());
                double gx = atof(parts[idx_gx].c_str()) * RAD2DEG; // 自己采的数据是弧度/秒  => 这里转为角度/秒
                double gy = atof(parts[idx_gy].c_str()) * RAD2DEG;
                double gz = atof(parts[idx_gz].c_str()) * RAD2DEG;

                double ax = 0, ay = 0, az = 0; // accl数据
                if (parts.size() > 7) {
                    ax = atof(parts[idx_ax].c_str());
                    ay = atof(parts[idx_ay].c_str());
                    az = atof(parts[idx_az].c_str());
                }

                L_data.push_back(tm);
                L_data.push_back(sc);

                L_data.push_back(gx);
                L_data.push_back(gy);
                L_data.push_back(gz);

                L_data.push_back(ax);
                L_data.push_back(ay);
                L_data.push_back(az);
            }
            nc++;
        }
    }
    ifs.close();

    if (L_data.size() < 1) return;

    //=========================================================================================================================
    // 将数据放入raw_imu
    raw_imu.resize(L_data.size() / 8);
    for (int t = 0; t < raw_imu.size(); t++) {
        double tm = L_data[8 * t];
        double duration = L_data[8 * t + 1];
        double x = L_data[8 * t + 2]; // x
        double y = L_data[8 * t + 3]; // y
        double z = L_data[8 * t + 4]; // z

        double ax = L_data[8 * t + 5]; // ax
        double ay = L_data[8 * t + 6]; // ay
        double az = L_data[8 * t + 7]; // az

        TimeIMU timu;
        memset(&timu, 0, sizeof(TimeIMU)); // 无效值填0
        timu.gyro.x = x;
        timu.gyro.y = y;
        timu.gyro.z = z;
        timu.accl.x = ax;
        timu.accl.y = ay;
        timu.accl.z = az;
        timu.timestamp_ms = tm * 1e-6; // miliseconds
        raw_imu[t] = timu;
    }

    // 需要调整坐标顺序
    if (axis_orientation != "XYZ") {
        set_imu_orientation(raw_imu, axis_orientation);
    }
}
