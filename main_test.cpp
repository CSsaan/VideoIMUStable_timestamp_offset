#include <fstream>
#include <opencv2/core.hpp>
#include "ffmpeg_video_rw.h"  // 读写mp4文件(可以读取每帧视频的时间戳)

// #include "stab_header.h"
#include "imu_utils.h"

using namespace cv;
using namespace std;

#define USE_TEST_DATA 1

/**
 * @brief 棋盘格校正
 * @param url_video_chessboard 棋盘格校正的视频
 * @param chessboard_grid_X 棋盘格横向角点数
 * @param chessboard_grid_Y 棋盘格纵向角点数
 * @param K 输出内参数
 * @param coff 输出畸变参数
 * @param err_rms 输出RMS
 * @return true: 成功, false: 失败
 */
extern bool rectify_camera_params_coff(string url_video, int gridX, int gridY, double* camera_params, double* camera_coff, double* rms);

/**
 * @brief 时间戳偏移量计算
 * @param url_video 视频文件
 * @param raw_imu IMU数据
 * @param K 内参数
 * @param coff 畸变参数
 * @param calib_dimension 棋盘格校正的视频分辨率
 * @param timestamp_offset_list 时间戳偏移量列表
 * @return true: 函数成功, false: 函数失败
 */
extern bool do_camera_imu_sync_timestamp_offset(const string& url_video, const vector<TimeIMU>& raw_imu, const double* K, const double* coff, const cv::Size& calib_dimension, map<int64_t, double>& timestamp_offset_list);

bool camera_K_coff_calibrate(string url_video_chessboard, int chessboard_grid_X, int chessboard_grid_Y, double* K, double* coff, double* err_rms) {
    if (url_video_chessboard.empty() || chessboard_grid_X <= 0 || chessboard_grid_Y <= 0 || !K || !coff || !err_rms) {
        printf("Error: invalid input parameters.\n");
        return false;
    }
    return rectify_camera_params_coff(url_video_chessboard, chessboard_grid_X, chessboard_grid_Y, K, coff, err_rms);
}

bool camera_imu_sync_timestamp_offset(string url_video, string url_imu, const double* K, const double* coff, const cv::Size& calib_dimension, map<int64_t, double>& timestamp_offset_list) {
    if (url_video.empty() || url_imu.empty() || !K || !coff) {
        printf("Error: invalid input parameters.\n");
        return false;
    }
	vector<TimeIMU> raw_imu;
    load_gyro_data(raw_imu, url_imu, "XYZ");
    if (raw_imu.size() < 1) {
        return false;
    }

    // VideoCapture cap(url_video);
    // if (!cap.isOpened()) { return false; }
    ffmpeg_video_capture cap(url_video);
    if (!cap.is_open()) { 
		return false; 
	}
    return do_camera_imu_sync_timestamp_offset(url_video, raw_imu, K, coff, calib_dimension, timestamp_offset_list);
}



int main() {
    // 需计算参数
    double K[9], coff[4], err_rms;             // 内参数&畸变参数
    map<int64, double> timestamp_offset_list;  // 时间戳偏移量

    // stab_video_imu stab;

    // --------------------------------------------------------------
    // 1.棋盘格-镜头内参计算与校正
    // --------------------------------------------------------------
    /**/
    int chessboard_grid_X = 14, chessboard_grid_Y = 8;  // 14*8  9*6
    const std::string video_path = "data/data_CHESS_BOARD/VID_20250416_160512.mp4";

    bool ret = camera_K_coff_calibrate(video_path, chessboard_grid_X, chessboard_grid_Y, K, coff, &err_rms);
    if (ret) {
        printf("K: \n");
        for (int i = 0; i < 9; i++) {
            printf("%f, ", K[i]);
        }
        printf("\ncoff: \n");
        for (int i = 0; i < 4; i++) {
            printf("%f, ", coff[i]);
        }
        printf("\n\n");
    } else {
        fprintf(stderr, "Error: Failed to calibrate camera parameters.\n");
        return -1;
    }
	

    // --------------------------------------------------------------
    // 2.时间戳偏移量计算
    // --------------------------------------------------------------
    timestamp_offset_list.clear();
#if USE_TEST_DATA == 1
    // [1.GoPro Hero 6]
    string fL_video = "data/data_IMU_VIDEO/data_GoPro6/GoPro_Hero_6.MP4";  // 视频文件
    string fL_gyro = "data/data_IMU_VIDEO/data_GoPro6/out_gyro.csv";       // IMU数据
    cv::Size calib_dimension = cv::Size(2704, 2028);                       // 注：棋盘格校正的视频分辨率
    cv::Mat camera_matrix = (cv::Mat_<double>(3, 3) << 
							 1186.540692279175, 0.0, 1355.388950893212,
                             0.0, 1186.470033858650, 1020.317054525362,
                             0.0, 0.0, 1.0);
    cv::Mat distortion_coeffs = (cv::Mat_<double>(4, 1) << 0.0444046577769409, 0.0194678995117994, -0.0044766975393439, -0.0020429128777408);
#elif USE_TEST_DATA == 2
    /* [test.2025-08-01]
    fL_video = "data/data_IMU_VIDEO/2025-08-01/Video_2025-08-01_14_14_50.mp4";
    fL_gyro = "data/data_IMU_VIDEO/2025-08-01/out_Gyroscope.csv";
    cv::Size calib_dimension = cv::Size(1920, 1080); // 注：棋盘格校正的视频分辨率
    cv::Mat camera_matrix = (
            cv::Mat_<double>(3, 3) <<
            1312.35, 0.0, 955.922,
            0.0, 1306.49, 537.142,
            0.0, 0.0, 1.0);
    cv::Mat distortion_coeffs = (cv::Mat_<double>(4, 1) <<
            0.0, 0.0, 0.0, 0.0);
    */
#elif USE_TEST_DATA == 3
    /*
    // [2.4703IOSapp_roll90]
    cv::Size calib_dimension = cv::Size(1080, 1920); // 注：棋盘格校正的视频分辨率
    cv::Mat camera_matrix = (
            cv::Mat_<double>(3, 3) <<
            1097.293945000000, 0.0, 900.933075000000,
            0.0, 1097.293945000000, 975.359497000000,
            0.0, 0.0, 1.0);
    cv::Mat distortion_coeffs = (cv::Mat_<double>(4, 1) <<
            0.0000000000000000, 0.0000000000000000, 0.0000000000000000, 0.0000000000000000);
    */
#elif USE_TEST_DATA == 4
    /*
    // [3.data_SonyIOSapp_4.15]
    fL_video = "data/data_IMU_VIDEO/data_SonyIOSapp_4.15/Video_2025-04-15-09-48-26.mp4";
    fL_gyro = "data/data_IMU_VIDEO/data_SonyIOSapp_4.15/Gyroscope.csv";
    cv::Size calib_dimension = cv::Size(1920, 1080); // 注：棋盘格校正的视频分辨率
    cv::Mat camera_matrix = (
            cv::Mat_<double>(3, 3) <<
            1258.1905, 0.0, 958.7106,
            0.0, 1255.7379, 533.2226,
            0.0, 0.0, 1.0);
    cv::Mat distortion_coeffs = (cv::Mat_<double>(4, 1) <<
            0.3265, -0.0451, 0.5585, -0.5332);
    */
#elif USE_TEST_DATA == 5
    /*
    // [4.outdoor_parallel_4.19]
    fL_video = "outdoor_parallel_4.19/Video_2025-04-19-11-29-55.mp4";
    fL_gyro = "outdoor_parallel_4.19/Gyroscope.csv";
    input_dim = int2(1920, 1080);
    cv::Size calib_dimension = cv::Size(1920, 1080); // 注：棋盘格校正的视频分辨率
    cv::Mat camera_matrix = (
            cv::Mat_<double>(3, 3) <<
            1258.1905, 0.0, 958.7106,
            0.0, 1255.7379, 533.2226,
            0.0, 0.0, 1.0);
    cv::Mat distortion_coeffs = (cv::Mat_<double>(4, 1) <<
            0.3265, -0.0451, 0.5585, -0.5332);
    */
#elif USE_TEST_DATA == 6
    /*
    // [5.data_SonyIOSapp_2.17.3]
    fL_video = "data_SonyIOSapp_2.17.3/2025-02-17_16_12_29_video.mp4";
    fL_gyro = "data_SonyIOSapp_2.17.3/Gyroscope.csv";
    input_dim = int2(960, 544);
    cv::Size calib_dimension = cv::Size(960, 544); // 注：棋盘格校正的视频分辨率
    cv::Mat camera_matrix = (
            cv::Mat_<double>(3, 3) <<
            540.0, 0.0, 540.0,
            0.0, 540.0, 272.0,
            0.0, 0.0, 1.0);
    cv::Mat distortion_coeffs = (cv::Mat_<double>(4, 1) <<
            0.0, -0.0, 0.0, -0.0);
    */
#elif USE_TEST_DATA == 7
    /*
    // [6.data_GoProHero5]
    fL_video = "data_GoProHero5/GoPro Hero5_Session.mp4";
    fL_gyro = "data_GoProHero5/Gyroscope.csv"; // TODO: 换个自己的
    input_dim = int2(3840, 2160);
    cv::Size calib_dimension = cv::Size(3840, 2160); // 注：棋盘格校正的视频分辨率
    cv::Mat camera_matrix = (
            cv::Mat_<double>(3, 3) <<
            1706.504122570544, 0.0, 1914.308313075232,
            0.0, 1706.529638273396, 1076.377905721715,
            0.0, 0.0, 1.0);
    cv::Mat distortion_coeffs = (cv::Mat_<double>(4, 1) <<
            0.1209112248926267, -0.0212655064164846, -0.0420076242714656, 0.0310379410716749);
    */
#endif

    // 开始时间戳偏移量计算
    camera_imu_sync_timestamp_offset(fL_video, fL_gyro, camera_matrix.ptr<double>(0), distortion_coeffs.ptr<double>(0), calib_dimension, timestamp_offset_list);
	printf("result(timestamp_offset): \n");
    for (const auto& item_pair : timestamp_offset_list) {
        printf(" [%lld, %f], ", (long long)item_pair.first, item_pair.second);
    }
    printf("\n");

    return 0;
}