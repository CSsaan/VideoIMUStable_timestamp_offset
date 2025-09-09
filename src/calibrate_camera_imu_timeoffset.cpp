#include <opencv2/video/tracking.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/calib3d/calib3d.hpp>
#include <opencv2/imgproc/types_c.h>
#include <opencv2/calib3d.hpp>
#include <fstream>
#include <iostream>
#include "ffmpeg_video_rw.h"

#include "stab_header.h"

using namespace cv;
using namespace std;


typedef struct MyMultiSync {
	ffmpeg_video_capture cap;
	int num_frames_skipped = 1;
	int max_syncs = 5;  // 最大同步点数
	float max_fitting_error = 0.02f;
	int sync_search_size = 3; // Search + / -3 seconds
	double initial_offset = 0.0;
	std::vector<std::vector<double>> gyro{}; // gyro raw data
	std::vector<std::vector<double>> transform_times{};
	std::vector<std::vector<std::array<double, 3>>> transforms{};
	std::vector<std::pair<int, int>> sync_inputs{}; // consists of pairs of(frame_start, slice_length)
	std::vector<double> sync_vtimes{};
	std::vector<double> sync_delays{};
	std::vector<double> sync_costs{};
	map<int64_t, double> timestamp_offset_list{};

	// 镜头内参矩阵
	cv::Mat camera_matrix = cv::Mat::eye(3, 3, CV_64F);
	cv::Mat distortion_coeffs = (cv::Mat_<double>(4, 1) << 0, 0, 0, 0);
	cv::Size calib_dimension = cv::Size(2704, 2028); // 棋盘格视频分辨率

	MyMultiSync(const string& url_video) : cap(url_video) {}
} MyMultiSync;

static void multi_sync_init(MyMultiSync* obj) {
	if (!obj) {
		return;
	}
	obj->transform_times.clear();
	obj->transforms.clear();
	obj->sync_inputs.clear();
	obj->sync_vtimes.clear();
	obj->sync_delays.clear();
	obj->sync_costs.clear();
}

static bool multi_sync_delete_slice(MyMultiSync* obj, int idx) {
	if (!obj->transform_times.empty()) {
		if (idx == -1) {
			obj->transform_times.erase(obj->transform_times.end() - 1);
			obj->transforms.erase(obj->transforms.end() - 1);
			obj->sync_inputs.erase(obj->sync_inputs.end() - 1);
			obj->sync_vtimes.erase(obj->sync_vtimes.end() - 1);
			obj->sync_delays.erase(obj->sync_delays.end() - 1);
			obj->sync_costs.erase(obj->sync_costs.end() - 1);
		}
		else {
			obj->transform_times.erase(obj->transform_times.begin() + idx);
			obj->transforms.erase(obj->transforms.begin() + idx);
			obj->sync_inputs.erase(obj->sync_inputs.begin() + idx);
			obj->sync_vtimes.erase(obj->sync_vtimes.begin() + idx);
			obj->sync_delays.erase(obj->sync_delays.begin() + idx);
			obj->sync_costs.erase(obj->sync_costs.begin() + idx);
		}
		return true;
	}
	return false;
}

static MyMultiSync* create_myMultiSync(const string& url_video) {
	MyMultiSync* obj = new MyMultiSync(url_video);
	multi_sync_init(obj); // 初始化
	return obj;
}

static void destroy_myMultiSync(MyMultiSync* obj) {
	if (obj) {
		delete(obj);
	}
}

static bool readGyroData(const std::string& filename, std::vector<std::vector<double>>& Gyro) {
	std::ifstream file(filename);
	std::string line;
	if (!file.is_open()) {
		return false;
	}
	std::getline(file, line);
	while (std::getline(file, line)) {
		std::stringstream ss(line);
		std::string item;
		std::vector<double> row;
		while (std::getline(ss, item, ',')) {
			row.push_back(std::stof(item));
		}
		Gyro.push_back(row);
	}
	file.close();
	return true;
}

static std::vector<std::array<double, 3>> get_raw_data(MyMultiSync* obj) {
	// 返回 xyz
	std::vector<std::array<double, 3>> result;
	for (const auto& vec : obj->gyro) {
		if (vec.size() >= 4) {
			result.push_back({ static_cast<double>(vec[2]), static_cast<double>(vec[1]), static_cast<double>(vec[3]) });
		}
	}
	return result;
}

static auto get_raw_data(MyMultiSync* obj, const std::string& axis) {
	// 返回 t, x, y, z 时
	std::vector<double> result;
	int idx;
	if (axis == "t") {
		idx = 0;
	}
	else if (axis == "x") {
		idx = 2;
	}
	else if (axis == "y") {
		idx = 1;
	}
	else if (axis == "z") {
		idx = 3;
	}
	else {
		throw std::invalid_argument("Invalid axis");
	}
	for (const auto& vec : obj->gyro) {
		if (vec.size() > idx) {
			result.push_back(static_cast<double>(vec[idx]));
		}
	}
	return result;
}

void polyfit1d(const std::vector<double>& a, const std::vector<double>& b, std::array<double, 2>& coefficients, double& residual) {
    int n = static_cast<int>(a.size());
	double sum_x = 0.0, sum_y = 0.0, sum_xx = 0.0, sum_xy = 0.0;
	for (int i = 0; i < n; i++) {
		sum_x += a[i];
		sum_y += b[i];
		sum_xx += a[i] * a[i];
		sum_xy += a[i] * b[i];
	}
	// 计算斜率和截距
	double slope = (n * sum_xy - sum_x * sum_y) / (n * sum_xx - sum_x * sum_x);
	double intercept = (sum_y - slope * sum_x) / n;
	coefficients = { slope, intercept };
	// 计算残差（平方和）
	double total_residual = 0.0;
	for (int i = 0; i < n; i++) {
		double predicted = slope * a[i] + intercept;
		total_residual += (b[i] - predicted) * (b[i] - predicted);
	}
	residual = total_residual; // 总残差
}

// ###################################################################################

static void get_recommended_syncpoints(double fps, int num_frames, std::vector<std::pair<int, int>>& syncpoints, int num_frames_analyze = 30, int max_points = 9) {
	int num_frames_offset = num_frames_analyze / 2;
	int end_delay = 3; // seconds buffer zone
	double end_frames = end_delay * fps; // buffer zone

	double vid_length = num_frames / fps;

	int inter_delay = 13; // second between syncs
	int inter_delay_frames = static_cast<int>(inter_delay * fps);

	int min_slices = 4;

	int max_slices = max_points;
	int num_syncs = 1;

	if (vid_length < 4.0) { // only one sync
		syncpoints.push_back({ 5, max(60.0, num_frames - 5 - fps) });
		num_syncs = 1;
	}
	else if (vid_length < 10) { // two points
		int first_index = 30;
		int last_index = num_frames - 30 - num_frames_analyze;
		syncpoints.push_back({ first_index, num_frames_analyze });
		syncpoints.push_back({ last_index, num_frames_analyze });
		num_syncs = 2;
	}
	else {
		double first_index = end_frames - num_frames_offset;
		double last_index = num_frames - end_frames - num_frames_offset;

		num_syncs = std::max(std::min((int)round((last_index - first_index) / (double)inter_delay_frames), max_slices), min_slices);
		double inter_frames_actual = (last_index - first_index) / (double)num_syncs;

		for (int i = 0; i < num_syncs; i++) {
			double aaa = first_index + i * inter_frames_actual;
			double bbb = round(aaa);
			printf("%f, %f\n", aaa, bbb);
			syncpoints.push_back({ round(first_index + i * inter_frames_actual), num_frames_analyze });
		}
	}
}

static std::array<double, 3> nearest_interpolation(const std::vector<double>& x, const std::vector<std::array<double, 3>>& y, double x_query, const std::array<double, 3>& fill_value) {
	if (x_query < x.front() || x_query > x.back()) {
		// 超出边界，返回填充值
		return fill_value;
	}

	double min_diff = std::fabs(x_query - x[0]);
	std::array<double, 3> nearest_value = y[0];

	for (size_t i = 1; i < x.size(); i++) {
		double diff = std::fabs(x_query - x[i]);
		if (diff < min_diff) {
			min_diff = diff;
			nearest_value = y[i];
		}
	}
	return nearest_value;
}

/**
 * @brief 对陀螺仪数据进行一维插值重采样。
 *
 * @param gyro_times 输入的陀螺仪时间戳，按升序排列。
 * @param gyro_data 输入的陀螺仪数据，包含每个时间戳对应的三维数据。
 * @param OF_times 目标时间戳，重采样后数据将对应于这些时间戳。
 * @param gyro_dat_resampled 输出的重采样陀螺仪数据，大小与 OF_times 相同。
 * @param fill_value 当目标时间戳没有对应的陀螺仪数据时，使用此填充值填充。
 */
static void resample_interp1d(const std::vector<double>& gyro_times, const std::vector<std::array<double, 3>>& gyro_data, const std::vector<double>& OF_times, std::vector<std::array<double, 3>>& gyro_dat_resampled, const std::array<double, 3>& fill_value) {
	for (const auto& time : OF_times) {
		gyro_dat_resampled.push_back(nearest_interpolation(gyro_times, gyro_data, time, fill_value));
	}
}

static std::vector<cv::Point2f> undistort_points(const MyMultiSync* myMultiSyncData, const std::vector<cv::Point2f>& distorted_points, cv::Size new_img_dim) {
	cv::Size img_dim = new_img_dim;

	cv::Mat camera_matrix = myMultiSyncData->camera_matrix;
	cv::Mat scaled_K = cv::Mat::zeros(3, 3, CV_64F);
	for (int i = 0; i < camera_matrix.rows; i++) {
		for (int j = 0; j < camera_matrix.cols; j++) {
			scaled_K.at<double>(i, j) = camera_matrix.at<double>(i, j) * img_dim.width / myMultiSyncData->calib_dimension.width;
		}
	}
	scaled_K.at<double>(2, 2) = 1.0;

	std::vector<cv::Point2f> pts;
	cv::fisheye::undistortPoints(distorted_points, pts, scaled_K, myMultiSyncData->distortion_coeffs, cv::Mat(), scaled_K);

	return pts.empty() ? std::vector<cv::Point2f>() : pts;
}

double fast_gyro_cost_func(MyMultiSync* myMultiSyncData, const std::vector<double>& OF_times, const std::vector<std::array<double, 3>>& OF_transforms,
	const std::vector<double>& gyro_times, const std::vector<std::array<double, 3>>& gyro_data) {
	// 检查时间边界
	if (OF_times[0] < gyro_times[0] || OF_times.back() > gyro_times.back()) {
		return 100.0;
	}
	std::vector<std::array<double, 3>> new_OF_transforms = OF_transforms;
	double fps = myMultiSyncData->cap.get_fps();
	for (size_t i = 0; i < OF_transforms.size(); ++i) {
		new_OF_transforms[i][0] = OF_transforms[i][0] * fps;
		new_OF_transforms[i][1] = OF_transforms[i][1] * fps;
		new_OF_transforms[i][2] = OF_transforms[i][2] * fps;
	}
	// 临近插值
	std::vector<std::array<double, 3>> gyro_dat_resampled; // 结果数组
	const std::array<double, 3> fill_value = { 0.0, 0.0, 0.0 }; // 填充值
	resample_interp1d(gyro_times, gyro_data, OF_times, gyro_dat_resampled, fill_value);
	// 加权平方差
	double sum_squared_diff = 0.0;
	std::array<double, 3> axes_weight = { 0.7, 0.7, 1 };
	for (size_t i = 0; i < gyro_dat_resampled.size(); ++i) {
		for (size_t j = 0; j < 3; ++j) {
			double diff = gyro_dat_resampled[i][j] - new_OF_transforms[i][j];
			sum_squared_diff += diff * diff * axes_weight[j];
		}
	}
	return sum_squared_diff;
}

double better_gyro_cost_func(MyMultiSync* myMultiSyncData, const std::vector<double>& OF_times, const std::vector<std::array<double, 3>>& OF_transforms,
	const std::vector<double>& gyro_times, const std::vector<std::array<double, 3>>& gyro_data) {
	std::vector<double> new_OF_times = OF_times;
	// 检查时间边界
	if (new_OF_times[0] < gyro_times[0] || new_OF_times.back() > gyro_times.back()) {
		return 100.0;
	}
	// 复制并调整光流变换
	std::vector<std::array<double, 3>> new_OF_transforms = OF_transforms;
	double fps = myMultiSyncData->cap.get_fps();
	for (auto& transform : new_OF_transforms) {
		transform[0] *= fps; // 反转x轴（默认）
		transform[1] *= fps;  // 可选：反转y轴
		transform[2] *= fps;  // 可选：反转y轴
	}
	std::array<double, 3> axes_weight = { 0.7, 0.7, 1.0 };
	double sum_squared_diff = 0.0;
	size_t gyro_idx = 1;

	// 找到第一个合适的gyro_idx
	auto it = std::find_if(gyro_times.begin(), gyro_times.end(), [&](double time) {
		return time > (new_OF_times[0] - 0.5);
		});
	if (it == gyro_times.end()) {
		return 100.0;
	}
	gyro_idx = std::distance(gyro_times.begin(), it);

	while (gyro_times[gyro_idx + 1] < new_OF_times[0] && gyro_idx + 1 < gyro_times.size()) {
		gyro_idx++;
	}

	std::array<double, 3> next_gyro_snip = { 0.0, 0.0, 0.0 };
	double next_cumulative_time = 0.0;
	for (size_t OF_idx = 0; OF_idx < new_OF_times.size(); ++OF_idx) {
		std::array<double, 3> cumulative = next_gyro_snip;
		double cumulative_time = next_cumulative_time;

		// 检查是否超出gyro范围
		if (gyro_idx + 100 > gyro_times.size()) {
			return 100.0;
		}
		while (gyro_idx < gyro_times.size() && gyro_times[gyro_idx] < new_OF_times[OF_idx]) {
			double delta_time = gyro_times[gyro_idx] - gyro_times[gyro_idx - 1];
			cumulative_time += delta_time;
			for (size_t j = 0; j < 3; ++j) {
				cumulative[j] += gyro_data[gyro_idx][j] * delta_time;
			}
			gyro_idx++;
		}
		double time_delta = new_OF_times[OF_idx] - gyro_times[gyro_idx - 2];
		double time_weight = time_delta / (gyro_times[gyro_idx] - gyro_times[gyro_idx - 1]);
		for (size_t j = 0; j < 3; ++j) {
			cumulative[j] += gyro_data[gyro_idx - 1][j] * time_delta;
		}
		cumulative_time += time_delta;

		time_delta = gyro_times[gyro_idx - 1] - new_OF_times[OF_idx];
		for (size_t j = 0; j < 3; ++j) {
			next_gyro_snip[j] = gyro_data[gyro_idx - 1][j] * time_delta;
		}
		next_cumulative_time = time_delta;

		for (size_t j = 0; j < 3; ++j) {
			cumulative[j] /= cumulative_time;
		}

		std::array<double, 3> diff;
		for (size_t j = 0; j < 3; ++j) {
			diff[j] = cumulative[j] - new_OF_transforms[OF_idx][j];
		}

		for (size_t j = 0; j < 3; ++j) {
			sum_squared_diff += diff[j] * diff[j] * axes_weight[j];
		}
	}
	return sum_squared_diff;
}

static std::pair<double, double> estimate_gyro_offset(MyMultiSync* myMultiSyncData, std::vector<double>& OF_times, std::vector<std::array<double, 3>>& OF_transforms, const std::vector<std::vector<cv::Point2f>>& prev_pts_list, const std::vector<std::vector<cv::Point2f>>& curr_pts_list, bool debug_plots = true) {
	// Estimate offset between small optical flow slice and gyro data
	// 读取gyro原始数据
	//std::vector<double> gyro_times = integrator.get_raw_data("t");
	//std::vector<std::array<double, 3>> gyro_data = integrator.get_raw_data("xyz");
	std::vector<double> gyro_times = get_raw_data(myMultiSyncData, "t");
	std::vector<std::array<double, 3>> gyro_data = get_raw_data(myMultiSyncData);
	if (gyro_times.empty() || gyro_data.empty()) {
		printf("gyro_times or gyro_data is empty!\n");
		return std::make_pair(0.0, 0.0);
	}

	// quick low pass filter
	bool frame_lowpass = false;
	if (frame_lowpass) {
		std::vector<double> params = { 0.3, 0.4, 0.3 }; // weights. last frame, current frame, next frame
		std::vector<std::array<double, 3>> new_OF_transforms = OF_transforms;
		for (int i = 1; i < new_OF_transforms.size() - 1; i++) {
			const auto& a1 = new_OF_transforms[i - 1];
			const auto& a2 = new_OF_transforms[i];
			const auto& a3 = new_OF_transforms[i + 1];
			new_OF_transforms[i] = {
				a1[0] * params[0] + a2[0] * params[1] + a3[0] * params[2],
				a1[1] * params[0] + a2[1] * params[1] + a3[1] * params[2],
				a1[2] * params[0] + a2[2] * params[1] + a3[2] * params[2]
			};
		}
		OF_transforms = new_OF_transforms;
	}

	std::vector<double> costs;
	std::vector<double> offsets;

	double dt = myMultiSyncData->sync_search_size; // Search +/- 3 seconds
	int N = int(dt * 100); // 1/100 of a second in rough sync
	// N = int(dt * 5000);

	for (int i = 0; i < N; i++) {
		double offset = dt / 2.0 - i * (static_cast<double>(dt) / static_cast<double>(N)) + myMultiSyncData->initial_offset;
		std::vector<double> m_gyro_times = gyro_times;
		for (auto& time : m_gyro_times) {
			time += offset;
		}
		double cost = fast_gyro_cost_func(myMultiSyncData, OF_times, OF_transforms, m_gyro_times, gyro_data);
		offsets.push_back(offset);
		costs.push_back(cost);
	}

	int slice_length = static_cast<int>(OF_times.size());
	double cutting_ratio = 1;
	int new_slice_length = int(slice_length * cutting_ratio);

	int start_idx = int((slice_length - new_slice_length) / 2);

	OF_times = std::vector<double>(OF_times.begin() + start_idx, OF_times.begin() + start_idx + new_slice_length);
	OF_transforms = std::vector<std::array<double, 3>>(OF_transforms.begin() + start_idx, OF_transforms.begin() + start_idx + new_slice_length);

	double rough_offset = offsets[std::min_element(costs.begin(), costs.end()) - costs.begin()];

	if (debug_plots) {
		//plt::figure();
		//plt::plot(offsets, costs);
	}

	costs.clear();
	offsets.clear();

	// Find better sync with smaller search space
	const double better_sync_search_interval = 0.2;
	dt = better_sync_search_interval;
	N = int(dt * 5000);
	bool do_hpf = false;

	// run both gyro and video through high pass filter
	// https://docs.scipy.org/doc/scipy/reference/generated/scipy.signal.butter.html

	if (do_hpf) {
		int filterorder = 10;
		double filterfreq = 4; // hz
		//std::vector<std::vector<double>> sosgyro = signal.butter(filterorder, filterfreq, "highpass", fs = integrator.gyro_sample_rate, output = "sos");
		//std::vector<std::vector<double>> sosvideo = signal.butter(filterorder, filterfreq, "highpass", fs = fps, output = "sos");
		//gyro_data = signal.sosfilt(sosgyro, gyro_data, 0); // Filter along "vertical" time axis
		//OF_transforms = signal.sosfilt(sosvideo, OF_transforms, 0);
	}

	for (int i = 0; i < N; i++) {
		double offset = dt / 2 - i * (dt / N) + rough_offset;
		std::vector<double> m_gyro_times = gyro_times;
		for (auto& time : m_gyro_times) {
			time += offset;
		}
		double cost = better_gyro_cost_func(myMultiSyncData, OF_times, OF_transforms, m_gyro_times, gyro_data);
		offsets.push_back(offset);
		costs.push_back(cost);
	}

	double better_offset = offsets[std::min_element(costs.begin(), costs.end()) - costs.begin()];
	double min_cost = *std::min_element(costs.begin(), costs.end());

	printf("Better offset:%f , cost:%f \n \n", better_offset, min_cost);

	if (debug_plots) {
		//	plt::figure();
		//	plt::plot(offsets, costs);
		//	plt::xlabel("Offset [s]");
		//	plt::ylabel("Cost");
		//	plt::title("Syncpoint Offset Estimation\nCosts: " + std::to_string(min_cost) + ", Offset: " + std::to_string(better_offset));
	}

	return std::make_pair(better_offset, min_cost);
}

//static void optical_flow_comparison(MyMultiSync* myMultiSyncData, double& estimated_offset, double& cost, std::vector<double>& frame_times,
//	std::vector<std::array<double, 3>>& transforms, int start_frame = 0, int analyze_length = 50, bool debug_plots = True) {
//	if (!myMultiSyncData) {
//		printf("[optical_flow_comparison] MyMultiSync* myMultiSyncData is NULL ! \n");
//	}
//
//	int width = myMultiSyncData->cap.get_width();
//	int height = myMultiSyncData->cap.get_height();
//	bool do_video_rotation = false;
//	int video_rotate_code = -1; // ROTATE_90_CLOCKWISE , ROTATE_180 , ROTATE_90_COUNTERCLOCKWISE
//	bool image_is_stretched = false;
//	cv::Size process_dimension(2704, 2028);
//	cv::Size FrameWH(width, height);
//
//	//myMultiSyncData->cap.set(cv::CAP_PROP_POS_FRAMES, start_frame);
//	cv::Mat prev(Size(width, height), CV_8UC3), curr(Size(width, height), CV_8UC3), prev_gray, curr_gray;
//	std::vector<cv::Point2f> prev_pts, curr_pts;
//	std::vector<std::vector<cv::Point2f>> prev_pts_lst, curr_pts_lst;
//
//	//myMultiSyncData->cap.read(prev);
//	myMultiSyncData->cap.read_one_specific_frame_RGB(prev.data, start_frame);
//	if (do_video_rotation) { // rotate
//		cv::rotate(prev, prev, video_rotate_code);
//		if (video_rotate_code == ROTATE_90_CLOCKWISE || video_rotate_code == ROTATE_90_COUNTERCLOCKWISE) {
//			FrameWH = cv::Size(height, width);
//		}
//	}
//	cv::cvtColor(prev, prev_gray, cv::COLOR_BGR2GRAY); // gray
//	if (image_is_stretched) { // undistort
//		cv::resize(prev_gray, prev_gray, process_dimension);
//	}
//
//	for (int i = 0; i < analyze_length; i++) {
//		printf("[Analyzing frame] progress: %d/%d (%d/%d) \n", i, analyze_length, myMultiSyncData->cap.get_pos_frames(), myMultiSyncData->cap.get_frame_count());
//		auto t1 = std::chrono::high_resolution_clock::now();
//		cv::goodFeaturesToTrack(prev_gray, prev_pts, 200, 0.01, 30, noArray(), 3);
//		if(prev_pts.size() == 0) {
//			return;
//		}
//		auto t2 = std::chrono::high_resolution_clock::now();
//		std::chrono::duration<double, std::milli> duration = t2 - t1;
//		// printf("耗时: %.3f 毫秒\n", duration.count());
//
//		int _frame_idx;
//		double _timestamp_mili_seconds;
//		bool succ = myMultiSyncData->cap.read_one_frame_RGB(curr.data, _frame_idx, _timestamp_mili_seconds);
//		//bool succ = myMultiSyncData->cap.read(curr);
//		if (do_video_rotation) { // rotate
//			cv::rotate(curr, curr, video_rotate_code);
//		}
//
//		int frame_id = _frame_idx; // (int)myMultiSyncData->cap.get(CAP_PROP_POS_FRAMES);
//		double frame_time = _timestamp_mili_seconds / 1000.0; // myMultiSyncData->cap.get(CAP_PROP_POS_MSEC) / 1000.0;
//
//		if (succ && i % myMultiSyncData->num_frames_skipped == 0) {
//			frame_times.push_back(frame_time);
//
//			cv::cvtColor(curr, curr_gray, cv::COLOR_BGR2GRAY); // gray
//			if (image_is_stretched) { // undistort
//				cv::resize(prev_gray, prev_gray, process_dimension);
//			}
//
//			// 定义特征点 & 计算光流
//			std::vector<cv::Point2f> curr_pts; // 存储当前帧的特征点
//			std::vector<uchar> status; // 状态数组
//			std::vector<float> err; // 误差数组
//			cv::calcOpticalFlowPyrLK(prev_gray, curr_gray, prev_pts, curr_pts, status, err);
//
//			// 存储符合条件的索引
//			std::vector<int> idx;
//			for (size_t i = 0; i < status.size(); i++) {
//				if (status[i] == 1) {
//					idx.push_back(i);
//				}
//			}
//			// 存储选择的点
//			std::vector<cv::Point2f> _prev_selected_pts, _curr_selected_pts;
//			for (int i : idx) {
//				_prev_selected_pts.push_back(prev_pts[i]);
//				_curr_selected_pts.push_back(curr_pts[i]);
//			}
//			prev_pts = _prev_selected_pts;
//			curr_pts = _curr_selected_pts;
//			assert(prev_pts.size() == curr_pts.size());
//
//			prev_pts_lst.push_back(prev_pts);
//			curr_pts_lst.push_back(curr_pts);
//
//			// undistort
//			std::vector<cv::Point2f> src_pts = undistort_points(myMultiSyncData, prev_pts, FrameWH);
//			std::vector<cv::Point2f> dst_pts = undistort_points(myMultiSyncData, curr_pts, FrameWH);
//			//std::vector<cv::Point2f> src_pts = prev_pts;
//			//std::vector<cv::Point2f> dst_pts = curr_pts;
//
//			std::vector<cv::Point2f> filtered_src, filtered_dst;
//
//			for (int j = 0; j < src_pts.size(); j++) {
//				if ((src_pts[j].x > 0 && src_pts[j].x < FrameWH.width) && (src_pts[j].y > 0 && src_pts[j].y < FrameWH.height) &&
//					(dst_pts[j].x > 0 && dst_pts[j].x < FrameWH.width) && (dst_pts[j].y > 0 && dst_pts[j].y < FrameWH.height)) {
//					filtered_src.push_back(src_pts[j]);
//					filtered_dst.push_back(dst_pts[j]);
//				}
//			}
//
//			//cv::Mat R1, R2, t;
//			//cv::recoverPose(cv::Mat(filtered_src), cv::Mat(filtered_dst), R1, R2, t);
//			Mat roteul;
//
//			// scaled_K use FrameWH & camera_matrix
//			cv::Size m_calib_dimension = myMultiSyncData->calib_dimension;
//			cv::Mat camera_matrix = myMultiSyncData->camera_matrix;
//			cv::Mat scaled_K = cv::Mat::zeros(3, 3, CV_64F);
//			for (int i = 0; i < camera_matrix.rows; i++) {
//				for (int j = 0; j < camera_matrix.cols; j++) {
//					scaled_K.at<double>(i, j) = camera_matrix.at<double>(i, j) * FrameWH.width / m_calib_dimension.width;
//				}
//			}
//			scaled_K.at<double>(2, 2) = 1.0;
//
//			cv::Mat E = cv::findEssentialMat(filtered_src, filtered_dst, scaled_K, cv::RANSAC, 0.999, 0.1); // , 0.00001, 4000
//			/*printf("E: \n");
//			for (int i = 0; i < E.rows; i++) {
//				for (int j = 0; j < E.cols; j++) {
//					printf("%f, ", E.at<double>(i, j));
//				}
//				printf("\n");
//			}*/
//			Mat r1, t;
//			int inliers = cv::recoverPose(E, filtered_src, filtered_dst, camera_matrix, r1, t, 100000.0);
//			/*printf("r1: \n");
//			for (int i = 0; i < r1.rows; i++) {
//				for (int j = 0; j < r1.cols; j++) {
//					printf("%f, ", r1.at<double>(i, j));
//				}
//				printf("\n");
//			}
//			printf("t: \n");
//			for (int i = 0; i < t.rows; i++) {
//				for (int j = 0; j < t.cols; j++) {
//					printf("%f, ", t.at<double>(i, j));
//				}
//				printf("\n");
//			}*/
//
//			if (inliers < 10) {
//				printf("ERROR: Model not found \n");
//				r1 = Mat::eye(3, 3, CV_64F); // 此时 Rodrigues(r1, roteul) => [0, 0, 0, 0]
//				t = (Mat_<double>(4, 1) << 0, 0, 0, 0);
//			}
//			Rodrigues(r1, roteul);
//
//			int skip = myMultiSyncData->num_frames_skipped;
//			transforms.push_back({ roteul.at<double>(0, 0) / (double)skip, roteul.at<double>(1, 0) / (double)skip, roteul.at<double>(2, 0) / (double)skip });
//
//			prev_gray = curr_gray.clone();
//		}
//		else {
//			printf("Frame {%d} \n", i);
//		}
//	}
//
//	std::pair<double, double> estimated_offset_cost = estimate_gyro_offset(myMultiSyncData, frame_times, transforms, prev_pts_lst, curr_pts_lst, debug_plots);
//	estimated_offset = estimated_offset_cost.first;
//	cost = estimated_offset_cost.second;
//}

static void optical_flow_comparison(MyMultiSync* myMultiSyncData, double& estimated_offset, double& cost, std::vector<double>& frame_times,
	std::vector<std::array<double, 3>>& transforms, int start_frame = 0, int analyze_length = 50, bool debug_plots = true) {
	if (!myMultiSyncData) {
		printf("[optical_flow_comparison] MyMultiSync* myMultiSyncData is NULL ! \n");
		return;
	}

	int width = myMultiSyncData->cap.get_width();
	int height = myMultiSyncData->cap.get_height();

	// 计算下采样到480p的缩放比例
	const int target_height = 480;
	float scale_factor = (float)target_height / height;
	int downsampled_width = (int)(width * scale_factor);
	int downsampled_height = target_height;

	printf("[optical_flow_comparison] Original resolution: %dx%d, Downsampled to: %dx%d (scale: %.3f)\n",
		   width, height, downsampled_width, downsampled_height, scale_factor);

	bool do_video_rotation = false;
	int video_rotate_code = -1; // ROTATE_90_CLOCKWISE , ROTATE_180 , ROTATE_90_COUNTERCLOCKWISE
	bool image_is_stretched = false;
	cv::Size process_dimension(2704, 2028);
	cv::Size FrameWH(width, height);
	cv::Size downsample_size(downsampled_width, downsampled_height);

	// 使用下采样后的尺寸创建图像
	cv::Mat prev(Size(width, height), CV_8UC3), curr(Size(width, height), CV_8UC3);
	cv::Mat prev_gray, curr_gray;
	cv::Mat prev_downsampled, curr_downsampled;

	std::vector<cv::Point2f> prev_pts, curr_pts;
	std::vector<std::vector<cv::Point2f>> prev_pts_lst, curr_pts_lst;

	myMultiSyncData->cap.read_one_specific_frame_RGB(prev.data, start_frame);
	if (do_video_rotation) { // rotate
		cv::rotate(prev, prev, video_rotate_code);
		if (video_rotate_code == ROTATE_90_CLOCKWISE || video_rotate_code == ROTATE_90_COUNTERCLOCKWISE) {
			FrameWH = cv::Size(height, width);
		}
	}
	cv::cvtColor(prev, prev_gray, cv::COLOR_BGR2GRAY); // gray

	// 下采样到480p用于光流计算
	cv::resize(prev_gray, prev_downsampled, downsample_size, 0, 0, cv::INTER_LINEAR);

	if (image_is_stretched) { // undistort
		cv::resize(prev_gray, prev_gray, process_dimension);
	}

	for (int i = 0; i < analyze_length; i++) {
		printf("[Analyzing frame] progress: %d/%d (%d/%d) \n", i, analyze_length, myMultiSyncData->cap.get_pos_frames(), myMultiSyncData->cap.get_frame_count());
		auto t1 = std::chrono::steady_clock::now();

		// 在下采样图像上检测特征点
		cv::goodFeaturesToTrack(prev_downsampled, prev_pts, 200, 0.01, 30, noArray(), 3);
		if (prev_pts.size() == 0) {
			return;
		}

		// 将特征点坐标缩放回原始分辨率
		std::vector<cv::Point2f> prev_pts_original;
		for (const auto& pt : prev_pts) {
			prev_pts_original.push_back(cv::Point2f(pt.x / scale_factor, pt.y / scale_factor));
		}

		auto t2 = std::chrono::steady_clock::now();
		std::chrono::duration<double, std::milli> duration = t2 - t1;

		int _frame_idx;
		double _timestamp_mili_seconds;
		bool succ = myMultiSyncData->cap.read_one_frame_RGB(curr.data, _frame_idx, _timestamp_mili_seconds);
		if (do_video_rotation) { // rotate
			cv::rotate(curr, curr, video_rotate_code);
		}

		int frame_id = _frame_idx;
		double frame_time = _timestamp_mili_seconds / 1000.0;

		if (succ && i % myMultiSyncData->num_frames_skipped == 0) {
			frame_times.push_back(frame_time);

			cv::cvtColor(curr, curr_gray, cv::COLOR_BGR2GRAY); // gray

			// 下采样当前帧到480p
			cv::resize(curr_gray, curr_downsampled, downsample_size, 0, 0, cv::INTER_LINEAR);

			if (image_is_stretched) { // undistort
				cv::resize(curr_gray, curr_gray, process_dimension);
			}

			// 在下采样图像上计算光流
			std::vector<cv::Point2f> curr_pts_downsampled;
			std::vector<uchar> status;
			std::vector<float> err;
			cv::calcOpticalFlowPyrLK(prev_downsampled, curr_downsampled, prev_pts, curr_pts_downsampled, status, err);

			// 存储符合条件的索引
			std::vector<int> idx;
			for (int j = 0; j < static_cast<int>(status.size()); j++) {
				if (status[j] == 1) {
					idx.push_back(j);
				}
			}

			// 存储选择的点并缩放回原始分辨率
			std::vector<cv::Point2f> _prev_selected_pts, _curr_selected_pts;
			for (int j : idx) {
				// 将下采样坐标缩放回原始分辨率
				_prev_selected_pts.push_back(cv::Point2f(prev_pts[j].x / scale_factor, prev_pts[j].y / scale_factor));
				_curr_selected_pts.push_back(cv::Point2f(curr_pts_downsampled[j].x / scale_factor, curr_pts_downsampled[j].y / scale_factor));
			}
			prev_pts = _prev_selected_pts;
			curr_pts = _curr_selected_pts;
			assert(prev_pts.size() == curr_pts.size());

			prev_pts_lst.push_back(prev_pts);
			curr_pts_lst.push_back(curr_pts);

			// undistort (现在使用原始分辨率的坐标)
			std::vector<cv::Point2f> src_pts = undistort_points(myMultiSyncData, prev_pts, FrameWH);
			std::vector<cv::Point2f> dst_pts = undistort_points(myMultiSyncData, curr_pts, FrameWH);

			std::vector<cv::Point2f> filtered_src, filtered_dst;

			for (int j = 0; j < src_pts.size(); j++) {
				if ((src_pts[j].x > 0 && src_pts[j].x < FrameWH.width) && (src_pts[j].y > 0 && src_pts[j].y < FrameWH.height) &&
					(dst_pts[j].x > 0 && dst_pts[j].x < FrameWH.width) && (dst_pts[j].y > 0 && dst_pts[j].y < FrameWH.height)) {
					filtered_src.push_back(src_pts[j]);
					filtered_dst.push_back(dst_pts[j]);
				}
			}

			Mat roteul;

			// scaled_K use FrameWH & camera_matrix
			cv::Size m_calib_dimension = myMultiSyncData->calib_dimension;
			cv::Mat camera_matrix = myMultiSyncData->camera_matrix;
			cv::Mat scaled_K = cv::Mat::zeros(3, 3, CV_64F);
			for (int k = 0; k < camera_matrix.rows; k++) {
				for (int l = 0; l < camera_matrix.cols; l++) {
					scaled_K.at<double>(k, l) = camera_matrix.at<double>(k, l) * FrameWH.width / m_calib_dimension.width;
				}
			}
			scaled_K.at<double>(2, 2) = 1.0;

			auto t1 = std::chrono::steady_clock::now();
			cv::Mat E = cv::findEssentialMat(filtered_src, filtered_dst, scaled_K, cv::RANSAC, 0.999, 0.9);
			auto t2 = std::chrono::steady_clock::now();
			std::chrono::duration<double, std::milli> duration = t2 - t1;
			std::cout << duration.count() << " ms" << std::endl;
			Mat r1, t;
			int inliers = cv::recoverPose(E, filtered_src, filtered_dst, camera_matrix, r1, t, 100000.0);

			if (inliers < 10) {
				printf("ERROR: Model not found \n");
				r1 = Mat::eye(3, 3, CV_64F);
				t = (Mat_<double>(4, 1) << 0, 0, 0, 0);
			}
			Rodrigues(r1, roteul);

			int skip = myMultiSyncData->num_frames_skipped;
			transforms.push_back({ roteul.at<double>(0, 0) / (double)skip, roteul.at<double>(1, 0) / (double)skip, roteul.at<double>(2, 0) / (double)skip });

			// 更新下采样的前一帧
			prev_downsampled = curr_downsampled.clone();
			prev_gray = curr_gray.clone();

			// 更新下采样后的特征点用于下一次迭代
			prev_pts.clear();
			for (const auto& pt : _curr_selected_pts) {
				prev_pts.push_back(cv::Point2f(pt.x * scale_factor, pt.y * scale_factor));
			}
		}
		else {
			printf("Frame {%d} \n", i);
		}
	}

	std::pair<double, double> estimated_offset_cost = estimate_gyro_offset(myMultiSyncData, frame_times, transforms, prev_pts_lst, curr_pts_lst, debug_plots);
	estimated_offset = estimated_offset_cost.first;
	cost = estimated_offset_cost.second;
}



static double multi_sync_add_slice(MyMultiSync* myMultiSyncData, int slice_frame_start, int slicelength = 50, int debug_plots = true) {
	double v1 = (slice_frame_start + slicelength / 2.0) / myMultiSyncData->cap.get_fps();

	double d1, cost1;
	std::vector<double> times1;
	std::vector<std::array<double, 3>> transforms1;
	optical_flow_comparison(myMultiSyncData, d1, cost1, times1, transforms1, slice_frame_start, slicelength, debug_plots);
	size_t N = myMultiSyncData->sync_inputs.size();
	// Find where to insert
	int idx = 0;

	if (N == 0) {
		// Do nothing
	}
	else if (slice_frame_start > myMultiSyncData->sync_inputs[N - 1].first) {
		idx = static_cast<int>(N);
	}
	else {
		for (int i = 0; i < N; i++) {
			if (myMultiSyncData->sync_inputs[i].first > slice_frame_start) {
				idx = i;
				break;
			}
		}
	}
	myMultiSyncData->sync_inputs.insert(myMultiSyncData->sync_inputs.begin() + idx, { slice_frame_start, slicelength });
	myMultiSyncData->transform_times.insert(myMultiSyncData->transform_times.begin() + idx, times1);
	myMultiSyncData->transforms.insert(myMultiSyncData->transforms.begin() + idx, transforms1);
	myMultiSyncData->sync_vtimes.insert(myMultiSyncData->sync_vtimes.begin() + idx, v1);
	myMultiSyncData->sync_delays.insert(myMultiSyncData->sync_delays.begin() + idx, d1);
	myMultiSyncData->sync_costs.insert(myMultiSyncData->sync_costs.begin() + idx, cost1);
	return cost1;
}

std::vector<double> filter_td(const std::vector<double>& times, const std::vector<int>& within_error) {
	std::vector<double> times_new;
	for (int index : within_error) {
		if (index >= 0 && index < times.size()) {
			times_new.push_back(times[index]);
		}
	}
	return times_new;
}

static bool multi_sync_compute(MyMultiSync* myMultiSyncData, float max_fitting_error = 0.02f, bool piecewise_correction = false, bool debug_plots = true) {
	assert(myMultiSyncData->transform_times.size() == myMultiSyncData->transforms.size() &&
		myMultiSyncData->transforms.size() == myMultiSyncData->sync_vtimes.size() &&
		myMultiSyncData->sync_vtimes.size() == myMultiSyncData->sync_delays.size() &&
		myMultiSyncData->sync_delays.size() == myMultiSyncData->sync_costs.size());
	
	std::vector<std::vector<double>> new_gyro_data = myMultiSyncData->gyro;
	size_t N = myMultiSyncData->transform_times.size();
	if (N == 0) {
		// no change
		printf("No valid syncpoints \n");
		//integrator->new_integrator = GyroIntegrator(myMultiSyncData->gyro, false, integrator->initial_orientation, integrator->acc_data);
	}
	else if (N == 1) {
		for (int i = 0; i < myMultiSyncData->gyro.size(); i++) {
			new_gyro_data[i][0] = myMultiSyncData->gyro[i][0] + myMultiSyncData->sync_delays[0];
		}

		std::vector<double>times = myMultiSyncData->sync_vtimes;
		std::vector<double> delays = myMultiSyncData->sync_delays;
		if (times.size() != 1 || delays.size() != 1) {
			return false;
		}
		myMultiSyncData->timestamp_offset_list.insert(pair<int64, double>(times[0] * 1e6, delays[0] * 1e3));




		/*
		printf("get_raw_data_xyz = ");
		std::vector<double> get_raw_data_x = get_raw_data(myMultiSyncData, "x");
		std::vector<double> get_raw_data_y = get_raw_data(myMultiSyncData, "y");
		std::vector<double> get_raw_data_z = get_raw_data(myMultiSyncData, "z");
		printf("[");
		printf("[");
		for (const auto& item : get_raw_data_x) {
			printf("%f,", item);
		}
		printf("],\n");
		printf("[");
		for (const auto& item : get_raw_data_y) {
			printf("%f,", item);
		}
		printf("],\n");
		printf("[");
		for (const auto& item : get_raw_data_z) {
			printf("%f,", item);
	}
		printf("],\n");
		printf("]\n");
		*/

		/*
		printf("corrected_times = ");
		printf("[\n");
		for (const auto & item : new_gyro_data) {
			printf("%f, ", item[0]);
		}
		printf("]\n");
		*/

		/*
		printf("transform_times = ");
		printf("[");
		for (int i = 0; i < myMultiSyncData->transform_times.size(); i++) {
			printf("[");
			for (const auto& item_time : myMultiSyncData->transform_times[i]) {
				printf("%f, ", item_time);
			}
			printf("], \n");
		}
		printf("]\n");
		*/

		/*
		printf("transforms = ");
		printf("[ \n");
		for (int i = 0; i < myMultiSyncData->transforms.size(); i++) {
			printf("[");
			for (const auto& transform : myMultiSyncData->transforms[i]) {
				printf("[");
				for (const auto& item : transform) {
					printf("%f, ", item);
				}
				printf("], \n");
			}
			printf("], \n");
		}
		printf("], \n");
		*/

		/* [使用 python draw_plot_lines.py 绘图]) */


		// TODO: new_acc_data 为空
		//std::vector<std::vector<double>> new_acc_data{};
		//if (self->acc_data != NULL) {
		//	new_acc_data = self->acc_data;
		//	for (int i = 0; i < self->acc_data.size(); i++) {
		//		new_acc_data[i][0] = new_gyro_data[i][0];
		//	}
		//} 
		//else {
		//	new_acc_data.clear();
		//}
		//integrator->new_integrator = GyroIntegrator(new_gyro_data, false, integrator->initial_orientation, new_acc_data);
	}
	else {
		// N is two or above, use the weird non-random RANSAC fitting
		std::vector<double>times = myMultiSyncData->sync_vtimes;
		std::vector<double> delays = myMultiSyncData->sync_delays;
		std::vector<double> sync_costs = myMultiSyncData->sync_costs;

		std::vector<int> chosen_indices{};
		int num_chosen = 0;
		double rsquared_best = 1000;
		std::vector<double> chosen_coefs{};

		for (int i = 0; i < N; i++) {
			for (int j = i + 1; j < N; j++) {
				double del_i = delays[i];
				double del_j = delays[j];
				double t_i = times[i];
				double t_j = times[j];

				double slope = (del_j - del_i) / (t_j - t_i);
				double intersect = del_i - t_i * slope;

				std::vector<int> within_error{};
				for (int k = 0; k < N; k++) {
					double est_curve = times[k] * slope + intersect;
					if (fabs(est_curve - delays[k]) < max_fitting_error) {
						within_error.push_back(k);
					}
				}

				if (within_error.size() >= num_chosen && within_error != chosen_indices) {
					std::array<double, 2> coefs; // 存储斜率和截距
					double rsquared;             // 存储残差
					std::vector<double> times_new = filter_td(times, within_error);
					std::vector<double> delays_new = filter_td(delays, within_error);
					/*printf("times_new, delays_new: \n [");
					for (const auto& item : times_new) {
						printf("%f, ", item);
					}
					printf("] \n [");
					for (const auto& item : delays_new) {
						printf("%f, ", item);
					}
					printf("] \n");*/
					for (int i = 0; i < times_new.size(); i++) {
						myMultiSyncData->timestamp_offset_list.insert(pair<int64, double>(times_new[i]*1e6, delays_new[i]*1e3));
					}
					
					polyfit1d(times_new, delays_new, coefs, rsquared); // 线性回归

					bool close_constant = (-0.1 < coefs[0] && coefs[0] < 0.1);
					if (within_error.size() > 2 && close_constant) {
						if (rsquared < rsquared_best) {
							rsquared_best = rsquared;
							chosen_coefs.clear();
							chosen_coefs.push_back(coefs[0]);
							chosen_coefs.push_back(coefs[1]);
							num_chosen = static_cast<int>(within_error.size());
							chosen_indices = within_error;
						}
					}
					else if (close_constant) {
						chosen_coefs.clear();
						chosen_coefs.push_back(coefs[0]);
						chosen_coefs.push_back(coefs[1]);
						num_chosen = static_cast<int>(within_error.size());
						chosen_indices = within_error;
					}

				}
			}
		}
		if (chosen_coefs.size() != 2) {
			return false;
		}
		printf("chosen_coefs: %f, %f\n", chosen_coefs[0], chosen_coefs[1]);
		printf("chosen_indices: ");
		for (const auto& item : chosen_indices) {
			printf("%d ", item);
		}
		printf("\n");

		std::vector<double> gyro_times = get_raw_data(myMultiSyncData, "t");
		for (int i = 0; i < new_gyro_data.size(); i++) {
			new_gyro_data[i][0] = (gyro_times[i] + chosen_coefs[1]) / (1 - chosen_coefs[0]);
		}

		//if (!debug_plots) {
		if (true) {
			std::vector<double> est_curve;
            printf("timestamp: \n");
			for (auto& itimes : times) {
				est_curve.push_back(itimes * chosen_coefs[0] + chosen_coefs[1]);
				printf("%fs, ", itimes);
			}
			printf("\n");


			/*
			printf("get_raw_data_xyz = ");
			std::vector<double> get_raw_data_x = get_raw_data(myMultiSyncData, "x");
			std::vector<double> get_raw_data_y = get_raw_data(myMultiSyncData, "y");
			std::vector<double> get_raw_data_z = get_raw_data(myMultiSyncData, "z");
			printf("[");
			printf("[");
			for (const auto& item : get_raw_data_x) {
				printf("%f,", item);
			}
			printf("],\n");
			printf("\n\n\n\n\n\n\n\n\n\n\n\n\n\n  yyyyy \n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n");
			printf("[");
			for (const auto& item : get_raw_data_y) {
				printf("%f,", item);
			}
			printf("],\n");
			printf("\n\n\n\n\n\n\n\n\n\n\n\n\n\n  zzzzz  \n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n");
			printf("[");
			for (const auto& item : get_raw_data_z) {
				printf("%f,", item);
		}
			printf("],\n");
			printf("]\n");

			
			printf("corrected_times = ");
			printf("[\n");
			for (const auto & item : new_gyro_data) {
				printf("%f, ", item[0]);
			}
			printf("]\n");
			

			
			printf("transform_times = ");
			printf("[");
			for (int i = 0; i < myMultiSyncData->transform_times.size(); i++) {
				printf("[");
				for (const auto& item_time : myMultiSyncData->transform_times[i]) {
					printf("%f, ", item_time);
				}
				printf("], \n");
			}
			printf("]\n");
			

			
			printf("transforms = ");
			printf("[ \n");
			for (int i = 0; i < myMultiSyncData->transforms.size(); i++) {
				printf("[");
				for (const auto& transform : myMultiSyncData->transforms[i]) {
					printf("[");
					for (const auto& item : transform) {
						printf("%f, ", item);
					}
					printf("], \n");
				}
				printf("], \n");
			}
			printf("]\n");
			*/

			/* [使用 python draw_plot_lines.py 绘图]) */
		}
		
		// TODO: new_acc_data 为空
		//std::vector<std::vector<double>> new_acc_data{};
		//if (self->acc_data != NULL) {
		//	new_acc_data = self->acc_data;
		//	for (int i = 0; i < self->acc_data.size(); i++) {
		//		new_acc_data[i][0] = new_gyro_data[i][0];
		//	}
		//} 
		//else {
		//	new_acc_data.clear();
		//}
		//integrator->new_integrator = GyroIntegrator(new_gyro_data, false, integrator->initial_orientation, new_acc_data);
	}

	return true;
}

/**
 * @brief 自动同步多传感器数据
 *
 * 该函数使用给定的陀螺仪数据对 MyMultiSync 数据进行全自动同步。
 * 可以选择使用 Gyroflow 数据文件，并根据最大拟合误差和最大点数进行限制。
 *
 * @param myMultiSyncData 指向 MyMultiSync 结构的指针，包含待同步的数据等。
 * @param new_gyro_data 偏移后新的陀螺仪数据。
 * @param max_fitting_error 最大允许的拟合误差。
 * @param max_points 最大使用的点数。
 * @param debug_plots 是否启用调试绘图。
 * 
 * @return 如果同步成功返回 true，失败返回 false。
 */
static bool full_auto_sync(MyMultiSync* myMultiSyncData, float max_fitting_error = 0.02, int max_points = 9, bool debug_plots = false) {
	 
	multi_sync_init(myMultiSyncData);

	int max_sync_cost_tot = 10; // > 10 is nogo.
	int num_frames_analyze = 30;
	double fps = myMultiSyncData->cap.get_fps();
	int num_frames = myMultiSyncData->cap.get_frame_count();
	// 切片同步点
	std::vector<std::pair<int, int>> syncpoints{};
	get_recommended_syncpoints(fps, num_frames, syncpoints, num_frames_analyze, max_points);

	double max_sync_cost = static_cast<double>(max_sync_cost_tot) / 30 * num_frames_analyze;

	int num_syncs = static_cast<int>(syncpoints.size());
	printf("Analyzing %d slices\n", num_syncs);

	for (const auto& frameIndex_nFrames : syncpoints) {
		int frame_index = frameIndex_nFrames.first;
		int n_frames = frameIndex_nFrames.second;
		multi_sync_add_slice(myMultiSyncData, frame_index, n_frames, false);

		int m_sum = 0;
		auto transform_times_back = myMultiSyncData->transforms.back();
		for (auto& item : transform_times_back) {
			for (int i = 0; i < 3; i++) {
				if (std::abs(item[i] * fps) < 0.05) {
					m_sum += 1;
				}
			}
		}

		if (myMultiSyncData->sync_costs.back() > max_sync_cost) {
			printf("Removing slice due to large error: %f > %f\n \n", myMultiSyncData->sync_costs.back(), max_sync_cost);
			multi_sync_delete_slice(myMultiSyncData, -1);
		}
		else if (m_sum >= (0.95 * myMultiSyncData->transforms.back().size() * 3)) {
			printf("Removing slice due to lack of movement\n \n");
			multi_sync_delete_slice(myMultiSyncData, -1); // if more than 95% of the slice doesn't have significant movement (<3 deg/s)
		}
	}

	int success = multi_sync_compute(myMultiSyncData, max_fitting_error, debug_plots);
	if (!success) {
		success = multi_sync_compute(myMultiSyncData, max_fitting_error * 2, debug_plots); // larger bound
	}
	if (success) {
		printf("Auto sync complete\n");
		return true;
	}
	else {
		printf("Auto sync failed to converge. Sorry about that\n");
		return false;
	}
}

// 从 3x3 矩阵创建 Rotation3
static Rotation3 from_matrix(double m[3][3]) {
	Rotation3 rot;
	memcpy(rot.data, m, 9 * sizeof(double));
	rot.isNone = false; // 标记为有效
	return rot;
}
// 获取矩阵元素
static double mat_at(Mat* mat, int row, int col) {
	//return mat->data[row][col];
	return mat->at<double>(row, col);
}
// 检查矩阵类型
static int mat_type(Mat* mat) {
	return mat->type();
}
// cv_to_na 函数实现
static Rotation3 cv_to_na(Mat* r1) {
	if (mat_type(r1) != CV_64FC1) {
		fprintf(stderr, "Invalid matrix type\n");
		Rotation3 invalid_rot;
		memset(&invalid_rot, 0, sizeof(Rotation3));
		invalid_rot.isNone = true; // 标记为无效
		return invalid_rot;
	}

	double m[3][3];
	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			m[i][j] = mat_at(r1, i, j);
		}
	}

	return from_matrix(m);
}
static bool find_essential_mat(const std::vector<cv::Point2f>& points1, const std::vector<cv::Point2f>& points2, const Mat* essential_matrix,
	double confidence = 0.999, double threshold = 0.00001, int max_iter = 4000)
{
	//cv::Mat E = cv::Mat(3, 3, CV_64F);
	cv::Mat mask_mat;
	cv::Mat camera_matrix = Mat::eye(3, 3, CV_64F);
	cv::Mat E = cv::findEssentialMat(points1, points2, camera_matrix, cv::RANSAC, confidence, threshold, max_iter);

	essential_matrix = &E;
	//std::memcpy(essential_matrix, E.data, E.total() * E.elemSize());

	/*for (int i = 0; i < mask_mat.total(); i++) {
		mask[i] = mask_mat.at<uchar>(i);
	}*/

	Mat r1, t;
	int inliers = cv::recoverPose(E, points1, points2, camera_matrix, r1, t, 100000.0);
	if (inliers < 10) {
		printf("ERROR: Model not found \n");
		return false;
	}
	Rotation3 rot = cv_to_na(&r1);


	FrameResult entry;
	if (!rot.isNone) {
		//Results* results = get_results();
		//ResultEntry* entry = get_result_entry(results, ts);

		entry.rotation = rot; // 假设 Rotation3 是值类型

		printf("get rotation: \n");
		for (int i = 0; i < 3; i++) {
			for (int j = 0; j < 3; j++) {
				printf("%f, ", entry.rotation.data[i * 3 + j]);
			}
			printf("\n");
		}

		// TODO: entry.quat = Quat64::from_rotation_matrix(rot); // 假设有从 Rotation3 转换到 Quat64 的函数
		entry.quat.x = -8.3339327412933472e-05;
		entry.quat.y = -0.00020541553187548181;
		entry.quat.z = 0.00041124818508071878;
		entry.quat.w = 0.99999989086696695;

		// TODO: scaled_axis 计算 euler
		/*double rotvec[3];
		from_axis_angle
		rot.scaled_axis(rot, rotvec); // scaled_axis  假设有计算 scaled_axis 的函数
		for (int i = 0; i < 3; i++) {
			rotvec[i] *= (scaled_fps / every_nth_frame);
		}*/
		entry.euler.x = -0.0082824126754847127;
		entry.euler.y = -0.020414566060955437;
		entry.euler.z = 0.040870586392013894;
	}
	return true;
}

static bool optical_flow(ffmpeg_video_capture& cap)
{
	if (!cap.is_open()) {
		printf("ERROR: Cannot open file! \n");
		return false;
	}
	int2 org_size = int2(cap.get_width(), cap.get_height());
	bool show_optical = true;

	Mat prevgray, gray;
	Mat rgb, frame;
	Mat flow; // 光流图像

	Ptr<DenseOpticalFlow> algorithm = DISOpticalFlow::create(DISOpticalFlow::PRESET_MEDIUM); // 创建稠密光流计算对象（中等预设）

	int n = 0;
	//while (cap.read(frame)) {
	int _frame_idx;
	double _timestamp_mili_seconds;
	while (cap.read_one_frame_RGB(frame.data, _frame_idx, _timestamp_mili_seconds)) {

		//if (n++ < 200) continue;
		pyrDown(frame, frame);
		pyrDown(frame, frame);

		std::vector<cv::Point2f> points_a;
		std::vector<cv::Point2f> points_b;

		cvtColor(frame, gray, COLOR_BGR2GRAY);
		// 如果prevgray不为空，则计算当前帧和前一帧之间的光流
		if (!prevgray.empty()) {
			algorithm->calc(prevgray, gray, flow); // 计算光流


			// [CS] 显示一下光流结果
			if (show_optical) {
				Mat flow_uv[2];		   //光流图的分量
				Mat mag, ang;		   // 光流的大小与角度
				Mat hsv_split[3], hsv; // HSV色彩空间分量
				split(flow, flow_uv);				  // 分离光流的两个分量
				multiply(flow_uv[1], -1, flow_uv[1]); // 翻转y分量
				cartToPolar(flow_uv[0], flow_uv[1], mag, ang, true); // 将笛卡尔坐标转换为极坐标
				// 归一化光流的大小  
				normalize(mag, mag, 0, 1, NORM_MINMAX);
				// 是否设定HSV色彩空间的H、S、V分量
				hsv_split[0] = ang; // 角度字段
				hsv_split[1] = mag; // 光流大小字段
				hsv_split[2] = Mat::ones(ang.size(), ang.type()); // 光流可视化的V分量设为全1矩阵
				merge(hsv_split, 3, hsv); // 融合HSV的分量得到完整的HSV图像
				cvtColor(hsv, rgb, COLOR_HSV2BGR); // 将HSV色彩空间转化为BGR色彩空间
				rgb.convertTo(rgb, CV_8UC3, 255, 0);
				imshow("flow", rgb); // 显示光流图像
				imshow("orig", frame); // 显示原始图像
				waitKey(30);
			}

			int step = org_size.x / 15; // 15 points
			for (int i = 0; i < prevgray.cols; i += step) {
				for (int j = 0; j < prevgray.rows; j += step) {
					cv::Point2f pt = flow.at<cv::Vec2f>(j, i);
					points_a.emplace_back(i, j);
					points_b.emplace_back(i + pt.x, j + pt.y);
				}
			}
			std::pair<std::vector<cv::Point2f>, std::vector<cv::Point2f>> of = { points_a, points_b };
			Mat essentialMat;
			//int mask[4]; // 输出的掩码
			find_essential_mat(points_a, points_b, &essentialMat);
		}
		std::swap(prevgray, gray); // 更新前一帧的图像
	}
	return true;
}

static bool camera_video_IMU_timestamp_sync(const string& url_video, const vector<TimeIMU>& raw_imu, const cv::Mat& K, const cv::Mat& D, const cv::Size& calib_dimension, map<int64_t, double>& timestamp_offset_list)
{
	// 初始化数据
	MyMultiSync* myMultiSync = create_myMultiSync(url_video);
	myMultiSync->camera_matrix = K;
	myMultiSync->distortion_coeffs = D;
	myMultiSync->calib_dimension = calib_dimension;
	if (!myMultiSync->cap.is_open()) { 
		printf("cap is NOT opened!\n"); return false; 
	}
	// 加载 MIU gyro 数据
	/*if (!readGyroData("data_SonyIOSapp_4.15/Gyroscope.csv", myMultiSync->gyro)) {
		printf("Failed to read data from file.\n");
	}*/
	myMultiSync->gyro.clear();
	for (const auto& imu : raw_imu) {
		myMultiSync->gyro.push_back({ imu.timestamp_ms * 1e-3, imu.gyro.x * DEG2RAD, imu.gyro.y * DEG2RAD, imu.gyro.z * DEG2RAD });
	}

	// 运行时间戳同步
	bool ret = full_auto_sync(myMultiSync, myMultiSync->max_fitting_error, myMultiSync->max_syncs, false);
	timestamp_offset_list = myMultiSync->timestamp_offset_list; // 在函数内部得到结果
	// 释放内存
	destroy_myMultiSync(myMultiSync);
	return ret;
}

bool do_camera_imu_sync_timestamp_offset(const string& url_video, const vector<TimeIMU>& raw_imu, const double* K, const double* coff, const cv::Size& calib_dimension, map<int64_t, double>& timestamp_offset_list)
{
	cv::Mat camera_matrix = cv::Mat_<double>(3, 3);
	memcpy(camera_matrix.ptr<double>(), K, 9 * sizeof(double));

	cv::Mat distortion_coeffs = cv::Mat_<double>(4, 1);
	memcpy(distortion_coeffs.ptr<double>(), coff, 4 * sizeof(double));

	return camera_video_IMU_timestamp_sync(url_video, raw_imu, camera_matrix, distortion_coeffs, calib_dimension, timestamp_offset_list);
}

