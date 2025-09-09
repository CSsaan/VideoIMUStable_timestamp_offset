#include <opencv2/video/tracking.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/calib3d/calib3d.hpp>
#include <opencv2/imgproc/types_c.h>
#include "stab_header.h"

using namespace cv;
using namespace std;


const Mat identityMatrix = Mat::eye(3, 3, CV_64F);
const Mat coffMatrix = (Mat_<double>(4, 1) << 0, 0, 0, 0);
bool draw_corners = true;           // 绘制角点
bool show_corrected_fisheye = true; // 测试镜头校正效果
const string test_correct_fisheye_picture = "data/data_CHESS_BOARD/chessboard.jpg";

// 提取特征点
void calibrate_feed_frame(vector<vector<Point3f>>& objPoints, vector<vector<Point2f>>& all_matches, Mat gray, Size org_size, float pt_scale, int gridX = 10, int gridY = 7) {
	int width = org_size.width;
	int height = org_size.height;
	Size grid_size(gridX, gridY); // 棋盘格角点数 (14, 8) (9, 6)
	const double max_sharpness = 1.0;
	static double sum_sharpness = 0.0;

	//let img_points = self.image_points.clone();
	//let all_matches = self.all_matches.clone();
	//let is_forced = self.forced_frames.contains(&frame);
	//let sum_sharpness = self.sum_sharpness.clone();

	//let digital_lens = self.digital_lens.as_ref().map(| x | DistortionModel::from_name(&x));
	//let digital_lens_params_opt = self.digital_lens_params.clone();

	 // Apply contrast and brightness
	double contrast = 2.0;
	double brightness = -50.0;

	//gray.convertTo(fm, CV_32FC1);
	Mat m_gray = gray.clone();
	m_gray = m_gray * contrast + brightness;
	convertScaleAbs(m_gray, m_gray);
	//equalizeHist(m_gray, m_gray); // 直方图拉伸
	vector<Point2f> corners;
	static int a = 1;
	printf("\n[Process Chessboard num]:%d \n", a++);
	{
		// [CS] 转世界坐标系3D
		vector<Point3f> objWorldPoints; //转换世界空间3D角点坐标
		for (int i = 0; i < grid_size.height; i++)
		{
			for (int j = 0; j < grid_size.width; j++)
			{
				objWorldPoints.push_back(Point3f((float)j, (float)i, 0.0f));
			}
		}
		bool findSuccess = findChessboardCorners(m_gray, grid_size, corners);
		//bool findSuccess = findChessboardCornersSB(m_gray, grid_size, corners, CALIB_CB_EXHAUSTIVE | CALIB_CB_ACCURACY); //检测棋盘角点
		if (!findSuccess || !corners.size()) {
			printf("Could not find chessboard corners! \n");
			return;
		}
		//printf("findChessboardCorners corners.size() : %d \n", corners.size());

		TermCriteria criteria(CV_TERMCRIT_EPS | CV_TERMCRIT_ITER, 30, 0.001); //提取亚像元迭代终止条件
		cornerSubPix(m_gray, corners, Size(11, 11), Size(-1, -1), criteria);  //提取亚像元角点
		//绘制角点
		if (draw_corners) {
			drawChessboardCorners(m_gray, grid_size, corners, findSuccess);
			imshow("drawChessboardCorners", m_gray);
			waitKey(30);
		}
		// 计算锐度
		Scalar sharpness = estimateChessboardSharpness(m_gray, grid_size, corners, 0.8f, false);
		printf("Estimated Chessboard Sharpness: %f, %f, %f, %f \n", sharpness[0], sharpness[1], sharpness[2], sharpness[3]); /* sharpness:(平均锐度, 平均最小亮度, 平均最大亮度, 0): 5.129694, 43.871796, 255.000000, 0.000000 */
		//保存所有2d点
		if (sharpness[0] > max_sharpness) {
			sum_sharpness += sharpness[0];
			for (int i = 0; i < corners.size(); i++) {
				corners[i].x *= pt_scale;
				corners[i].y *= pt_scale;
			}
			/*vector<Point2f> scaledCorners;
			for (const auto& corner : corners) {
				scaledCorners.emplace_back(min(corner.x * pt_scale, (float)width), min(corner.y * pt_scale, (float)height));
			}*/

			all_matches.push_back(corners);
			objPoints.push_back(objWorldPoints);
			printf("Good frames: %d, Average sharpness: %f \n", static_cast<int>(all_matches.size()), sum_sharpness / all_matches.size());
			//waitKey(0);
		}
	}
}

// 棋盘格校准内参数
double do_calibrate_camera_matrix_coff(Mat& k, Mat& d, vector<vector<Point3f>>& objWorldPoints, vector<vector<Point2f>>& all_matches, vector<Mat>& found_frames, Size org_size, Size small_size) {

	TermCriteria calib_criteria(TermCriteria::EPS | TermCriteria::COUNT, 30, 1e-6); // TermCriteria::EPS | TermCriteria::MAX_ITER

	int width = org_size.width;
	int height = org_size.height;

	//int iterations = 10;
	//int max_images = 10;
	//if (found_frames.size() <= max_images || max_images == 0) {
	//	iterations = 1;
	//}
	//for (int itr = 0; itr < iterations; itr++) {
	//}

	if (all_matches.size() == 1) {
		k = identityMatrix;
		d = coffMatrix;
		return 999.0000;
	}

	Mat _rv, _tv;
	double rms = fisheye::calibrate(objWorldPoints, all_matches, org_size, k, d, _rv, _tv, fisheye::CALIB_FIX_SKEW | fisheye::CALIB_RECOMPUTE_EXTRINSIC, calib_criteria);
	/*Mat cameraMatrix, distCoeffs, rvecs, tvecs;
	double rms_2 = calibrateCamera(objWorldPoints, all_matches, org_size, cameraMatrix, distCoeffs, rvecs, tvecs);
	if (rms_2 < rms) {
		k = cameraMatrix.clone();
		d = distCoeffs.colRange(0, 4);
		rms = rms_2;
	}*/
	printf("\n rms = %f \n", rms);
	if (rms >= 0.0) {
		return rms;
	}
	else {
		printf("Failed to calibrate!\n");
		//return make_tuple(999.0, Mat(), Mat(), vector<int>());
		return 999.0000;
	}
}

bool rectify_camera_params_coff(string url_video, int gridX, int gridY, double* camera_params, double* camera_coff, double* rms)
{
	VideoCapture cap(url_video);
	Mat frame;
	if (!cap.isOpened()) {
		printf("Could not open the input video: %s\n", url_video.c_str());
		return false;
	}
	int total_frames = static_cast<int>(cap.get(CAP_PROP_FRAME_COUNT));

	float pt_scale = 1.0;
	int workSize_height = 1080; // 校准使用的宽高，视频分辨率较高则下采样
	int nFrames_need = 50; // 最少需要的帧数
	int nGap_skip = total_frames / nFrames_need; // 帧间隔

	vector<vector<Point2f>> all_matches;
	vector<vector<Point3f>> objPoints;

	Size org_size, small_size;
	int idx = 0;
	while (cap.read(frame))
	{
		if (nGap_skip > 0 && (idx++ % nGap_skip) != 0) { // 帧数比较多 => 则需要跳帧
			continue;
		}

		float progress = (float)idx / (float)total_frames;
		printf("n:%d, progress:%2f \n", idx, progress * 100.0f);
		Mat small;
		int width = frame.cols;
		int height = frame.rows;
		if (workSize_height > 0 && frame.rows > workSize_height) {
			pt_scale = (float)frame.rows / workSize_height;
			width = (int)round((float)width / pt_scale);
			height = (int)round((float)height / pt_scale);
			resize(frame, small, Size(width, height));
			printf("height: %d, pt_scale: %f\n", height, pt_scale);
		}
		else {
			small = frame.clone();
		}
		cvtColor(small, small, COLOR_BGR2GRAY); // 转灰度

		org_size = frame.size();
		small_size = small.size();
		/*if (org_size.width > 0 && org_size.height > 0) {
			pt_scale = (float)org_size.height / height;

		}*/
		calibrate_feed_frame(objPoints, all_matches, small, org_size, pt_scale, gridX, gridY);
	}
	cap.release();

	Mat camera_matrix, coff;
	vector<Mat> _MAP;
	if (all_matches.size() > 2)
	{
		*rms = do_calibrate_camera_matrix_coff(camera_matrix, coff, objPoints, all_matches, _MAP, org_size, small_size);
		
#if 1
		// 测试校正效果
		if (show_corrected_fisheye && *rms < 1.0)
		{
			/*camera_matrix = (
			cv::Mat_<double>(3, 3) <<
			2337.3612312071446, 0.0, 957.0504674003165,
			0.0, 2336.4277691128386, 546.8101504680371,
			0.0, 0.0, 1.0);
			coff = (cv::Mat_<double>(4, 1) <<
			0.2616050020222665, 1.1063780199431006, -20.683336122687162, 123.89854667144976);*/


			destroyAllWindows();
			Mat inputFrame = imread(test_correct_fisheye_picture);
			if (camera_matrix.empty() || coff.empty()) {
				printf("\nError: Calibration parameters are empty.\n");
				return false;
			}
			if (inputFrame.empty()) {
				printf("\nError: inputFrame are empty.\n");
				return false;
			}
			Size imageSize = inputFrame.size();

			Mat mapx, mapy;
			Mat corrected;
			fisheye::initUndistortRectifyMap(camera_matrix, coff, Matx33d::eye(), camera_matrix, imageSize, CV_16SC2, mapx, mapy);
			remap(inputFrame, corrected, mapx, mapy, INTER_LINEAR, BORDER_TRANSPARENT);
			Mat HConcatResult;
			hconcat(inputFrame, corrected, HConcatResult);
			imshow("origon-corrected(Press any key to close window)", HConcatResult);
			waitKey(0);
			destroyAllWindows();
		}
#endif
		// 拷贝结果
		memcpy(camera_params, camera_matrix.ptr<double>(), 9 * sizeof(double));
		memcpy(camera_coff, coff.ptr<double>(), 4 * sizeof(double));

		return true;
	}
	return false;
}
