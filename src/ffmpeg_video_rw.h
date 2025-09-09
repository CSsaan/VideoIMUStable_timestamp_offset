#ifndef FFMPEG_VIDEO_RW_H
#define FFMPEG_VIDEO_RW_H

extern "C" {
#include <libavformat/avformat.h>
#include <libavcodec/avcodec.h>
#include <libavutil/avutil.h>
#include <libavutil/imgutils.h>
#include <libswscale/swscale.h>
}

#include <string>
#include <vector>
#include <map>

using namespace std;

// 使用ffmpeg读取mp4视频的每一帧及其时间戳
// dm-2025-4-9
class ffmpeg_video_capture {
public:
	ffmpeg_video_capture(string url_video);
	~ffmpeg_video_capture();

	bool is_open();
	int  get_width() { return m_width; }
	int  get_height() { return m_height; }
	double get_fps() { return m_fps; }
	int get_frame_count() { return m_frame_count; }

	void release();

	bool read_one_frame_RGB(uint8_t* data, int& frame_idx, double& timestamp_mili_seconds);

	// 时间戳(秒为单位)与帧号查找表
	bool get_frame_timestamp_list(map<int, double>& tm_ls);

	// 读取指定时间戳(pts)位置的视频帧
	bool read_one_specific_frame_RGB(uint8_t* data, int frame_id);

	//bool _get_frame_timestamp_map(map<int, int64_t>& tm_ls);
	int get_pos_frames();

private:
	// 时间戳(ffmpeg内部使用)与帧号的查找表,用于指定任意帧读取
	bool get_frame_timestamp_list_pts();

	bool init_ffmpeg_video_reader(string url_video);

	string m_url_video;
	double m_fps;
	bool m_is_open;
	int m_width, m_height, m_frame_count, m_duration;

	uint8_t* m_frameRGB_buffer;
	struct SwsContext* sws_ctx;
	int m_frame_idx;

	AVFormatContext* pFormatCtx;
	int audioStreamIndex;
	int videoStreamIndex;
	AVCodecParameters* codecParameters;
	AVCodecContext* codecCtx;
	AVRational frameRate;
	AVFormatContext* pFormatCtxOut;
	AVFrame* pFrameRGB;
	AVFrame* pFrame;

	map<int, int64_t> m_tm_ls;
};


#endif
