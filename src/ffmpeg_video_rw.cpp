#include "ffmpeg_video_rw.h"
 

ffmpeg_video_capture::ffmpeg_video_capture(string url_video)
{
    pFormatCtx = NULL;
    audioStreamIndex = -1;
    videoStreamIndex = -1;
    codecParameters = NULL;
    codecCtx = NULL;
    pFormatCtxOut = NULL;
    pFrameRGB = NULL;
    pFrame = NULL;
    m_is_open = false;

    init_ffmpeg_video_reader(url_video);
    get_frame_timestamp_list_pts();
}

ffmpeg_video_capture::~ffmpeg_video_capture()
{
    release();
}

// 释放ffmpeg资源
void ffmpeg_video_capture::release()
{
    if (pFormatCtx != NULL) {
        avformat_close_input(&pFormatCtx);
        pFormatCtx = NULL;
    }
    if (pFormatCtxOut != NULL) {
        avformat_close_input(&pFormatCtxOut);
        pFormatCtxOut = NULL;
    }
    if (pFormatCtx != NULL) {
        avformat_free_context(pFormatCtx);
        pFormatCtx = NULL;
    }
    if (sws_ctx != NULL) {
        sws_freeContext(sws_ctx);
        sws_ctx = NULL;
    }
    if (pFrame != NULL) {
        av_frame_free(&pFrame);
        pFrame = NULL;
    }
    if (pFrameRGB != NULL) {
        av_frame_free(&pFrameRGB);
        pFrameRGB = NULL;
    }
}

bool ffmpeg_video_capture::is_open()
{
    return m_is_open;
}

bool ffmpeg_video_capture::init_ffmpeg_video_reader(string url_video)
{
    avformat_network_init();
    av_log_set_callback(av_log_default_callback);

    pFormatCtx = nullptr;
    if (avformat_open_input(&pFormatCtx, url_video.c_str(), NULL, NULL) != 0) {
        printf("Cannot open input file");
        return false;
    }

    if (avformat_find_stream_info(pFormatCtx, NULL) < 0) {
        printf("Cannot find stream information");
        return  false;
    }

    audioStreamIndex = -1;
    videoStreamIndex = -1;
    for (unsigned i = 0; i < pFormatCtx->nb_streams; i++) {
        if (pFormatCtx->streams[i]->codecpar->codec_type == AVMEDIA_TYPE_AUDIO) {
            audioStreamIndex = i;
        }
        if (pFormatCtx->streams[i]->codecpar->codec_type == AVMEDIA_TYPE_VIDEO) {
            videoStreamIndex = i;
        }
    }
    if (videoStreamIndex == -1) {
        printf("Video stream not found");
        return false;
    }

    codecParameters = pFormatCtx->streams[videoStreamIndex]->codecpar;
    const AVCodec* codec = avcodec_find_decoder(codecParameters->codec_id);
    if (!codec) {
        printf("Codec not found");
        return false;
    }

    codecCtx = avcodec_alloc_context3(codec);
    if (!codecCtx) {
        fprintf(stderr, "Failed to allocate codec context\n");
        return false;
    }
    if (avcodec_parameters_to_context(codecCtx, codecParameters) < 0) {
        fprintf(stderr, "Failed to copy codec parameters to codec context\n");
        return false;
    }

    if (avcodec_open2(codecCtx, codec, nullptr) < 0) {
        fprintf(stderr, "Failed to open codec\n");
        return false;
    }

    AVRational frameRate = av_guess_frame_rate(pFormatCtx, pFormatCtx->streams[videoStreamIndex], NULL);
    m_fps = av_q2d(frameRate);

    m_frame_count = pFormatCtx->streams[videoStreamIndex]->nb_frames;
    m_duration = pFormatCtx->streams[videoStreamIndex]->duration;

    AVFormatContext* pFormatCtxOut = nullptr;
    avformat_alloc_output_context2(&pFormatCtxOut, NULL, NULL, "output.mp4");
    if (!pFormatCtxOut) { 
        fprintf(stderr, "Could not create output context\n");
        return false;
    }

    pFrameRGB = av_frame_alloc();
    m_frameRGB_buffer = nullptr;

    pFrame = av_frame_alloc();

    int numBytes = av_image_get_buffer_size(AV_PIX_FMT_RGB24, codecCtx->width, codecCtx->height, 1);
    m_frameRGB_buffer = (uint8_t*)av_malloc(numBytes * sizeof(uint8_t));
    av_image_fill_arrays(pFrameRGB->data, pFrameRGB->linesize, m_frameRGB_buffer, AV_PIX_FMT_BGR24, codecCtx->width, codecCtx->height, 1);

    pFrameRGB->width = codecCtx->width;
    pFrameRGB->height = codecCtx->height;

    sws_ctx = sws_getContext(codecCtx->width, codecCtx->height, codecCtx->pix_fmt, codecCtx->width, codecCtx->height, AV_PIX_FMT_BGR24, SWS_LANCZOS, nullptr, nullptr, nullptr);

    m_frame_idx = 0;
    m_is_open = true; // 打开成功的标记
    m_width = codecCtx->width;
    m_height = codecCtx->height;
    return true;
}

// 读取指定时间戳(pts)位置的视频帧
bool ffmpeg_video_capture::read_one_specific_frame_RGB(uint8_t* data, int frame_id)
{
    m_frame_idx = frame_id;
    int64_t timestamp = m_tm_ls.find(frame_id)->second;
    // 这里只能定位到timestamp之前的关键帧
    // 接着需要连续解码到timestamp时间戳位置的帧
    av_seek_frame(pFormatCtx, videoStreamIndex, timestamp, AVSEEK_FLAG_BACKWARD);

    //int nc_fms = 0;
    AVPacket packet;
    while (av_read_frame(pFormatCtx, &packet) >= 0) {
        if (packet.stream_index == videoStreamIndex) {

            int response = avcodec_send_packet(codecCtx, &packet);
            if (response < 0) {
                fprintf(stderr, "Error sending a packet for decoding\n");
                continue;
            }

            while (response >= 0) {
                response = avcodec_receive_frame(codecCtx, pFrame);
                if (response == AVERROR(EAGAIN) || response == AVERROR_EOF) {
                    break;
                }
                else if (response < 0) {
                    printf("Error during decoding.");
                    break;
                }

                // frame->pts需要计算才能得到真实的时间戳(秒为单位)
                // frame_tm = frame->pts * av_q2d(pFormatCtx->streams[videoStreamIndex]->time_base);
                //
                // nc_fms++;
                if (pFrame->pts == timestamp) {

                    sws_scale(sws_ctx, (const uint8_t* const*)pFrame->data, pFrame->linesize, 0, codecCtx->height, pFrameRGB->data, pFrameRGB->linesize);
                    memcpy(data, pFrameRGB->data[0], pFrameRGB->width * pFrameRGB->height * 3 * sizeof(uint8_t));
                    // printf("nc_fms=%d\n", nc_fms);
                    av_packet_unref(&packet);
                    return true; // 读取一帧就返回 
                }

                av_packet_unref(&packet);
            }
        }
        av_packet_unref(&packet);
    }
    return false;
}

//bool ffmpeg_video_capture::_get_frame_timestamp_map(map<int, int64_t>& tm_ls)
//{
//    tm_ls = m_tm_ls;
//    return true;
//}

int ffmpeg_video_capture::get_pos_frames()
{
    return m_frame_idx;
}

// 时间戳(ffmpeg内部使用)与帧号的查找表,用于指定任意帧读取
bool ffmpeg_video_capture::get_frame_timestamp_list_pts()
{
    m_tm_ls.clear();

    // 遍历一次，读取所有视频的时间戳,并不需要解码每帧视频
    AVPacket packet;
    int frame_idx = 0;
    double time_base = av_q2d(pFormatCtx->streams[videoStreamIndex]->time_base);
    while (av_read_frame(pFormatCtx, &packet) >= 0) {
        if (packet.stream_index == videoStreamIndex) {

            m_tm_ls.insert(pair<int, int64_t>(frame_idx, packet.pts));
            frame_idx++; // 帧号
        }
        av_packet_unref(&packet);
    }
    // 重置变量
    av_seek_frame(pFormatCtx, -1, 0, AVSEEK_FLAG_BACKWARD);
    return true;
}


bool ffmpeg_video_capture::get_frame_timestamp_list(map<int, double>& tm_ls)
{
    tm_ls.clear();

    // 遍历一次，读取所有视频的时间戳,并不需要解码每帧视频
    AVPacket packet;
    int frame_idx = 0;
    double time_base = av_q2d(pFormatCtx->streams[videoStreamIndex]->time_base);
    while (av_read_frame(pFormatCtx, &packet) >= 0) {
        if (packet.stream_index == videoStreamIndex) {

            double timestamp_mili_seconds = packet.pts * time_base;
            // 帧号从0开始
            tm_ls.insert(pair<int, double>(frame_idx, 1000.0 * timestamp_mili_seconds));
            frame_idx++; // 帧号
        }
        av_packet_unref(&packet);
    }
    // 重置变量
    av_seek_frame(pFormatCtx, -1, 0, AVSEEK_FLAG_BACKWARD);
    return true;
}

bool ffmpeg_video_capture::read_one_frame_RGB(uint8_t* data, int& frame_idx, double& timestamp_mili_seconds)
{
    AVPacket packet;
    while (av_read_frame(pFormatCtx, &packet) >= 0) {
        if (packet.stream_index == videoStreamIndex) {
            int response = avcodec_send_packet(codecCtx, &packet);
            if (response < 0) {
                fprintf(stderr, "Error sending a packet for decoding\n");
                continue;
            }
            while (response >= 0) {
                response = avcodec_receive_frame(codecCtx, pFrame);
                if (response == AVERROR(EAGAIN) || response == AVERROR_EOF) {
                    break;
                }
                else if (response < 0) {
                    printf("Error during decoding.");
                    break;
                }
                timestamp_mili_seconds = 1000.0 * pFrame->pts * av_q2d(pFormatCtx->streams[videoStreamIndex]->time_base);

                sws_scale(sws_ctx, (const uint8_t* const*)pFrame->data, pFrame->linesize, 0, codecCtx->height, pFrameRGB->data, pFrameRGB->linesize);

                // 读取一帧就返回
                memcpy(data, pFrameRGB->data[0], pFrameRGB->width * pFrameRGB->height * 3 * sizeof(uint8_t));
                frame_idx = m_frame_idx;
                m_frame_idx++; // 帧号
                av_packet_unref(&packet);
                return true;
            }
        }
        av_packet_unref(&packet);
    }
    return false;
}

