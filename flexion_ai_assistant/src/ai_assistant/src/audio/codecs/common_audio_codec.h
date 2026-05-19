#ifndef COMMON_AUDIO_CODEC_H
#define COMMON_AUDIO_CODEC_H

#include <vector>
#include <queue>
#include <mutex>
#include <condition_variable>
#include <opus/opus.h>
#include <cstdint>
#include <thread>
#include <atomic>
#include <cmath>
#include <cstring>
#include <portaudio.h>
#include <memory>

#include "audio_codec.h"

// 用于打包opus二进制数据的协议
struct BinProtocol {
    uint16_t version;
    uint16_t type;
    uint32_t payload_size;
    uint8_t payload[];
} __attribute__((packed));

struct BinProtocolInfo {
    uint16_t version;
    uint16_t type;
};

class CommonAudioCodec : public AudioCodec {
public:
    // 构造函数，传入录音参数
    CommonAudioCodec(int sample_rate = 16000, int channels = 1, int frame_duration_ms = 40);
    ~CommonAudioCodec();

    int get_sample_rate() const { return sample_rate; }
    int get_channels() const { return channels; }
    int get_frame_duration() const { return frame_duration_ms; }

    // check if recorded audio queue is empty
    bool recordedQueueIsEmpty() const { return recordedAudioQueue.empty(); }
    // check if playback audio queue is empty
    bool playbackQueueIsEmpty() const { return playbackQueue.empty(); }

    // 启动录音
    bool startRecording();

    // 停止录音
    bool stopRecording();

    // 清空录音队列
    void clearRecordedAudioQueue();

    // 启动播放
    bool startPlaying();

    // 停止播放
    bool stopPlaying();

    // 清空播放队列
    void clearPlaybackAudioQueue();

    /**
     * get recorded audio data from recordedAudioQueue.
     * 
     * @param recordedData The recorded audio data.
     * @return true if recorded audio data is available, false is empty.
     * @note This function is blocking.
     */
    bool getRecordedAudio(std::vector<int16_t>& recordedData);

    /**
     * add a frame to the playback queue.
     * 
     * @param pcm_frame The PCM frame to add.
     */
    void addFrameToPlaybackQueue(const std::vector<int16_t>& pcm_frame);

    /**
     * Load audio data from a file and split it into frames.
     * 
     * @param filename The path to the audio file.
     * @param frame_duration_ms The duration of each frame in milliseconds.
     * @return A queue of audio frames.
     */
    std::queue<std::vector<int16_t>> loadAudioFromFile(const std::string& filename, int frame_duration_ms);

    /**
     * Save any queue of audio data to a PCM file.
     * 
     * @param filename The path to the PCM file.
     * @param audioQueue The queue containing audio data.
     */
    void saveToPCMFile(const std::string& filename, const std::queue<std::vector<int16_t>>& audioQueue);

    /**
     * Save recorded audio to a PCM file.
     * 
     * @param filename The path to the PCM file.
     */
    void saveToPCMFile(const std::string& filename);


    /**
     * Encode a PCM frame to Opus
     *
     * @param [in] pcm_frame The PCM frame to encode.
     * @param [out] opus_data The Opus data.
     * @param [out] opus_data_size The size of the Opus data.
     * @return true if encoding is successful, false otherwise.
     */
    bool encode(const std::vector<int16_t>& pcm_frame, uint8_t* opus_data, size_t& opus_data_size);

    /**
     * Decode Opus data to PCM frame
     * 
     * @param [in] opus_data The Opus data to decode.
     * @param [in] opus_data_size The size of the Opus data.
     * @param [out] pcm_frame The decoded PCM frame.
     * @return true if decoding is successful, false otherwise.
     */
    bool decode(const uint8_t* opus_data, size_t opus_data_size, std::vector<int16_t>& pcm_frame);

    /**
     * Pack an Opus frame into a binary protocol frame (for trans via websocket).
     * 
     * @param [in] payload The Opus data to pack.
     * @param [in] payload_size The size of the Opus data.
     * @param [in] ws_protocol_version The websocket protocol version, to send the audio.
     * @return A pointer to the packed binary protocol frame.
     */
    BinProtocol* PackBinFrame(const uint8_t* payload, size_t payload_size, int ws_protocol_version);

    /**
     * Unpack a binary protocol frame into an Opus frame.
     * 
     * @param [in] packed_data The packed binary protocol frame(received uint8_t).
     * @param [in] packed_data_size The size of the packed data.
     * @param [out] protocol_info The protocol info, just info!.
     * @param [out] opus_data The unpacked Opus data payload.
     * @return true if unpacking is successful, false otherwise.
     */
    bool UnpackBinFrame(const uint8_t* packed_data, size_t packed_data_size, BinProtocolInfo& protocol_info, std::vector<uint8_t>& opus_data);

    


    std::mutex data_if_mutex_;
    virtual int Read(int16_t* dest, int samples) override;
    virtual int Write(const int16_t* data, int samples) override;

    virtual void SetOutputVolume(int volume) override;
    virtual void EnableInput(bool enable) override;
    virtual void EnableOutput(bool enable) override;

    
    // 设置音量（0.0 - 2.0，建议不超过1.0）
    void setVolume(float volume) {
        volume = std::clamp(volume, MIN_VOLUME, MAX_BOOST_VOLUME);
        targetVolume.store(volume);
        currentVolume.store(volume);
    }
    
    // 获取当前音量
    float getCurrentVolume() const {
        return currentVolume.load();
    }
    
    // 获取目标音量
    float getTargetVolume() const {
        return targetVolume.load();
    }
    
    // 静音/取消静音
    void setMute(bool mute) {
        if (mute) {
            setVolume(0.0f);
        } else {
            setVolume(1.0f);
        }
    }
    
    // // 音量渐变到指定值
    // void fadeToVolume(float volume, float fadeTimeSeconds = 1.0f) {
    //     volume = std::clamp(volume, MIN_VOLUME, MAX_BOOST_VOLUME);
    //     // 计算渐变步长
    //     float currentVol = currentVolume.load();
    //     float diff = volume - currentVol;
    //     // 根据采样率和帧大小计算回调频率
    //     float callbackFreq = static_cast<float>(sample_rate) / (sample_rate / 1000 * frame_duration_ms);
    //     float totalSteps = fadeTimeSeconds * callbackFreq;
    //     if (totalSteps > 0) {
    //         // 这里可以实现更复杂的渐变逻辑
    //         // 当前实现使用固定步长
    //         setVolume(volume);
    //     }
    // }


    // 增加音量（默认步长20%）
    void increaseVolume(float step = 0.2f) {
        float current = targetVolume.load();
        float newVolume = current + step;
        setVolume(newVolume);  // setVolume内部已有范围限制
    }
    
    // 减小音量（默认步长20%）
    void decreaseVolume(float step = 0.2f) {
        float current = targetVolume.load();
        float newVolume = current - step;
        setVolume(newVolume);  // setVolume内部已有范围限制
    }
    
    // 音量步进控制（正数增加，负数减小）
    void adjustVolume(float step) {
        if (step > 0) {
            increaseVolume(step);
        } else if (step < 0) {
            decreaseVolume(-step);  // 转为正数
        }
        // step == 0 时不做任何操作
    }
    
    // // 设置音量步长并调整
    // void stepVolume(int steps, float stepSize = 0.05f) {
    //     float totalAdjustment = steps * stepSize;
    //     adjustVolume(totalAdjustment);
    // }
    
    // 获取音量百分比（0-100）
    int getVolumePercentage() const {
        return static_cast<int>(std::round(currentVolume.load() * 100.0f));
    }
    
    // 设置音量百分比（0-200，超过100会有增益但可能失真）
    void setVolumePercentage(int percentage) {
        float volume = std::clamp(percentage, 0, 200) / 100.0f;
        setVolume(volume);
    }
    
    // 音量增减（按百分比）
    void increaseVolumePercentage(int percentage = 5) {
        int current = getVolumePercentage();
        setVolumePercentage(current + percentage);
    }
    
    void decreaseVolumePercentage(int percentage = 5) {
        int current = getVolumePercentage();
        setVolumePercentage(current - percentage);
    }

    // Opus 编码器的状态
    OpusEncoder* encoder;
    OpusDecoder* decoder;

private:
    // PortAudio 录音回调函数
    static int recordCallback(const void *inputBuffer, void *outputBuffer,
                              unsigned long framesPerBuffer,
                              const PaStreamCallbackTimeInfo* timeInfo,
                              PaStreamCallbackFlags statusFlags,
                              void *userData);

    // PortAudio 播放回调函数
    static int playCallback(const void *inputBuffer, void *outputBuffer,
                            unsigned long framesPerBuffer,
                            const PaStreamCallbackTimeInfo* timeInfo,
                            PaStreamCallbackFlags statusFlags,
                            void *userData);

    // // Opus 编码器的状态
    // OpusEncoder* encoder;
    // // Opus 解码器
    // OpusDecoder* decoder;

    bool paInitialized = false;

    // 采样率
    int sample_rate;
    // 通道数
    int channels;
    int frame_duration_ms;

    // 录音相关
    std::queue<std::vector<int16_t>> recordedAudioQueue;
    std::mutex recordedAudioMutex;
    std::condition_variable recordedAudioCV;
    PaStream* recordStream;
    bool isRecording;
    // 播放相关
    std::queue<std::vector<int16_t>> playbackQueue;
    std::mutex playbackMutex;
    PaStream* playbackStream;
    bool isPlaying;

    // 初始化编码器、解码器
    bool initializeOpus();
    // 释放 Opus 相关资源 编码器、解码器
    void cleanupOpus();

    // 音量控制相关成员变量
    std::atomic<float> targetVolume{1.0f};     // 目标音量
    std::atomic<float> currentVolume{1.0f};    // 当前音量
    static constexpr float VOLUME_FADE_STEP = 0.002f;  // 音量渐变步长（每个回调周期的变化量）
    static constexpr float MIN_VOLUME = 0.0f;
    static constexpr float MAX_SAFE_VOLUME = 1.0f;     // 安全的最大音量
    static constexpr float MAX_BOOST_VOLUME = 2.0f;    // 允许的最大增益音量

    // 限幅器参数
    static constexpr float LIMITER_THRESHOLD = 0.95f;  // 限幅阈值
    static constexpr float LIMITER_RATIO = 10.0f;      // 压缩比

    // // 平滑音量更新
    // void updateVolume() {
    //     float target = targetVolume.load();
    //     float current = currentVolume.load();
        
    //     if (std::abs(current - target) <= VOLUME_FADE_STEP) {
    //         currentVolume.store(target);
    //     } else if (current < target) {
    //         currentVolume.store(std::min(target, current + VOLUME_FADE_STEP));
    //     } else {
    //         currentVolume.store(std::max(target, current - VOLUME_FADE_STEP));
    //     }
    // }
    
    // 软限幅器 - 防止音频削波
    int16_t applySoftLimiter(float sample) {
        // 归一化到 [-1.0, 1.0] 范围
        float normalizedSample = sample / 32767.0f;
        
        // 应用软限幅
        if (std::abs(normalizedSample) > LIMITER_THRESHOLD) {
            float sign = (normalizedSample >= 0) ? 1.0f : -1.0f;
            float excess = std::abs(normalizedSample) - LIMITER_THRESHOLD;
            float compressed = excess / LIMITER_RATIO;
            normalizedSample = sign * (LIMITER_THRESHOLD + compressed);
        }
        
        // 确保在安全范围内
        normalizedSample = std::clamp(normalizedSample, -1.0f, 1.0f);
        
        // 转换回 int16_t
        return static_cast<int16_t>(normalizedSample * 32767.0f);
    }
    
    // 应用音量并防止爆音
    int16_t applyVolumeWithProtection(int16_t inputSample, float volume) {
        // 使用浮点数进行计算以避免整数溢出
        float floatSample = static_cast<float>(inputSample) * volume;
        
        // 应用软限幅器
        return applySoftLimiter(floatSample);
    }
};

#endif // COMMON_AUDIO_CODEC_H