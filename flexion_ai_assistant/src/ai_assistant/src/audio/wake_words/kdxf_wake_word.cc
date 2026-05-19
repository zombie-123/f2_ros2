#include "kdxf_wake_word.h"
#include "audio_service.h"
// #include "system_info.h"
// #include "assets.h"

// #include <esp_log.h>
// #include <esp_mn_iface.h>
// #include <esp_mn_models.h>
// #include <esp_mn_speech_commands.h>
#include <cJSON.h>

#define TAG "KdxfWakeWord"

KdxfWakeWord::KdxfWakeWord()
    : wake_word_pcm_(), wake_word_opus_() {
}

KdxfWakeWord::~KdxfWakeWord() {
    DestroyDetect();
}

bool KdxfWakeWord::Initialize(AudioCodec* codec
    // , srmodel_list_t* models_list
) {
    codec_ = codec;

    InitDetect();

    return true;
}

void KdxfWakeWord::InitDetect() {
    if(kdxfmic_ == nullptr) {
        // kdxfmic_ = std::make_unique<KdxfMic>();
        kdxfmic_ = new KdxfMic();

        awake_thread_ = std::thread([this]() {
            std::cout << "Run..." << std::endl;
            while (true) {
                if(awake_stopped_) {
                    break;
                }
                kdxfmic_->get_serial_data();
            }
        });
    }
}

void KdxfWakeWord::DestroyDetect() {
    // StopAwakeThread();
    awake_stopped_ = true;
    if (awake_thread_.joinable()) {
        awake_thread_.join();
    }

    if (kdxfmic_ != nullptr) {
        delete kdxfmic_;
        kdxfmic_ = nullptr;
    }
}

// void KdxfWakeWord::StopAwakeThread() {
//     awake_stopped_ = true;
//     if (awake_thread_.joinable()) {
//         awake_thread_.join();
//     }
// }

void KdxfWakeWord::OnWakeWordDetected(std::function<void(const std::string& wake_word, int wake_angle)> callback) {
    wake_word_detected_callback_ = callback;
}

void KdxfWakeWord::Start() {
    std::cout << "Start..." << std::endl;
    running_ = true;

    awake_stopped_ = false;

    // 每次开始唤醒检测，重新清除唤醒标识
    kdxfmic_->set_awake_flag(false);
    kdxfmic_->set_awake_angle(-9999);
}

void KdxfWakeWord::Stop() {
    std::cout << "Stop..." << std::endl;
    running_ = false;

    // StopAwakeThread();

    // 清除唤醒标识
    if (kdxfmic_ != nullptr) {
        kdxfmic_->set_awake_flag(false);
        kdxfmic_->set_awake_angle(-9999);
    }
}

// 对音频进行唤醒词检测
void KdxfWakeWord::Feed(const std::vector<int16_t>& data) {
    if (kdxfmic_ == nullptr || !running_) {
        // std::cout << "Feed 无法检测唤醒..." << std::endl;
        return;
    }
    // std::cout << "Feed 开始检测唤醒..." << std::endl;

    int result = kdxfmic_->get_awake_flag();
    int angle = kdxfmic_->get_awake_angle();
    if (result > 0) {
        std::cout << "科大讯飞6麦 检测到唤醒词================================================" << std::endl;

        // 清除唤醒标识
        kdxfmic_->set_awake_flag(false);
        kdxfmic_->set_awake_angle(-9999);

        last_detected_wake_word_ = "xiaoyue xiaoyue";

        // const char* source_dir = std::getenv("AI_ASSISTANT_SOURCE_DIR");
        // std::string base_path = std::string(source_dir) + "/audio/waked.pcm";
        // std::string cmd = "aplay -f S16_LE -r 16000 -c 1 " + base_path;
        // system(cmd.c_str());

        // 检测到唤醒词后，先关闭音频采集
        codec_->EnableInput(false);

        // 异步播放音频，避免阻塞
        std::thread([]() {
            std::cout << "异步播放唤醒音频..." << std::endl;
            const char* source_dir = std::getenv("AI_ASSISTANT_SOURCE_DIR");
            std::string base_path = std::string(source_dir) + "/audio/waked.pcm";
            std::string cmd = "aplay -f S16_LE -r 16000 -c 1 " + base_path;
            system(cmd.c_str());
        }).detach();

        // std::cout << "休眠2秒" << std::endl;
        // std::this_thread::sleep_for(std::chrono::milliseconds(2000));
        // std::cout << "继续运行..." << std::endl;

        running_ = false;
        if (wake_word_detected_callback_) {
            wake_word_detected_callback_(last_detected_wake_word_, angle);
        }

        // // 销毁检测器
        // SnowboyDetectDestructor(detector_);
        // detector_ = nullptr;
    } else {
        // std::cout << "没有检测到唤醒词" << std::endl;
    }
}

size_t KdxfWakeWord::GetFeedSize() {
    return OPUS_FRAME_DURATION_MS * 16000 / 1000;
}

void KdxfWakeWord::StoreWakeWordData(const std::vector<int16_t>& data) {
    // store audio data to wake_word_pcm_
    wake_word_pcm_.push_back(data);
    // keep about 2 seconds of data, detect duration is 30ms (sample_rate == 16000, chunksize == 512)
    while (wake_word_pcm_.size() > 2000 / 30) {
        wake_word_pcm_.pop_front();
    }
}

void KdxfWakeWord::EncodeWakeWordData() {
  
}

bool KdxfWakeWord::GetWakeWordOpus(std::vector<uint8_t>& opus) {
    std::unique_lock<std::mutex> lock(wake_word_mutex_);
    wake_word_cv_.wait(lock, [this]() {
        return !wake_word_opus_.empty();
    });
    opus.swap(wake_word_opus_.front());
    wake_word_opus_.pop_front();
    return !opus.empty();
}
