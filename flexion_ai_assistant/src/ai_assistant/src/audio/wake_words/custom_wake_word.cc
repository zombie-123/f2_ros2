#include "custom_wake_word.h"
#include "audio_service.h"
// #include "system_info.h"
// #include "assets.h"

// #include <esp_log.h>
// #include <esp_mn_iface.h>
// #include <esp_mn_models.h>
// #include <esp_mn_speech_commands.h>
#include <cJSON.h>

#define TAG "CustomWakeWord"

CustomWakeWord::CustomWakeWord()
    : wake_word_pcm_(), wake_word_opus_() {
}

CustomWakeWord::~CustomWakeWord() {

}

bool CustomWakeWord::Initialize(AudioCodec* codec
    // , srmodel_list_t* models_list
) {
    codec_ = codec;

    InitDetect();

    return true;
}

SnowboyDetect* CustomWakeWord::InitDetect() {
    if(detector_ == nullptr) {
        // 可以从环境变量或配置文件读取
        const char* source_dir = std::getenv("AI_ASSISTANT_SOURCE_DIR");
        std::string base_path = std::string(source_dir) + "/resources";

        std::string common_res_path = base_path + "/common.res";
        // std::string model_path = base_path + "/models/echo.pmdl";
        std::string model_path = base_path + "/models/xiaoyuexiaoyue.pmdl";

        detector_ = SnowboyDetectConstructor(common_res_path.c_str(), model_path.c_str());

        SnowboyDetectSetSensitivity(detector_, "0.5");
        SnowboyDetectSetAudioGain(detector_, 1);
        SnowboyDetectApplyFrontend(detector_, false);
    }
}

void CustomWakeWord::DestroyDetect() {
    if (detector_ == nullptr) {
        return;
    }
    SnowboyDetectDestructor(detector_);
    detector_ = nullptr;
}

void CustomWakeWord::OnWakeWordDetected(std::function<void(const std::string& wake_word, int wake_angle)> callback) {
    wake_word_detected_callback_ = callback;
}

void CustomWakeWord::Start() {
    running_ = true;
    
    InitDetect();
}

void CustomWakeWord::Stop() {
    running_ = false;

    DestroyDetect();
}

// 对音频进行唤醒词检测
void CustomWakeWord::Feed(const std::vector<int16_t>& data) {
    if (detector_ == nullptr || !running_) {
        // std::cout << "Feed 无法检测唤醒..." << std::endl;
        return;
    }
    // std::cout << "Feed 开始检测唤醒..." << std::endl;

    int result = SnowboyDetectRunDetection(detector_, data.data(), data.size(), false);
    if (result > 0) {
        std::cout << "Snowboy 检测到唤醒词================================================" << std::endl;
        last_detected_wake_word_ = "xiaoyue xiaoyue";

        const char* source_dir = std::getenv("AI_ASSISTANT_SOURCE_DIR");
        std::string base_path = std::string(source_dir) + "/audio/waked.pcm";
        std::string cmd = "aplay -f S16_LE -r 16000 -c 1 " + base_path;
        system(cmd.c_str());

        running_ = false;
        if (wake_word_detected_callback_) {
            wake_word_detected_callback_(last_detected_wake_word_, 0);
        }

        // // 销毁检测器
        // SnowboyDetectDestructor(detector_);
        // detector_ = nullptr;
    } else {
        // std::cout << "没有检测到唤醒词" << std::endl;
    }
}

size_t CustomWakeWord::GetFeedSize() {
    // if (multinet_model_data_ == nullptr) {
    //     return 0;
    // }
    // return multinet_->get_samp_chunksize(multinet_model_data_);
    // return 0;
    // return 60 * 16000 / 1000;
    // return 40 * 16000 / 1000;
    return OPUS_FRAME_DURATION_MS * 16000 / 1000;
}

void CustomWakeWord::StoreWakeWordData(const std::vector<int16_t>& data) {
    // store audio data to wake_word_pcm_
    wake_word_pcm_.push_back(data);
    // keep about 2 seconds of data, detect duration is 30ms (sample_rate == 16000, chunksize == 512)
    while (wake_word_pcm_.size() > 2000 / 30) {
        wake_word_pcm_.pop_front();
    }
}

void CustomWakeWord::EncodeWakeWordData() {
  
}

bool CustomWakeWord::GetWakeWordOpus(std::vector<uint8_t>& opus) {
    std::unique_lock<std::mutex> lock(wake_word_mutex_);
    wake_word_cv_.wait(lock, [this]() {
        return !wake_word_opus_.empty();
    });
    opus.swap(wake_word_opus_.front());
    wake_word_opus_.pop_front();
    return !opus.empty();
}
