#include "audio_service.h"
#include <esp_log.h>
#include <cstring>
#include <iostream>

// #define RATE_CVT_CFG(_src_rate, _dest_rate, _channel)        \
//     (esp_ae_rate_cvt_cfg_t)                                  \
//     {                                                        \
//         .src_rate        = (uint32_t)(_src_rate),            \
//         .dest_rate       = (uint32_t)(_dest_rate),           \
//         .channel         = (uint8_t)(_channel),              \
//         .bits_per_sample = ESP_AUDIO_BIT16,                  \
//         .complexity      = 2,                                \
//         .perf_type       = ESP_AE_RATE_CVT_PERF_TYPE_SPEED,  \
//     }
// 
// #define OPUS_DEC_CFG(_sample_rate, _frame_duration_ms)                                                    \
//     (esp_opus_dec_cfg_t)                                                                                  \
//     {                                                                                                     \
//         .sample_rate    = (uint32_t)(_sample_rate),                                                       \
//         .channel        = ESP_AUDIO_MONO,                                                                 \
//         .frame_duration = (esp_opus_dec_frame_duration_t)AS_OPUS_GET_FRAME_DRU_ENUM(_frame_duration_ms),  \
//         .self_delimited = false,                                                                          \
//     }

// #if CONFIG_USE_AUDIO_PROCESSOR
// #include "processors/afe_audio_processor.h"
// #else
// #include "processors/no_audio_processor.h"
// #endif
#include "processors/no_audio_processor.h"

// #if CONFIG_IDF_TARGET_ESP32S3 || CONFIG_IDF_TARGET_ESP32P4
// #include "wake_words/afe_wake_word.h"
// #include "wake_words/custom_wake_word.h"
// #else
// #include "wake_words/esp_wake_word.h"
// #endif
#include "wake_words/custom_wake_word.h"
#include "wake_words/kdxf_wake_word.h"

#include "common_audio_codec.h"

#define TAG "AudioService"

AudioService::AudioService() {

}

AudioService::~AudioService() {
    // if (opus_encoder_ != nullptr) {
    //     esp_opus_enc_close(opus_encoder_);
    // }
    // if (opus_decoder_ != nullptr) {
    //     esp_opus_dec_close(opus_decoder_);
    // }
    // if (input_resampler_ != nullptr) {
    //     esp_ae_rate_cvt_close(input_resampler_);
    // }
    // if (output_resampler_ != nullptr) {
    //     esp_ae_rate_cvt_close(output_resampler_);
    // }


}

void AudioService::Initialize(AudioCodec* codec) {
    codec_ = codec;
    codec_->Start();

    // 初始化音频编解码
    // esp_opus_dec_cfg_t opus_dec_cfg = OPUS_DEC_CFG(codec->output_sample_rate(), OPUS_FRAME_DURATION_MS);
    // auto ret = esp_opus_dec_open(&opus_dec_cfg, sizeof(esp_opus_dec_cfg_t), &opus_decoder_);
    // if (opus_decoder_ == nullptr) {
    //     ESP_LOGE(TAG, "Failed to create audio decoder, error code: %d", ret);
    // } else {
    //     decoder_sample_rate_ = codec->output_sample_rate();
    //     decoder_duration_ms_ = OPUS_FRAME_DURATION_MS;
    //     decoder_frame_size_ = decoder_sample_rate_ / 1000 * OPUS_FRAME_DURATION_MS;
    // }
    // esp_opus_enc_config_t opus_enc_cfg = AS_OPUS_ENC_CONFIG();
    // ret = esp_opus_enc_open(&opus_enc_cfg, sizeof(esp_opus_enc_config_t), &opus_encoder_);
    // if (opus_encoder_ == nullptr) {
    //     ESP_LOGE(TAG, "Failed to create audio encoder, error code: %d", ret);
    // } else {
    //     encoder_sample_rate_ = 16000;
    //     encoder_duration_ms_ = OPUS_FRAME_DURATION_MS;
    //     esp_opus_enc_get_frame_size(opus_encoder_, &encoder_frame_size_, &encoder_outbuf_size_);
    //     encoder_frame_size_ = encoder_frame_size_ / sizeof(int16_t);
    // }
    // if (codec->input_sample_rate() != 16000) {
    //     esp_ae_rate_cvt_cfg_t input_resampler_cfg = RATE_CVT_CFG(
    //         codec->input_sample_rate(), ESP_AUDIO_SAMPLE_RATE_16K, codec->input_channels());
    //     auto resampler_ret = esp_ae_rate_cvt_open(&input_resampler_cfg, &input_resampler_);
    //     if (input_resampler_ == nullptr) {
    //         ESP_LOGE(TAG, "Failed to create input resampler, error code: %d", resampler_ret);
    //     }
    // }

    // 解码参数
    decoder_sample_rate_ = codec->output_sample_rate();
    decoder_duration_ms_ = OPUS_FRAME_DURATION_MS;
    decoder_frame_size_ = decoder_sample_rate_ / 1000 * OPUS_FRAME_DURATION_MS;

    // 编码参数
    encoder_sample_rate_ = 16000;
    encoder_duration_ms_ = OPUS_FRAME_DURATION_MS;
    // esp_opus_enc_get_frame_size(opus_encoder_, &encoder_frame_size_, &encoder_outbuf_size_);
    encoder_frame_size_ = encoder_frame_size_ / sizeof(int16_t);

    // 创建唤醒词检测器
    SetModelsList();

// #if CONFIG_USE_AUDIO_PROCESSOR
//     audio_processor_ = std::make_unique<AfeAudioProcessor>();
// #else
//     audio_processor_ = std::make_unique<NoAudioProcessor>();
// #endif

    // 初始化音频处理器
    audio_processor_ = std::make_unique<NoAudioProcessor>();

    audio_processor_->OnOutput([this](std::vector<int16_t>&& data) {
        PushTaskToEncodeQueue(kAudioTaskTypeEncodeToSendQueue, std::move(data));
    });

    audio_processor_->OnVadStateChange([this](bool speaking) {
        voice_detected_ = speaking;
        if (callbacks_.on_vad_change) {
            callbacks_.on_vad_change(speaking);
        }
    });

    // esp_timer_create_args_t audio_power_timer_args = {
    //     .callback = [](void* arg) {
    //         AudioService* audio_service = (AudioService*)arg;
    //         audio_service->CheckAndUpdateAudioPowerState();
    //     },
    //     .arg = this,
    //     .dispatch_method = ESP_TIMER_TASK,
    //     .name = "audio_power_timer",
    //     .skip_unhandled_events = true,
    // };
    // esp_timer_create(&audio_power_timer_args, &audio_power_timer_);

    // // 定时检查音频设备电源状态，1秒检查一次
    // AudioService* audio_service = (AudioService*)arg;
    // audio_service->CheckAndUpdateAudioPowerState();
}

void AudioService::Start() {
    service_stopped_ = false;
    event_group_.ClearBits(
        AS_EVENT_AUDIO_TESTING_RUNNING | 
        AS_EVENT_WAKE_WORD_RUNNING | 
        AS_EVENT_AUDIO_PROCESSOR_RUNNING
    );

    // esp_timer_start_periodic(audio_power_timer_, 1000000);

// #if CONFIG_USE_AUDIO_PROCESSOR
//     /* Start the audio input task */
//     xTaskCreatePinnedToCore([](void* arg) {
//         AudioService* audio_service = (AudioService*)arg;
//         audio_service->AudioInputTask();
//         vTaskDelete(NULL);
//     }, "audio_input", 2048 * 3, this, 8, &audio_input_task_handle_, 0);
// 
//     /* Start the audio output task */
//     xTaskCreate([](void* arg) {
//         AudioService* audio_service = (AudioService*)arg;
//         audio_service->AudioOutputTask();
//         vTaskDelete(NULL);
//     }, "audio_output", 2048 * 2, this, 4, &audio_output_task_handle_);
// #else
//     /* Start the audio input task */
//     xTaskCreate([](void* arg) {
//         AudioService* audio_service = (AudioService*)arg;
//         audio_service->AudioInputTask();
//         vTaskDelete(NULL);
//     }, "audio_input", 2048 * 2, this, 8, &audio_input_task_handle_);
// 
//     /* Start the audio output task */
//     xTaskCreate([](void* arg) {
//         AudioService* audio_service = (AudioService*)arg;
//         audio_service->AudioOutputTask();
//         vTaskDelete(NULL);
//     }, "audio_output", 2048, this, 4, &audio_output_task_handle_);
// #endif
// 
    // /* Start the opus codec task */
    // xTaskCreate([](void* arg) {
    //     AudioService* audio_service = (AudioService*)arg;
    //     audio_service->OpusCodecTask();
    //     vTaskDelete(NULL);
    // }, "opus_codec", 2048 * 12, this, 2, &opus_codec_task_handle_);

    // 创建音频输入线程(读取音频进行唤醒词检测、添加音频到音频encode队列)
    // AudioService* audio_service = (AudioService*)arg;
    audio_input_thread_ = std::thread([this]() {
        AudioInputTask();
    });

    // 创建音频输出线程(读取音频待播放队列进行音频播放)
    // AudioService* audio_service = (AudioService*)arg;
    audio_output_thread_ = std::thread([this]() {
        AudioOutputTask();
    });

    // 创建opus编解码线程
    // 1、从音频decode队列读取音频到待播放队列，主程序通过调用PushPacketToDecodeQueue方法添加待播放音频
    // 2、从音频encode队列读取音频到待发送队列，然后出发回调事件通知主程序读取待发送队列进行音频发送
    // AudioService* audio_service = (AudioService*)arg;
    opus_codec_thread_ = std::thread([this]() {
        OpusCodecTask();
    });
}

void AudioService::Stop() {
    // esp_timer_stop(audio_power_timer_);
    service_stopped_ = true;

    event_group_.SetBits(
        AS_EVENT_AUDIO_TESTING_RUNNING |
        AS_EVENT_WAKE_WORD_RUNNING |
        AS_EVENT_AUDIO_PROCESSOR_RUNNING
    );

    // 关闭线程
    if (audio_input_thread_.joinable()) {
        audio_input_thread_.join();
    }
    if (audio_output_thread_.joinable()) {
        audio_output_thread_.join();
    }
    if (opus_codec_thread_.joinable()) {
        opus_codec_thread_.join();
    }

    std::lock_guard<std::mutex> lock(audio_queue_mutex_);
    audio_encode_queue_.clear();
    audio_decode_queue_.clear();
    audio_playback_queue_.clear();
    audio_testing_queue_.clear();
    audio_queue_cv_.notify_all();
}

bool AudioService::ReadAudioData(std::vector<int16_t>& data, int sample_rate, int samples) {
    // if (!codec_->input_enabled()) {
    //     esp_timer_stop(audio_power_timer_);
    //     esp_timer_start_periodic(audio_power_timer_, AUDIO_POWER_CHECK_INTERVAL_MS * 1000);
    //     codec_->EnableInput(true);
    // }
    // 
    // if (codec_->input_sample_rate() != sample_rate) {
    //     data.resize(samples * codec_->input_sample_rate() / sample_rate * codec_->input_channels());
    //     if (!codec_->InputData(data)) {
    //         return false;
    //     }
    //     if (input_resampler_ != nullptr) {
    //         uint32_t in_sample_num = data.size() / codec_->input_channels();
    //         uint32_t output_samples = 0;
    //         esp_ae_rate_cvt_get_max_out_sample_num(input_resampler_, in_sample_num, &output_samples);
    //         auto resampled = std::vector<int16_t>(output_samples * codec_->input_channels());
    //         uint32_t actual_output = output_samples;
    //         esp_ae_rate_cvt_process(input_resampler_, (esp_ae_sample_t)data.data(), in_sample_num,
    //                                (esp_ae_sample_t)resampled.data(), &actual_output);
    //         resampled.resize(actual_output * codec_->input_channels());
    //         data = std::move(resampled);
    //     }
    // } else {
    //     data.resize(samples * codec_->input_channels());
    //     if (!codec_->InputData(data)) {
    //         return false;
    //     }
    // }


    if (!codec_->input_enabled()) {
        codec_->EnableInput(true);
    }

    // 读取音频数据到data中
        // 音频采样率与sample_rate参数是否一致
            // 否：重采样数据到data中
            // 是：直接读取数据到data中
    // 由于code_实例化时已经配置采样率为16000,与目标采样率sample_rate一致,此处无需再重采样
    data.resize(samples * codec_->input_channels());
    if (!codec_->InputData(data)) {
        // std::cout << "读取音频失败..." << std::endl;
        return false;
    }
    // std::cout << "读取音频成功..." << std::endl;

    /* Update the last input time */
    last_input_time_ = std::chrono::steady_clock::now();
    debug_statistics_.input_count++;

// #if CONFIG_USE_AUDIO_DEBUGGER
//     // 音频调试：发送原始音频数据
//     if (audio_debugger_ == nullptr) {
//         audio_debugger_ = std::make_unique<AudioDebugger>();
//     }
//     audio_debugger_->Feed(data);
// #endif

    return true;
}

void AudioService::AudioInputTask() {
    while (true) {
        // 获取所有待处理事件
        // EventBits_t bits = xEventGroupWaitBits(event_group_, AS_EVENT_AUDIO_TESTING_RUNNING |
        //     AS_EVENT_WAKE_WORD_RUNNING | AS_EVENT_AUDIO_PROCESSOR_RUNNING,
        //     pdFALSE, pdFALSE, portMAX_DELAY);

        auto bits = event_group_.WaitBits(
            AS_EVENT_AUDIO_TESTING_RUNNING | 
            AS_EVENT_WAKE_WORD_RUNNING | 
            AS_EVENT_AUDIO_PROCESSOR_RUNNING,
            false,  // wait_for_all = false (OR 模式)
            false,  // clear_on_exit = false (不清除)
            0       // timeout_ms = 0 (无限等待)
        );

        // // 如果没有事件，可以短暂休眠避免CPU占用过高
        // if (bits == 0) {
        //     // 使用平台相关的休眠函数，例如：
        //     std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        //     continue;
        // }

        std::this_thread::sleep_for(std::chrono::milliseconds(1));

        if (service_stopped_) {
            break;
        }
        if (audio_input_need_warmup_) { // 音频输入预热
            audio_input_need_warmup_ = false;
            // vTaskDelay(pdMS_TO_TICKS(120));
            std::this_thread::sleep_for(std::chrono::milliseconds(120));
            continue;
        }

        // /* Used for audio testing in NetworkConfiguring mode by clicking the BOOT button */
        // if (bits & AS_EVENT_AUDIO_TESTING_RUNNING) {
        //     if (audio_testing_queue_.size() >= AUDIO_TESTING_MAX_DURATION_MS / OPUS_FRAME_DURATION_MS) {
        //         ESP_LOGW(TAG, "Audio testing queue is full, stopping audio testing");
        //         EnableAudioTesting(false);
        //         continue;
        //     }
        //     std::vector<int16_t> data;
        //     int samples = OPUS_FRAME_DURATION_MS * 16000 / 1000;
        //     if (ReadAudioData(data, 16000, samples)) {
        //         // If input channels is 2, we need to fetch the left channel data
        //         if (codec_->input_channels() == 2) {
        //             auto mono_data = std::vector<int16_t>(data.size() / 2);
        //             for (size_t i = 0, j = 0; i < mono_data.size(); ++i, j += 2) {
        //                 mono_data[i] = data[j];
        //             }
        //             data = std::move(mono_data);
        //         }
        //         PushTaskToEncodeQueue(kAudioTaskTypeEncodeToTestingQueue, std::move(data));
        //         continue;
        //     }
        // }

        // 读取音频进行唤醒词检测
        /* Feed the wake word */
        if (bits & AS_EVENT_WAKE_WORD_RUNNING) {
            std::vector<int16_t> data;
            int samples = wake_word_->GetFeedSize();
            if (samples > 0) {
                // std::cout << "读取音频" << std::endl;
                if (ReadAudioData(data, 16000, samples)) {
                    // std::cout << "读取到了音频，送入进行唤醒检测" << std::endl;
                    // 输入音频进行唤醒词检测
                    wake_word_->Feed(data);
                    continue;
                }
                // std::cout << "没有读取到音频，不进行唤醒检测" << std::endl;

                // // 从文件读取唤醒音频进行唤醒测试
                // CommonAudioCodec* cc = static_cast<CommonAudioCodec*>(codec_);
                // if (cc != nullptr) {
                //     std::string waked_sound_path = "echo_echo.wav";
                //     std::queue<std::vector<int16_t>> audioQueue = cc->loadAudioFromFile(waked_sound_path, 40);
                //     std::cout << "从file读取唤醒音频" << std::endl;
                //     while (!audioQueue.empty()) {
                //         std::cout << "读取到了音频，送入进行唤醒检测" << std::endl;
                //         const auto& frame = audioQueue.front();
                //         wake_word_->Feed(frame);
                //         audioQueue.pop();
                //         continue;
                //     }
                // } else {
                //     std::cout << "转换失败：不是CommonAudioCodec类型" << std::endl;
                // }
            }
        }

        /* Feed the audio processor */
        if (bits & AS_EVENT_AUDIO_PROCESSOR_RUNNING) {
            std::vector<int16_t> data;
            int samples = audio_processor_->GetFeedSize();
            if (samples > 0) {
                if (ReadAudioData(data, 16000, samples)) {
                    audio_processor_->Feed(std::move(data));
                    continue;
                }
            }
        }

        // ESP_LOGE(TAG, "Should not be here, bits: %lx", bits);
        // break;
        continue;
    }

    ESP_LOGW(TAG, "Audio input task stopped");
}

// 从audio_playback_queue_中取出音频数据进行播放
void AudioService::AudioOutputTask() {
    while (true) {
        std::unique_lock<std::mutex> lock(audio_queue_mutex_);
        audio_queue_cv_.wait(lock, [this]() { 
            return !audio_playback_queue_.empty() || service_stopped_; 
        });
        if (service_stopped_) {
            break;
        }

        auto task = std::move(audio_playback_queue_.front());
        audio_playback_queue_.pop_front();
        audio_queue_cv_.notify_all();
        lock.unlock();
        
        // if (!codec_->output_enabled()) {
        //     esp_timer_stop(audio_power_timer_);
        //     esp_timer_start_periodic(audio_power_timer_, AUDIO_POWER_CHECK_INTERVAL_MS * 1000);
        //     codec_->EnableOutput(true);
        // }
        // codec_->OutputData(task->pcm);

        // 调用播放功能，播放音频
        codec_->OutputData(task->pcm);


        /* Update the last output time */
        last_output_time_ = std::chrono::steady_clock::now();
        debug_statistics_.playback_count++;

#if CONFIG_USE_SERVER_AEC
        /* Record the timestamp for server AEC */
        if (task->timestamp > 0) {
            lock.lock();
            timestamp_queue_.push_back(task->timestamp);
        }
#endif
    }

    ESP_LOGW(TAG, "Audio output task stopped");
}

void AudioService::OpusCodecTask() {
    while (true) {
        std::unique_lock<std::mutex> lock(audio_queue_mutex_);
        audio_queue_cv_.wait(lock, [this]() {
            return service_stopped_ ||
                (!audio_encode_queue_.empty() && audio_send_queue_.size() < MAX_SEND_PACKETS_IN_QUEUE) ||
                (!audio_decode_queue_.empty() && audio_playback_queue_.size() < MAX_PLAYBACK_TASKS_IN_QUEUE);
        });
        if (service_stopped_) {
            break;
        }

        // 向待播放队列填充需要播放的音频
        /* Decode the audio from decode queue */
        if (!audio_decode_queue_.empty() && audio_playback_queue_.size() < MAX_PLAYBACK_TASKS_IN_QUEUE) {
            auto packet = std::move(audio_decode_queue_.front());
            audio_decode_queue_.pop_front();
            audio_queue_cv_.notify_all();
            lock.unlock();

            auto task = std::make_unique<AudioTask>();
            task->type = kAudioTaskTypeDecodeToPlaybackQueue;
            task->timestamp = packet->timestamp;

            // 根据音频参数判断是否需要重建采样器
            SetDecodeSampleRate(packet->sample_rate, packet->frame_duration);

            // if (opus_decoder_ != nullptr) {
            //     task->pcm.resize(decoder_frame_size_);
            //     esp_audio_dec_in_raw_t raw = {
            //         .buffer = (uint8_t *)(packet->payload.data()),
            //         .len = (uint32_t)(packet->payload.size()),
            //         .consumed = 0,
            //         .frame_recover = ESP_AUDIO_DEC_RECOVERY_NONE,
            //     };
            //     esp_audio_dec_out_frame_t out_frame = {
            //         .buffer = (uint8_t *)(task->pcm.data()),
            //         .len = (uint32_t)(task->pcm.size() * sizeof(int16_t)),
            //         .decoded_size = 0,
            //     };
            //     esp_audio_dec_info_t dec_info = {};
            //     std::unique_lock<std::mutex> decoder_lock(decoder_mutex_);
            //     auto ret = esp_opus_dec_decode(opus_decoder_, &raw, &out_frame, &dec_info);
            //     decoder_lock.unlock();
            //     if (ret == ESP_AUDIO_ERR_OK) {
            //         task->pcm.resize(out_frame.decoded_size / sizeof(int16_t));
            //         if (decoder_sample_rate_ != codec_->output_sample_rate() && output_resampler_ != nullptr) {
            //             uint32_t target_size = 0;
            //             esp_ae_rate_cvt_get_max_out_sample_num(output_resampler_, task->pcm.size(), &target_size);
            //             std::vector<int16_t> resampled(target_size);
            //             uint32_t actual_output = target_size;
            //             esp_ae_rate_cvt_process(output_resampler_, (esp_ae_sample_t)task->pcm.data(), task->pcm.size(),
            //                                     (esp_ae_sample_t)resampled.data(), &actual_output);
            //             resampled.resize(actual_output);
            //             task->pcm = std::move(resampled);
            //         }
            //         lock.lock();
            //         audio_playback_queue_.push_back(std::move(task));
            //         audio_queue_cv_.notify_all();
            //         debug_statistics_.decode_count++;
            //     } else {
            //         ESP_LOGE(TAG, "Failed to decode audio after resize, error code: %d", ret);
            //         lock.lock();
            //     }
            // } else {
            //     ESP_LOGE(TAG, "Audio decoder is not configured");
            //     lock.lock();
            // }
            // debug_statistics_.decode_count++;


            task->pcm.resize(decoder_frame_size_);

            std::unique_lock<std::mutex> decoder_lock(decoder_mutex_);


            // encode(audio_frame, opus_data, opus_data_size)
            CommonAudioCodec* cc = static_cast<CommonAudioCodec*>(codec_);
            // cc->encode(task->pcm, opus_data, opus_data_size);

            // std::vector<uint8_t> opus_data;
            std::vector<int16_t> pcm_data;

            cc->decode(packet->payload.data(), packet->payload.size(), pcm_data);

            decoder_lock.unlock();

            task->pcm = std::move(pcm_data);

            lock.lock();
            audio_playback_queue_.push_back(std::move(task));
            audio_queue_cv_.notify_all();
            debug_statistics_.decode_count++;


            debug_statistics_.decode_count++;
        }
        
        // 向待发送队列填充需要发送的音频（从麦克风读取的音频）
        /* Encode the audio to send queue */
        if (!audio_encode_queue_.empty() && audio_send_queue_.size() < MAX_SEND_PACKETS_IN_QUEUE) {
            auto task = std::move(audio_encode_queue_.front());
            audio_encode_queue_.pop_front();
            audio_queue_cv_.notify_all();
            lock.unlock();

            auto packet = std::make_unique<AudioStreamPacket>();
            packet->frame_duration = OPUS_FRAME_DURATION_MS;
            packet->sample_rate = 16000;
            packet->timestamp = task->timestamp;

            // if (opus_encoder_ != nullptr && task->pcm.size() == encoder_frame_size_) {
            //     std::vector<uint8_t> buf(encoder_outbuf_size_);
            //     esp_audio_enc_in_frame_t in = {
            //         .buffer = (uint8_t *)(task->pcm.data()),
            //         .len = (uint32_t)(encoder_frame_size_ * sizeof(int16_t)),
            //     };
            //     esp_audio_enc_out_frame_t out = {
            //         .buffer = buf.data(),
            //         .len = (uint32_t)encoder_outbuf_size_,
            //         .encoded_bytes = 0,
            //     };
            //     auto ret = esp_opus_enc_process(opus_encoder_, &in, &out);
            //     if (ret == ESP_AUDIO_ERR_OK) {
            //         packet->payload.assign(buf.data(), buf.data() + out.encoded_bytes);
            // 
            //         if (task->type == kAudioTaskTypeEncodeToSendQueue) {
            //             {
            //                 std::lock_guard<std::mutex> lock2(audio_queue_mutex_);
            //                 audio_send_queue_.push_back(std::move(packet));
            //             }
            //             if (callbacks_.on_send_queue_available) {
            //                 callbacks_.on_send_queue_available();
            //             }
            //         } else if (task->type == kAudioTaskTypeEncodeToTestingQueue) {
            //             std::lock_guard<std::mutex> lock2(audio_queue_mutex_);
            //             audio_testing_queue_.push_back(std::move(packet));
            //         }
            //         debug_statistics_.encode_count++;
            //     } else {
            //         ESP_LOGE(TAG, "Failed to encode audio, error code: %d", ret);
            //     }
            // } else {
            //     ESP_LOGE(TAG, "Failed to encode audio: encoder not configured or invalid frame size (got %u, expected %u)",
            //              task->pcm.size(), encoder_frame_size_);
            // }


            // // encoder_frame_size_ 是每帧的样本数
            // // 计算公式: 采样率 × 帧时长(秒)
            // encoder_frame_size_ = 16000 * (OPUS_FRAME_DURATION_MS / 1000.0);
            // // 如果 OPUS_FRAME_DURATION_MS = 20，则:
            // encoder_frame_size_ = 16000 * 0.02 = 320;  // 样本数

            // // encoder_outbuf_size_ 是编码后的最大输出缓冲区大小
            // // Opus 官方建议值: 4000 字节足够大多数场景
            // // 更保守的计算: 每帧最大可能输出约 1275 字节（对于 20ms 帧）
            // encoder_outbuf_size_ = 4000;  // 字节



            /////////////////////////////////////////

            // encoder_frame_size_ 是每帧的样本数
            // 计算公式: 采样率 × 帧时长(秒)
            encoder_frame_size_ = 16000 * (OPUS_FRAME_DURATION_MS / 1000.0);
            // encoder_frame_size_ = 960;  // 样本数 (16000 * 0.06)

            // encoder_outbuf_size_ 是编码后的最大输出缓冲区大小
            encoder_outbuf_size_ = 4000;  // 字节（推荐值，对所有帧长度都安全）

            // std::cout << "待发送的pcm大小: " << task->pcm.size() << std::endl;
            // std::cout << "encoder_frame_size_大小: " << encoder_frame_size_ << std::endl; 
            // std::cout << "==============" << std::endl;


            if (task->pcm.size() == encoder_frame_size_) {
                // encoder_outbuf_size_ = ?

                std::vector<uint8_t> buf(encoder_outbuf_size_);

                // encode(audio_frame, opus_data, opus_data_size)
                CommonAudioCodec* cc = static_cast<CommonAudioCodec*>(codec_);
                // cc->encode(task->pcm, opus_data, opus_data_size);

                // 使用标准 libopus API 替代 ESP 封装
                opus_int32 encoded_bytes = opus_encode(
                    cc->encoder,
                    task->pcm.data(),           // 输入 PCM 数据
                    encoder_frame_size_,        // 帧大小（样本数）
                    buf.data(),                 // 输出缓冲区
                    encoder_outbuf_size_        // 输出缓冲区大小
                );

                // std::cout << "encoded_bytes: " << encoded_bytes << std::endl;
                // std::cout << "|||||||||||||||" << std::endl;

                if (encoded_bytes > 0) {
                    // 填充音频数据
                    // packet->payload.assign(buf.data(), buf.data() + out.encoded_bytes);
                    packet->payload.assign(buf.data(), buf.data() + encoded_bytes);

                    if (task->type == kAudioTaskTypeEncodeToSendQueue) {
                        {
                            std::lock_guard<std::mutex> lock2(audio_queue_mutex_);
                            audio_send_queue_.push_back(std::move(packet));
                        }
                        if (callbacks_.on_send_queue_available) {
                            callbacks_.on_send_queue_available();
                        }
                    }
                    // else if (task->type == kAudioTaskTypeEncodeToTestingQueue) {
                    //     std::lock_guard<std::mutex> lock2(audio_queue_mutex_);
                    //     audio_testing_queue_.push_back(std::move(packet));
                    // }
                    debug_statistics_.encode_count++;
                }  else {
                    ESP_LOGE(TAG, "Failed to encode audio, error code ===: %d\n", encoded_bytes);
                }
            } else {
                ESP_LOGE(TAG, "Failed to encode audio: encoder not configured or invalid frame size (got %u, expected %u)",
                         task->pcm.size(), encoder_frame_size_);
            }

            lock.lock();
        }
    }

    ESP_LOGW(TAG, "Opus codec task stopped");
}

void AudioService::SetDecodeSampleRate(int sample_rate, int frame_duration) {
    // if (decoder_sample_rate_ == sample_rate && decoder_duration_ms_ == frame_duration) {
    //     return;
    // }
    // std::unique_lock<std::mutex> decoder_lock(decoder_mutex_);
    // if (opus_decoder_ != nullptr) {
    //     esp_opus_dec_close(opus_decoder_);
    //     opus_decoder_ = nullptr;
    // }
    // decoder_lock.unlock();
    // esp_opus_dec_cfg_t opus_dec_cfg = OPUS_DEC_CFG(sample_rate, frame_duration);
    // auto ret = esp_opus_dec_open(&opus_dec_cfg, sizeof(esp_opus_dec_cfg_t), &opus_decoder_);
    // if (opus_decoder_ == nullptr) {
    //     ESP_LOGE(TAG, "Failed to create audio decoder, error code: %d", ret);
    //     return;
    // }
    // decoder_sample_rate_ = sample_rate;
    // decoder_duration_ms_ = frame_duration;
    // decoder_frame_size_ = decoder_sample_rate_ / 1000 * frame_duration;
    // 
    // auto codec = Board::GetInstance().GetAudioCodec();
    // if (decoder_sample_rate_ != codec->output_sample_rate()) {
    //     ESP_LOGI(TAG, "Resampling audio from %d to %d", decoder_sample_rate_, codec->output_sample_rate());
    //     if (output_resampler_ != nullptr) {
    //         esp_ae_rate_cvt_close(output_resampler_);
    //         output_resampler_ = nullptr;
    //     }
    //     esp_ae_rate_cvt_cfg_t output_resampler_cfg = RATE_CVT_CFG(
    //         decoder_sample_rate_, codec->output_sample_rate(), ESP_AUDIO_MONO);
    //     auto resampler_ret = esp_ae_rate_cvt_open(&output_resampler_cfg, &output_resampler_);
    //     if (output_resampler_ == nullptr) {
    //         ESP_LOGE(TAG, "Failed to create output resampler, error code: %d", resampler_ret);
    //     }
    // }
}

void AudioService::PushTaskToEncodeQueue(AudioTaskType type, std::vector<int16_t>&& pcm) {
    auto task = std::make_unique<AudioTask>();
    task->type = type;
    task->pcm = std::move(pcm);
    /* Push the task to the encode queue */
    std::unique_lock<std::mutex> lock(audio_queue_mutex_);

    /* If the task is to send queue, we need to set the timestamp */
    if (type == kAudioTaskTypeEncodeToSendQueue && !timestamp_queue_.empty()) {
        if (timestamp_queue_.size() <= MAX_TIMESTAMPS_IN_QUEUE) {
            task->timestamp = timestamp_queue_.front();
        } else {
            ESP_LOGW(TAG, "Timestamp queue (%u) is full, dropping timestamp", timestamp_queue_.size());
        }
        timestamp_queue_.pop_front();
    }

    audio_queue_cv_.wait(lock, [this]() { 
        return audio_encode_queue_.size() < MAX_ENCODE_TASKS_IN_QUEUE; 
    });
    audio_encode_queue_.push_back(std::move(task));
    audio_queue_cv_.notify_all();
}

bool AudioService::PushPacketToDecodeQueue(std::unique_ptr<AudioStreamPacket> packet, bool wait) {
    std::unique_lock<std::mutex> lock(audio_queue_mutex_);
    if (audio_decode_queue_.size() >= MAX_DECODE_PACKETS_IN_QUEUE) {
        if (wait) {
            // 等待解码队列直到还有可用空间
            audio_queue_cv_.wait(lock, [this]() { 
                return audio_decode_queue_.size() < MAX_DECODE_PACKETS_IN_QUEUE; 
            });
        } else {
            return false;
        }
    }
    audio_decode_queue_.push_back(std::move(packet));
    audio_queue_cv_.notify_all();
    return true;
}

std::unique_ptr<AudioStreamPacket> AudioService::PopPacketFromSendQueue() {
    std::lock_guard<std::mutex> lock(audio_queue_mutex_);
    if (audio_send_queue_.empty()) {
        return nullptr;
    }
    auto packet = std::move(audio_send_queue_.front());
    audio_send_queue_.pop_front();
    audio_queue_cv_.notify_all();
    return packet;
}

void AudioService::EncodeWakeWord() {
    if (wake_word_) {
        wake_word_->EncodeWakeWordData();
    }
}

const std::string& AudioService::GetLastWakeWord() const {
    return wake_word_->GetLastDetectedWakeWord();
}

std::unique_ptr<AudioStreamPacket> AudioService::PopWakeWordPacket() {
    auto packet = std::make_unique<AudioStreamPacket>();
    if (wake_word_->GetWakeWordOpus(packet->payload)) {
        return packet;
    }
    return nullptr;
}

void AudioService::EnableWakeWordDetection(bool enable) {
    if (!wake_word_) {
        return;
    }

    ESP_LOGD(TAG, "%s wake word detection", enable ? "Enabling" : "Disabling");
    if (enable) {
        if (!wake_word_initialized_) {
            if (!wake_word_->Initialize(codec_
                // , models_list_
            )) {
                ESP_LOGE(TAG, "Failed to initialize wake word");
                return;
            }
            wake_word_initialized_ = true;
        }
        wake_word_->Start();
        event_group_.SetBits(AS_EVENT_WAKE_WORD_RUNNING);
    } else {
        wake_word_->Stop();
        event_group_.ClearBits(AS_EVENT_WAKE_WORD_RUNNING);
    }
}

void AudioService::EnableVoiceProcessing(bool enable) {
    ESP_LOGD(TAG, "%s voice processing", enable ? "Enabling" : "Disabling");
    if (enable) {
        if (!audio_processor_initialized_) {
            audio_processor_->Initialize(
                codec_, OPUS_FRAME_DURATION_MS
                // , models_list_
            );
            audio_processor_initialized_ = true;
        }

        /* We should make sure no audio is playing */
        ResetDecoder();
        audio_input_need_warmup_ = true;
        audio_processor_->Start();
        event_group_.SetBits(AS_EVENT_AUDIO_PROCESSOR_RUNNING);
    } else {
        std::cout << "清除 AS_EVENT_AUDIO_PROCESSOR_RUNNING" << std::endl;

        // if (codec_->input_enabled()) {
        //     codec_->EnableInput(false);
        // }
        codec_->EnableInput(false);

        audio_processor_->Stop();
        event_group_.ClearBits(AS_EVENT_AUDIO_PROCESSOR_RUNNING);
    }
}

// void AudioService::EnableAudioTesting(bool enable) {
//     ESP_LOGI(TAG, "%s audio testing", enable ? "Enabling" : "Disabling");
//     if (enable) {
//         event_group_.SetBits(AS_EVENT_AUDIO_TESTING_RUNNING);
//     } else {
//         event_group_.ClearBits(AS_EVENT_AUDIO_TESTING_RUNNING);
//         /* Copy audio_testing_queue_ to audio_decode_queue_ */
//         std::lock_guard<std::mutex> lock(audio_queue_mutex_);
//         audio_decode_queue_ = std::move(audio_testing_queue_);
//         audio_queue_cv_.notify_all();
//     }
// }

void AudioService::EnableDeviceAec(bool enable) {
    ESP_LOGI(TAG, "%s device AEC", enable ? "Enabling" : "Disabling");
    if (!audio_processor_initialized_) {
        audio_processor_->Initialize(codec_, OPUS_FRAME_DURATION_MS
            // , models_list_
        );
        audio_processor_initialized_ = true;
    }

    audio_processor_->EnableDeviceAec(enable);
}

void AudioService::SetCallbacks(AudioServiceCallbacks& callbacks) {
    callbacks_ = callbacks;
}

// 播放音效文件
void AudioService::PlaySound(const std::string_view& ogg) {
    // 播放音频
    if (!codec_->output_enabled()) {
        // esp_timer_stop(audio_power_timer_);
        // esp_timer_start_periodic(audio_power_timer_, AUDIO_POWER_CHECK_INTERVAL_MS * 1000);
        codec_->EnableOutput(true);
    }

    const uint8_t* buf = reinterpret_cast<const uint8_t*>(ogg.data());
    size_t size = ogg.size();
    size_t offset = 0;

    // auto find_page = [&](size_t start)->size_t {
    //     for (size_t i = start; i + 4 <= size; ++i) {
    //         if (buf[i] == 'O' && buf[i+1] == 'g' && buf[i+2] == 'g' && buf[i+3] == 'S') return i;
    //     }
    //     return static_cast<size_t>(-1);
    // };
    // 
    // bool seen_head = false;
    // bool seen_tags = false;
    // int sample_rate = 16000; // 默认值
    // 
    // while (true) {
    //     size_t pos = find_page(offset);
    //     if (pos == static_cast<size_t>(-1)) break;
    //     offset = pos;
    //     if (offset + 27 > size) break;
    // 
    //     const uint8_t* page = buf + offset;
    //     uint8_t page_segments = page[26];
    //     size_t seg_table_off = offset + 27;
    //     if (seg_table_off + page_segments > size) break;
    // 
    //     size_t body_size = 0;
    //     for (size_t i = 0; i < page_segments; ++i) body_size += page[27 + i];
    // 
    //     size_t body_off = seg_table_off + page_segments;
    //     if (body_off + body_size > size) break;
    // 
    //     // Parse packets using lacing
    //     size_t cur = body_off;
    //     size_t seg_idx = 0;
    //     while (seg_idx < page_segments) {
    //         size_t pkt_len = 0;
    //         size_t pkt_start = cur;
    //         bool continued = false;
    //         do {
    //             uint8_t l = page[27 + seg_idx++];
    //             pkt_len += l;
    //             cur += l;
    //             continued = (l == 255);
    //         } while (continued && seg_idx < page_segments);
    // 
    //         if (pkt_len == 0) continue;
    //         const uint8_t* pkt_ptr = buf + pkt_start;
    // 
    //         if (!seen_head) {
    //             // 解析OpusHead包
    //             if (pkt_len >= 19 && std::memcmp(pkt_ptr, "OpusHead", 8) == 0) {
    //                 seen_head = true;
    //                 // OpusHead结构：[0-7] "OpusHead", [8] version, [9] channel_count, [10-11] pre_skip
    //                 // [12-15] input_sample_rate, [16-17] output_gain, [18] mapping_family
    //                 if (pkt_len >= 12) {
    //                     uint8_t version = pkt_ptr[8];
    //                     uint8_t channel_count = pkt_ptr[9];
    //                     if (pkt_len >= 16) {
    //                         // 读取输入采样率 (little-endian)
    //                         sample_rate = pkt_ptr[12] | (pkt_ptr[13] << 8) |
    //                                     (pkt_ptr[14] << 16) | (pkt_ptr[15] << 24);
    //                         ESP_LOGI(TAG, "OpusHead: version=%d, channels=%d, sample_rate=%d",
    //                                version, channel_count, sample_rate);
    //                     }
    //                 }
    //             }
    //             continue;
    //         }
    //         if (!seen_tags) {
    //             // Expect OpusTags in second packet
    //             if (pkt_len >= 8 && std::memcmp(pkt_ptr, "OpusTags", 8) == 0) {
    //                 seen_tags = true;
    //             }
    //             continue;
    //         }
    // 
    //         // Audio packet (Opus)
    //         auto packet = std::make_unique<AudioStreamPacket>();
    //         packet->sample_rate = sample_rate;
    //         packet->frame_duration = 60;
    //         packet->payload.resize(pkt_len);
    //         std::memcpy(packet->payload.data(), pkt_ptr, pkt_len);
    //         PushPacketToDecodeQueue(std::move(packet), true);
    //     }
    // 
    //     offset = body_off + body_size;
    // }


    size_t pkt_len = 0;


    // Audio packet (Opus)
    int sample_rate = 16000; // 默认值
    auto packet = std::make_unique<AudioStreamPacket>();
    packet->sample_rate = sample_rate;
    packet->frame_duration = 60;
    packet->payload.resize(pkt_len);
    // 填充音频数据到payload中
    // std::memcpy(packet->payload.data(), pkt_ptr, pkt_len);
    // 向audio_decode_queue_中增加待播放音频
    PushPacketToDecodeQueue(std::move(packet), true);
}

bool AudioService::IsIdle() {
    std::lock_guard<std::mutex> lock(audio_queue_mutex_);
    return audio_encode_queue_.empty() && 
            audio_decode_queue_.empty() && 
            audio_playback_queue_.empty() && 
            audio_testing_queue_.empty();
}

void AudioService::ResetDecoder() {
    std::lock_guard<std::mutex> lock(audio_queue_mutex_);
    std::unique_lock<std::mutex> decoder_lock(decoder_mutex_);
    // if (opus_decoder_ != nullptr) {
    //     esp_opus_dec_reset(opus_decoder_);
    // }
    decoder_lock.unlock();
    timestamp_queue_.clear();
    audio_decode_queue_.clear();
    audio_playback_queue_.clear();
    audio_testing_queue_.clear();
    audio_queue_cv_.notify_all();
}

// void AudioService::CheckAndUpdateAudioPowerState() {
//     auto now = std::chrono::steady_clock::now();
//     auto input_elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_input_time_).count();
//     auto output_elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_output_time_).count();
// 
//     // 距离最后一次读取音频时间过长，为了节能关闭音频输入通道
//     if (input_elapsed > AUDIO_POWER_TIMEOUT_MS && codec_->input_enabled()) {
//         codec_->EnableInput(false);
//     }
//     // 距离最后一次播放音频时间过长，为了节能关闭音频输出通道
//     if (output_elapsed > AUDIO_POWER_TIMEOUT_MS && codec_->output_enabled()) {
//         codec_->EnableOutput(false);
//     }
//     if (!codec_->input_enabled() && !codec_->output_enabled()) {
//         esp_timer_stop(audio_power_timer_);
//     }
// }

void AudioService::SetModelsList(
    // srmodel_list_t* models_list
) {
    // models_list_ = models_list;

// #if CONFIG_IDF_TARGET_ESP32S3 || CONFIG_IDF_TARGET_ESP32P4
//     if (esp_srmodel_filter(models_list_, ESP_MN_PREFIX, NULL) != nullptr) {
//         wake_word_ = std::make_unique<CustomWakeWord>();
//     } else if (esp_srmodel_filter(models_list_, ESP_WN_PREFIX, NULL) != nullptr) {
//         wake_word_ = std::make_unique<AfeWakeWord>();
//     } else {
//         wake_word_ = nullptr;
//     }
// #else
//     if (esp_srmodel_filter(models_list_, ESP_WN_PREFIX, NULL) != nullptr) {
//         wake_word_ = std::make_unique<EspWakeWord>();
//     } else {
//         wake_word_ = nullptr;
//     }
// #endif

    // 初始化唤醒词检测器
    // wake_word_ = std::make_unique<CustomWakeWord>();
    wake_word_ = std::make_unique<KdxfWakeWord>();

    if (wake_word_) {
        wake_word_->OnWakeWordDetected([this](const std::string& wake_word, int wake_angle) {
            if (callbacks_.on_wake_word_detected) {
                callbacks_.on_wake_word_detected(wake_word, wake_angle);
            }
        });
    }
}

bool AudioService::IsAfeWakeWord() {
#if CONFIG_IDF_TARGET_ESP32S3 || CONFIG_IDF_TARGET_ESP32P4
    return wake_word_ != nullptr && dynamic_cast<AfeWakeWord*>(wake_word_.get()) != nullptr;
#else
    return false;
#endif
}
