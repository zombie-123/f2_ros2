#ifndef VOLUME_CONTROLLER_H
#define VOLUME_CONTROLLER_H

#include <iostream>
#include <cstdlib>
#include <string>
#include <sstream>

class VolumeController {
public:
    virtual ~VolumeController() = default;
    
    // 获取音量，百分比 0-100%，（-1获取失败）
    virtual int get_volume() = 0;
    
    // 设置音量，百分比 1-100%
    virtual void set_volume(int percentage) = 0;
    
    // 调整音量，百分比 10(增加10%)  -10(减少10%)
    virtual void adjust_volume(int percentage) = 0;
    
    // 设置静音
    virtual void mute() = 0;
    
    // 取消静音
    virtual void unmute() = 0;
};


class AmixerVolumeController : public VolumeController {
private:
    std::string device_;      // 声卡设备，如 "Device" 或 "0"
    std::string control_;     // 控制器名称，如 "PCM" 或 "Master"
    
    // 执行 amixer 命令
    int execute_command(const std::string& cmd);
    
public:
    // 构造函数
    AmixerVolumeController(const std::string& device = "0", 
                          const std::string& control = "Master");
    
    int get_volume() override;
    void set_volume(int percentage) override;
    void adjust_volume(int percentage) override;
    void mute() override;
    void unmute() override;
};


class PulseVolumeController : public VolumeController {
private:
    std::string sink_;  // 音频输出设备，如 "@DEFAULT_SINK@" 或具体的 sink 名称
    
    // 执行 pactl 命令
    int execute_command(const std::string& cmd);
    
public:
    // 构造函数，默认使用系统默认音频输出
    PulseVolumeController(const std::string& sink = "@DEFAULT_SINK@");
    
    int get_volume() override;
    void set_volume(int percentage) override;
    void adjust_volume(int percentage) override;
    void mute() override;
    void unmute() override;
};

#endif // VOLUME_CONTROLLER_H