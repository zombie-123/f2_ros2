#include <cstdlib>
#include <sstream>
#include <iostream>
#include <regex>

#include "volume_controller.h"

// ============================================
// AmixerVolumeController 实现
// ============================================
AmixerVolumeController::AmixerVolumeController(const std::string& device, 
                        const std::string& control)
    : device_(device), control_(control) {}

// 执行 amixer 命令
int AmixerVolumeController::execute_command(const std::string& cmd) {
    int ret = system(cmd.c_str());
    if (ret != 0) {
        std::cerr << "Command failed: " << cmd << std::endl;
    }
    return ret;
}

int AmixerVolumeController::get_volume() {
    std::ostringstream cmd;
    cmd << "amixer -c " << device_
        << " sget " << control_;

    FILE* pipe = popen(cmd.str().c_str(), "r");
    if (!pipe) {
        std::cerr << "Failed to run command: " << cmd.str() << std::endl;
        return -1;
    }

    std::string output;
    char buffer[256];
    while (fgets(buffer, sizeof(buffer), pipe) != nullptr) {
        output += buffer;
    }

    pclose(pipe);

    // 使用正则提取 [xx%]
    std::regex volume_regex(R"(\[(\d+)%\])");
    std::smatch match;

    if (std::regex_search(output, match, volume_regex)) {
        return std::stoi(match[1]);
    }

    std::cerr << "Failed to parse volume from output\n";
    return -1;
}

void AmixerVolumeController::set_volume(int percentage) {
    if (percentage < 0) percentage = 0;
    if (percentage > 100) percentage = 100;
    
    std::ostringstream cmd;
    cmd << "amixer -c " << device_ 
        << " sset " << control_ 
        << " " << percentage << "%";
    execute_command(cmd.str());
}

void AmixerVolumeController::adjust_volume(int percentage) {
    std::ostringstream cmd;
    cmd << "amixer -c " << device_ 
        << " sset " << control_ << " ";
    
    if (percentage > 0) {
        cmd << percentage << "%+";
    } else if (percentage < 0) {
        cmd << (-percentage) << "%-";
    } else {
        return; // 0 表示不调整
    }
    
    execute_command(cmd.str());
}

void AmixerVolumeController::mute() {
    std::ostringstream cmd;
    cmd << "amixer -c " << device_ 
        << " sset " << control_ 
        << " mute";
    execute_command(cmd.str());
}

void AmixerVolumeController::unmute() {
    std::ostringstream cmd;
    cmd << "amixer -c " << device_ 
        << " sset " << control_ 
        << " unmute";
    execute_command(cmd.str());
}



// ============================================
// PulseVolumeController 实现
// ============================================
// 构造函数，默认使用系统默认音频输出
PulseVolumeController::PulseVolumeController(const std::string& sink)
    : sink_(sink) {}

// 执行 pactl 命令
int PulseVolumeController::execute_command(const std::string& cmd) {
    int ret = system(cmd.c_str());
    if (ret != 0) {
        std::cerr << "Command failed: " << cmd << std::endl;
    }
    return ret;
}

int PulseVolumeController::get_volume() {
    return -1;
}

void PulseVolumeController::set_volume(int percentage) {
    if (percentage < 0) percentage = 0;
    if (percentage > 100) percentage = 100;
    
    std::ostringstream cmd;
    cmd << "pactl set-sink-volume " << sink_ 
        << " " << percentage << "%";
    execute_command(cmd.str());
}

void PulseVolumeController::adjust_volume(int percentage) {
    std::ostringstream cmd;
    cmd << "pactl set-sink-volume " << sink_ << " ";
    
    if (percentage > 0) {
        cmd << "+" << percentage << "%";
    } else if (percentage < 0) {
        cmd << percentage << "%";  // 负号已包含
    } else {
        return; // 0 表示不调整
    }
    
    execute_command(cmd.str());
}

void PulseVolumeController::mute() {
    std::ostringstream cmd;
    cmd << "pactl set-sink-mute " << sink_ << " 1";
    execute_command(cmd.str());
}

void PulseVolumeController::unmute() {
    std::ostringstream cmd;
    cmd << "pactl set-sink-mute " << sink_ << " 0";
    execute_command(cmd.str());
}