#include <cstdio>

#include <thread>
#include <atomic>
#include <string>

#include <iostream>
#include <cstring>

#include "application.h"

int main(int argc, char ** argv)
{
    const char* new_home = "/home/wheeltec/f1_ros2/flexion_ai_assistant/install/ai_assistant/share/ai_assistant";
    if (setenv("AI_ASSISTANT_SOURCE_DIR", new_home, 0) == 0) {
        std::cout << "AI_ASSISTANT_SOURCE_DIR set successfully: " << std::getenv("AI_ASSISTANT_SOURCE_DIR") << std::endl;
    } else {
        std::cerr << "Failed to set AI_ASSISTANT_SOURCE_DIR" << std::endl;
    }

    auto& app = Application::GetInstance();
    app.Initialize();
    app.Run();
    return 0;
}
