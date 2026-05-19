
#ifndef AUDIO_FEDBACK_H
#define AUDIO_FEDBACK_H

#include <string>

class AudioFeedBack
{
private:
    /* data */
    static std::string _audio_dir;

    static std::string generate_path(std::string audio_name);
public:

    static void init(std::string _audio_dir);

    static void wakeup();
    static void voice_control();
    static void tracker();
    static void stop_nav();
    static void start_nav();
    static void sleep();
    static void ok();
    static void goto_point();
    static void goto_point_a();
    static void goto_point_b();
    static void goto_charge();
    static void find();
    static void audio_up();
    static void audio_down();
    static void body_up();
    static void body_down();
};
#endif // AUDIO_FEDBACK_H