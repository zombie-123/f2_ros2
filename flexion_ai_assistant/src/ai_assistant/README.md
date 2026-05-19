# ai_assistant_client


# win10配置
#### wsl2中访问音频设备
#### C:\Users\yqdl01\.pulse\default.pa中增加
```
load-module module-native-protocol-tcp auth-ip-acl=127.0.0.1;172.27.0.0/12;172.18.0.0/12
load-module module-esound-protocol-tcp auth-ip-acl=127.0.0.1;172.27.0.0/12;172.18.0.0/12
load-module module-waveout sink_name=output source_name=input

其中172.27.0.0/12;172.18.0.0/12为wsl2所在网段
```
#### windows中下载https://www.freedesktop.org/wiki/Software/PulseAudio/Ports/Windows/Support/并解压运行pulseaudio.exe


# wsl2中配置
#### 下载安装pulseaudio
```
sudo apt update
sudo apt install pulseaudio
```

#### 修改/etc/resolv.conf中的nameserver，在win10中通过ipconfig查看，以太网适配器 vEthernet (WSL (Hyper-V firewall))，并配置为nameserver的值
```
nameserver 172.27.144.1
```

#### .bashrc增加
```
export PULSE_SERVER=tcp:$(grep nameserver /etc/resolv.conf | awk '{print $2}')
```

#### 测试
```
# 播放测试
paplay /usr/share/sounds/alsa/Front_Center.wav

# 录音测试
parecord --channels=1 test.wav
```


# wav转为pcm
```
ffmpeg -i echo_echo.wav -f s16le -acodec pcm_s16le -ar 16000 -ac 1 echo_echo.pcm

```

# mp3转wav
```
ffmpeg -i nihaoxiaoyue.mp3 -ar 16000 -ac 1 nihaoxiaoyue.wav
```


# 参考https://github.com/seasalt-ai/snowboy进行唤醒词修改