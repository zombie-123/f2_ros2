### 开机启动语音助手服务, 使用用户级别的systemd, 因为启动语音相关功能，其需要用到PulseAudio服务, 而此服务通常在用户会话中运行，而不是系统级别

# 增加执行权限
sudo chmod +x /home/wheeltec/f2_ros2/flexion_ai_assistant_server/run.sh

# 创建systemd service文件
vim /home/wheeltec/.config/systemd/user/ai_assistant_server.service

```
[Unit]
Description=ai assistant server
After=pulseaudio.service
Wants=pulseaudio.service
Requisite=pulseaudio.service

[Service]
Type=exec
#WorkingDirectory=/home/wheeltec/f2_ros2/flexion_ai_assistant_server
ExecStart=/home/wheeltec/f2_ros2/flexion_ai_assistant_server/run.sh
TimeoutStartSec=120
TimeoutStopSec=30
StandardOutput=journal
StandardError=journal
#Restart=on-failure
#RestartSec=5

[Install]
WantedBy=default.target
```

# 重载systemd服务
systemctl --user daemon-reload

# 开机启动LLM
systemctl --user enable ai_assistant_server.service

<!-- # 启用用户服务在登录后自动启动
sudo loginctl enable-linger jetson -->


# 查看服务日志
journalctl -u ai_assistant_server.service -f

<!-- # 查看最近的日志
journalctl -u ai_assistant_server.service --since "10 minutes ago" -->