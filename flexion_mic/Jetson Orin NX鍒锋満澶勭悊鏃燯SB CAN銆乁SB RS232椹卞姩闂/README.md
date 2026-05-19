1、增加编译模块，在Linux_for_Tegra/source/kernel/kernel-jammy-src/arch/arm64/configs/defconfig中增加defconfig_append文件中的内容

2、短接烧录管脚，连接上电并连接电脑

3、执行flash.sh编译并刷机

4、下载peak-linux-driver-8.15.2.tar.gz

5、解压peak-linux-driver-8.15.2.tar

6、cd peak-linux-driver-8.15.2

7、安装依赖：
```
# 查看gcc版本
gcc -v

sudo apt install gcc-12
sudo apt install nvidia-l4t-kernel nvidia-l4t-kernel-headers
```

8、编译&安装
```
# 先卸载内核peak_usb驱动,防止冲突
sudo modprobe -r peak_usb


sudo rmmod pcan
make clean
make NET=NETDEV_SUPPORT
sudo make install

# Load the new SocketCAN module
sudo modprobe pcan

# Verify SocketCAN is active
cat /proc/pcan
```