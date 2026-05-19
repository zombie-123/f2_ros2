#!/bin/bash

# 注：此为刷机脚本

# 刷机参考：
# https://docs.nvidia.cn/jetson/archives/r36.4.4/DeveloperGuide/SD/Kernel/KernelCustomization.html
# https://zhuanlan.zhihu.com/p/1932426102980183751


# 解压文件系统
# cd /home/gx/test/Linux_for_Tegra
# sudo tar -xjpf /home/gx/test/Tegra_Linux_Sample-Root-Filesystem_R36.4.4_aarch64.tbz2 -C rootfs/
# cd /home/gx/test/Linux_for_Tegra/
# sudo ./tools/l4t_flash_prerequisites.sh
# sudo ./apply_binaries.sh



# 构建内核
# 内核编译默认使用的配置文件为Linux_for_Tegra/source/kernel/kernel-jammy-src/arch/arm64/configs/defconfig
echo "构建内核"
cd /home/gx/test/Linux_for_Tegra/source

export CROSS_COMPILE=/home/gx/l4t-gcc/aarch64--glibc--stable-2022.08-1/bin/aarch64-buildroot-linux-gnu-
make -C kernel


# 安装内核与树内模块
echo "安装内核与树内模块"
export INSTALL_MOD_PATH=/home/gx/test/Linux_for_Tegra/rootfs/
sudo -E make install -C kernel
cp kernel/kernel-jammy-src/arch/arm64/boot/Image /home/gx/test/Linux_for_Tegra/kernel/Image


# 构建NVIDIA外部树模块
echo "构建NVIDIA外部树模块"
cd /home/gx/test/Linux_for_Tegra/source
export IGNORE_PREEMPT_RT_PRESENCE=1
export CROSS_COMPILE=/home/gx/l4t-gcc/aarch64--glibc--stable-2022.08-1/bin/aarch64-buildroot-linux-gnu-
export KERNEL_HEADERS=$PWD/kernel/kernel-jammy-src
make modules


# 安装文件系统
echo "安装文件系统"
export INSTALL_MOD_PATH=/home/gx/test/Linux_for_Tegra/rootfs/
sudo -E make modules_install

cd /home/gx/test/Linux_for_Tegra
sudo ./tools/l4t_update_initrd.sh


# 构建设备树
echo "构建设备树"
cd /home/gx/test/Linux_for_Tegra/source

export CROSS_COMPILE=/home/gx/l4t-gcc/aarch64--glibc--stable-2022.08-1/bin/aarch64-buildroot-linux-gnu-
export KERNEL_HEADERS=$PWD/kernel/kernel-jammy-src
make dtbs


# 安装设备树
echo "安装设备树"
cp kernel-devicetree/generic-dts/dtbs/* /home/gx/test/Linux_for_Tegra/kernel/dtb/



# 刷机
echo "刷机"
cd /home/gx/test/Linux_for_Tegra
sudo ./nvsdkmanager_flash.sh --storage nvme0n1p1
