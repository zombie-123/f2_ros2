#!/bin/bash

sudo apt install ffmpeg git-lfs
git lfs install

cd models
git clone https://www.modelscope.cn/iic/SenseVoiceSmall.git
cd ..

python3 -m venv env
cp pip.conf env/
source env/bin/activate
pip install -r requirements.txt


# # 如果需要使用GPU，则需要安装支持GPU加速的torch、torchaudio，执行以下内容。参考文档：https://forums.developer.nvidia.com/t/pytorch-for-jetson/72048
# pip uninstall -y torch torchaudio
## 访问 https://nvidia.box.com/shared/static/zvultzsmd4iuheykxy17s4l2n91ylpl8.whl 下载文件
## 访问 https://nvidia.box.com/shared/static/9si945yrzesspmg9up4ys380lqxjylc3.whl 下载文件
## 访问 https://nvidia.box.com/shared/static/u0ziu01c0kyji4zz3gxam79181nebylf.whl 下载文件
# pip install --no-cache torch-2.3.0-cp310-cp310-linux_aarch64.whl torchaudio-2.3.0+952ea74-cp310-cp310-linux_aarch64.whl



