# Revo 2 运行依赖

部署脚本仅打包本目录中的桥接代码、client 下的手部控制模块以及 assets/office/deps/brain/revo2_system/urdf 下的左右手模型。目标环境需要已有的 rua-g1:lab 镜像和 ROS 2 Humble。提交仓库不会启动容器或接管串口。

run.sh 的 mock 模式隔离网络，不映射串口。test_mock.py 只用于该模式。read-only 和 control 模式依赖 Orin 上已安装的 aarch64 版 libbc_stark_sdk.so、对应设备的串口和权限，具体路径见 run.sh。deploy.ps1 会通过 SSH 向 G1 传输文件并启动容器，默认模式为 read-only。

本机另有 [BrainCo ROS 2 源码](https://github.com/BrainCoTech/brainco_hand_ros2/tree/168b5073cb714a2532948e1c39264c886f0489b4) 供对照。桥接部署脚本不读取该源码目录。仓库不包含该独立 Git 工作区、厂商动态库或容器镜像。
