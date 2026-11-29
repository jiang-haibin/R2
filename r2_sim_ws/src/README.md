# r2_sim_ws/src — 仿真插件源码放置说明

为避免将第三方仓库内 25 MB 的激光扫描图案表 `mid360-real-centr.csv` 直接塞入主仓库，本目录通过固定提交拉取 `livox_mid360_gz_sim` 插件。

## 拉取已验证的固定版本并编译

> **前置条件**：已安装 Gazebo Fortress（`libignition-gazebo6-dev` 等）并完成 `~/livox_ws` 编译。

```bash
mkdir -p ~/r2_sim_ws/src
git clone https://github.com/jongbob1918/livox_mid360_gz_sim_ros2.git ~/r2_sim_ws/src/livox_mid360_gz_sim
git -C ~/r2_sim_ws/src/livox_mid360_gz_sim checkout f098433a5d662041392d45dee75df1a6b05c74b9

# 使用隔离构建脚本编译插件
bash ~/r2_sim_ws/scripts/build_ros.sh --packages-select livox_mid360_gz_sim
```

编译完成后即可按 [`../README.md`](../README.md) 启动国赛 V3 场地仿真与 FAST-LIO2 建图验证。
