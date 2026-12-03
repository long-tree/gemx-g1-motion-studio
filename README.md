# GEM-X G1 Motion Studio

手机采集 → GEM-X/SOMA 人体重建 → G1 23DoF 双重定向 → Sonic MuJoCo 仿真。电脑同一个页面显示四个角色，并完成动作回放、剪辑和动作库保存。

本仓库保存本次实现的 Android 源码及已安装 APK、实时与离线服务、网页、机器人模型、配置及依赖补丁。**不包含任何模型权重、人体资产、录制素材、动作库、签名私钥或账号凭据。** 外部项目及版本见 [EXTERNAL_SOURCES.md](EXTERNAL_SOURCES.md)。各上游文件遵循各自许可证，不统一改授权。

## 安装

需要 Linux、NVIDIA CUDA GPU/驱动、Git、uv、Python 3.12；手机安装需要 Android platform-tools 的 adb。依赖版本记录的是开发机器环境，未做全新机器安装验证。

```bash
git clone https://github.com/long-tree/gemx-g1-motion-studio.git
cd gemx-g1-motion-studio
python3 scripts/setup.py
```

安装脚本初始化两个直接依赖子模块、应用 patches 中的兼容补丁，并在 gemx/.venv 建立环境。无需递归下载 HoloMotion 的训练资产子模块。脚本不下载权重。

## 准备权重和人体资产

从仓库根目录执行，模型使用需遵守其发布条款：

```bash
cd gemx
.venv/bin/hf download nvidia/GEM-X body_s240000.ckpt body_config.json --local-dir weights
.venv/bin/hf download nvidia/SOMA-X SOMA_neutral.npz SOMA_template_rig.usda SOMA_procedural_transforms.json correctives_model.pt --revision v0.3.3 --local-dir assets/soma
curl -L 'https://download.openmmlab.com/mmpose/v1/projects/rtmposev1/onnx_sdk/yolox_x_8xb8-300e_humanart-a39d44ed.zip' -o /tmp/gemx-yolox.zip
unzip /tmp/gemx-yolox.zip -d /tmp/gemx-yolox
find /tmp/gemx-yolox -name end2end.onnx
# 将找到的 end2end.onnx 复制为 weights/yolox_humanart.onnx
cd ..
```

Sonic 使用本地训练的 **58398 / 23DoF**，请自行将匹配的 `student.onnx` 放到 `hri/supermimic_mj/deploy_robot/policy/`。预期 SHA256 和 750/560/23 输入输出记录在该目录 expected_weights.json；没有提供这个训练产物的公开下载地址。不能用任意同名 ONNX 替代。

保留的上游完整视频入口如需时序 Motion 模型，另参考 dependencies/GEM-X/docs/PRETRAINED_MODELS.md 下载 motion_native77、motion_stats_raw 和 vitpose；当前自定义实时入口使用逐帧 Body Pose。

## 启动与手机 USB 连接

```bash
bash scripts/run.sh
adb devices
adb install -r 'gemx/phone-app/GEM-X动作重建.apk'
adb reverse tcp:7867 tcp:7867
adb shell am start -n local.gemx.camera/.MainActivity
```

电脑打开 **http://127.0.0.1:7867**。手机填写 **http://127.0.0.1:7867**，点击开始实时重建。这里通过 adb reverse 走 USB，不需要电脑 Wi-Fi IP。重连 USB 后可能需要重新执行 reverse。主服务使用 7867，Sonic 仿真使用本机 7868；端口被占用时先确认已有服务。

APK 是本次手机安装版本的原始副本。重编译见 [Android 说明](gemx/phone-app/README.md)，重新签名的 APK 可能无法覆盖旧签名安装。

## 使用

- 手机采集、传输及本地叠加独立进行；叠加按对应帧匹配。融合姿态传感器提供重力方向校正，可重置朝向，并保留下半身不动模式。
- 电脑依次显示 SOMA 人体、HoloRetarget GPU、Mink/DAQP 位置 IK 和 Sonic 物理仿真。人体不是 SMPL 参数模型，输入适配到 SMPL-X 关节目标后用于机器人重定向。
- 网页可调显示滤波，选择 Sonic 跟踪源，重置仿真。水平 XY 始终原地锚定；固定高度选项仅控制 Z。Sonic 消费含根高度的参考，但实际起跳取决于策略和动力学，不能保证跟随每个跳跃参考。
- 手机高精度录制使用 Camera2 原视频，目标 **1080p / 30fps**，实际配置以设备能力为准。停止后上传视频与姿态记录，电脑后台离线重建，不要求实时处理。
- 同一四角色页面选择素材、播放、逐帧移动、设置起止点并保存动作库；剪辑对象包含动作参数及场景数据，不只是视频。旧录制若缺少 Sonic 状态无法恢复其真实仿真轨迹。

原始素材在 `outputs/gemx/recordings/`，统一动作库在 `outputs/gemx/motion_library/`。保存内容包括 motion.npz、metadata.json 和预览视频；qpos 为根位置 3 + 根四元数 wxyz 4 + 23 关节。时间戳可能不均匀，训练前应按目标频率重采样。上述目录均被 Git 排除。

## 实现和边界

HoloRetarget 复用 Newton/Warp GPU 求解器，适配 SOMA 与 G1 23DoF；另一套位置 IK 使用 Mink/DAQP，用于同场对比。Sonic 是 SuperMimic 训练策略的本地 MuJoCo 推理，本入口不向真实机器人发送命令。

手机原始融合姿态与图像的硬件时间偏差尚未标定；重力校正不估计手机平移；检测连续性不等同于身份识别。遮挡、换人及模型误判仍可能造成重建跳变。高精度模式提高离线计算预算，并不保证动作真值精度。

`gemx/phone_server.py`、`phone_viewer.html`、`run_camera.sh` 等保留早期入口，仅供追溯；当前入口为 realtime_server.py 和 scripts/run.sh。按用户要求本次打包未运行手机/GPU 功能测试，仅执行静态检查。
