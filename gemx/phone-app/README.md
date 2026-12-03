# Android USB Camera

包名 `local.gemx.camera`，不覆盖原 hbot 应用。预编译 APK 为本次安装版本，使用说明见仓库根 README。

## 构建

需要 JDK 与 Android SDK（默认 platform android-34、build-tools 34.0.0）。

```bash
export ANDROID_HOME=/path/to/android-sdk
python3 build.py
```

可用 ANDROID_BUILD_TOOLS、ANDROID_D8_JAR 覆盖工具路径；ANDROID_KEYSTORE 指定本地签名库，否则生成并使用 ~/.android/debug.keystore。签名库及构建中间产物不提交。不同签名无法直接覆盖已安装应用；卸载会清除应用本地录制，请先自行备份。

通过 `adb reverse tcp:7867 tcp:7867` 连接，手机服务地址为 http://127.0.0.1:7867。实时预览与采集/网络分离，结果根据源帧叠加。使用 TYPE_ROTATION_VECTOR，缺失时回退 GAME_ROTATION_VECTOR；传感器提供重力与相对朝向，不依赖额外运行时陀螺仪授权。高精度录像使用 Camera2，目标 30fps，原视频与姿态保存在应用私有目录，上传电脑后离线处理。
