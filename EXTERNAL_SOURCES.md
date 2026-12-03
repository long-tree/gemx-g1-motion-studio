# 外部项目与资产来源

本仓库是集成和适配代码，不宣称下列算法、模型或资产为原创。依赖本身的许可证、模型使用条款继续有效；复制资产的许可证见 licenses/，子模块许可证见其目录。Git 子模块固定版本，兼容修改单独保存在 patches/。

| 项目 | 地址 / 固定版本 | 用途 |
| --- | --- | --- |
| GEM-X | https://github.com/NVlabs/GEM-X · `4aef1452e5df171deff4f293c08e643eb450981e` | 人体重建；子模块 |
| GEM-X weights | https://huggingface.co/nvidia/GEM-X | Body/Motion/ViTPose 权重，不提交 |
| SOMA-X | https://github.com/NVlabs/SOMA-X | 人体模型运行时 py-soma-x 0.3.3 |
| SOMA assets | https://huggingface.co/nvidia/SOMA-X/tree/v0.3.3 | 人体几何及 corrective 权重，不提交 |
| HoloMotion / HoloRetarget | https://github.com/HorizonRobotics/HoloMotion · `cf2018a282249a04df1db4fa639760884f97b41b` | GPU 重定向；子模块 |
| Newton | https://github.com/newton-physics/newton | GPU IK / 物理基础设施 |
| Warp | https://github.com/NVIDIA/warp | CUDA kernel / graph |
| MuJoCo | https://github.com/google-deepmind/mujoco | 模型解析及 Sonic 动力学仿真 |
| Mink | https://github.com/kevinzakka/mink | 位置 IK |
| DAQP | https://github.com/darnstrom/daqp | QP 求解 |
| Unitree ROS | https://github.com/unitreerobotics/unitree_ros · `1b93f7691c3576d6274d20c9b1b04b94c7792bf3` | G1 STL 资产来源；只保留使用的网格 |
| GMR | https://github.com/YanjieZe/GMR · `25f56db79ac411258b377b6d4ccba0c8ff3372ac` | 重定向目标映射来源；非当前 IK 引擎依赖 |
| SuperMimic-Reproduced | https://github.com/CuboiLeo/SuperMimic-Reproduced · 原训练环境记录 `ba6105349069bf040f1fdad60873d13138d505a2` | Sonic 训练方案来源 |
| GENMO | https://github.com/NVlabs/GENMO | 既有本地网页资源参考 |
| Three.js | https://github.com/mrdoob/three/tree/r170 | 网页渲染；vendor 保存 r170 module 和 OrbitControls |
| ONNX Runtime | https://github.com/microsoft/onnxruntime | GPU 检测及 Sonic 策略推理 |
| YOLOX HumanArt | https://download.openmmlab.com/mmpose/v1/projects/rtmposev1/onnx_sdk/yolox_x_8xb8-300e_humanart-a39d44ed.zip | 检测器 end2end.onnx，不提交 |

依赖软件版本另见 requirements.txt。HoloMotion 上游其他可选子模块的完整地址见 dependencies/HoloMotion/.gitmodules，本集成不要求递归下载它们。

## 本地来源与本次适配

Android 相机传输与叠加流程参考用户原 hbot 的 `temp/phone-camera` 应用，原应用保持独立；没有确认其公开上游地址，因此不编造仓库链接。这里保存本次 GEM-X 应用完整 Java 源码、Manifest、独立构建脚本与实际安装 APK。

Sonic 58398 是用户现有 SuperMimic 训练产物。保存了部署配置、元信息和预期权重哈希，不含 student.onnx，也没有声称存在可公开下载的同版本权重。训练工程整体不在本次实时集成仓库中。

G1 REV XML、目标映射来自现有 class_presentation 工程；复制运行所需模型、网格及配置，修改网格路径为相对路径。网页 vendor 来自既有 genmo/web/vendor。原项目未迁移或删除。

补丁：gemx-onnx-thread-options.patch 增加可选 ONNX 线程配置；holoretarget-23dof.patch 增加可选机器人 XML、目标映射和 DoF 参数。根目录 gemx/ 保存自定义应用入口，上游完整实现保留在子模块，安装脚本应用补丁。
