# NPU Gazebo 视觉资源

本目录保存课程仿真使用的精选第三方网格、材质、纹理、许可证，以及项目内确定性生成的轻量 OBJ。正常构建与 launch 仅使用本地 `model://npu_visual_assets/...` 资源，不访问 Gazebo Fuel。

## 资源清单

| 用途 | 模型或包 | 固定版本 | 许可证 | 来源 |
|---|---|---:|---|---|
| drone | Parrot Bebop 2 | 3 | CC0-1.0 | https://fuel.gazebosim.org/1.0/OpenRobotics/models/Parrot%20Bebop%202 |
| robot | nav2_minimal_tb3_sim | 1.0.1 | Apache-2.0 | https://index.ros.org/p/nav2_minimal_tb3_sim/ |
| environment | grasspatch | 1 | CC-BY-4.0 | https://fuel.gazebosim.org/1.0/hexarotor/models/grasspatch |
| environment | Oak tree | 7 | CC0-1.0 | https://fuel.gazebosim.org/1.0/OpenRobotics/models/Oak%20tree |
| environment | FoodCourtBenchShort | 2 | CC0-1.0 | https://fuel.gazebosim.org/1.0/OpenRobotics/models/FoodCourtBenchShort |
| environment | procedural OBJ | 1 | CC0-1.0 | https://github.com/npu-ius-lab/npurobocourse_sim_ros2 |
| drone | procedural OBJ | 1 | CC0-1.0 | https://github.com/npu-ius-lab/npurobocourse_sim_ros2 |

机器可读来源、文件清单、SHA-256 和修改说明见 `assets.json`。许可证位于 `licenses/`。

## 程序生成资源

- `environment/torus.obj`：64×16 分段，主半径 0.49 m、管径半径 0.07 m、2048 个三角形。
- `environment/torus_orange.png`：生成器写出的 1×1 橙色 RGBA 纹理。
- `drone/u_skid.obj`：前后共用的 U 形细管滑橇，管半径 0.005 m。
- `drone/u_skid_dark.png`：生成器写出的 1×1 深灰 RGBA 纹理，供动态和显示无人机滑橇共用。
- Gazebo 运行时使用与 OBJ 几何一致的 ASCII STL；OBJ 保留为确定性源文件。
- 生成器：`src/npu_sim_description/tools/generate_refinement_meshes.py`，版本 1，仅使用 Python 标准库。
- 生成器属于开发工具，不在正常构建或 launch 时执行。

## 资源预算

- 清单内文件总大小：**5253730 bytes**（5.010 MiB）。
- 预算上限：50 MiB。
- 同一 CC0 许可证由多个资源共享，预算仅计算一次。

## 导入边界

- 不导入 donor 的 Gazebo 插件、ROS 节点、控制配置、惯性或传感器。
- 不导入 bench 碰撞网格、未引用的 Metal/Rough 纹理或任何缩略图。
- 不保留对 Fuel、`package://`、用户缓存或绝对路径的运行时依赖。
- 后续模型改造只能在现有功能 SDF 的 `<visual>` 中引用这些资源，并需保持 `assets.json` 哈希同步。
