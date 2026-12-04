# SPEC: Gazebo 仿真场景与模型视觉美化

> Technical specification derived from: `tasks/prd-gazebo-visual-enhancement.md`
> Generated: 2026-12-02 | Target branch: `ros2` | Commit: `4df299f`

## 1. Summary

### 1.1 What This SPEC Covers

本 SPEC 定义如何在不改变现有仿真功能的前提下，美化 `course_world`、动态无人机、显示无人机和无人车。

实现采用“**保留功能 SDF，替换或增加视觉资源**”的方式：

- 保留无人机和无人车现有的 link、joint、collision、inertial、sensor 和 plugin。
- 从本机或 Fuel 模型中仅提取网格、材质和纹理。
- 将第三方资源精选复制到 `npu_sim_description`，正常构建和 launch 不访问网络。
- 通过功能结构指纹、真实 Gazebo 回归、视觉截图和实时率测量证明改动没有造成功能回归。

新增第三方资源总量不得超过 **50 MiB（52,428,800 字节）**。

### 1.2 PRD Reference

- Source: `tasks/prd-gazebo-visual-enhancement.md`
- User Stories covered: US-001 至 US-007
- Functional Requirements covered: FR-1 至 FR-32

### 1.3 Design Decisions Summary

| Decision | Choice | Rationale |
|---|---|---|
| 功能模型改造方式 | 保留现有功能 SDF，仅修改 `<visual>` | 避免 donor 模型携带的物理、插件和传感器改变课程行为 |
| 无人机视觉来源 | 首选 OpenRobotics `Parrot Bebop 2` v3，CC0 | 模型完整、体积小，可复用机体、机臂和旋翼网格 |
| 无人车视觉来源 | 本机 `nav2_minimal_tb3_sim` 1.0.1 的 Waffle 网格，Apache 2.0 | 已安装，包含底盘、轮胎和激光雷达网格，无需额外下载 |
| 草地视觉来源 | `hexarotor/grasspatch` v1，CC BY 4.0 | 约 1 MB，适合园区地面 |
| 环境装饰来源 | OpenRobotics `Oak tree` v7 与 `FoodCourtBenchShort` v2，均 CC0 | 轻量、风格协调、许可证清晰 |
| 第三方资源交付 | 精选资源随项目保存 | 全新构建和 launch 无需访问 Fuel |
| 资源引用 | 仅使用本地 `model://` URI | 避免运行时联网及绝对路径依赖 |
| 动态/显示无人机一致性 | 共用同一组机体网格与材质 | 避免两个模型外观漂移 |
| 环境装饰 | 教学区域外围，视觉模型不增加功能碰撞 | 保持现有导航空间和课程地图 |
| 功能回归证明 | 保护节点哈希 + 原有关键字段断言 | 同时防止显性和隐性功能参数变化 |
| 性能指标 | 预热 30 秒，测量 120 秒，RTF 比值 ≥ 0.95 | 与同机美化前基线直接比较 |
| 资源预算 | 新增资源 ≤ 50 MiB | 控制仓库体积、安装体积和渲染成本 |

---

## 2. Architecture

### 2.1 System Context

```text
本机 TurtleBot3 网格 ───────┐
Fuel Parrot Bebop 2 ────────┤
Fuel grasspatch/tree/bench ─┤
                            v
                一次性资源精选、固定版本、记录许可证
                            |
                            v
        src/npu_sim_description/models/npu_visual_assets/
                            |
             +--------------+---------------+
             |              |               |
             v              v               v
      course_world.sdf   drone SDF       robot SDF
      地面/墙体/装饰      视觉组件          视觉组件
             |              |               |
             +--------------+---------------+
                            |
                现有 GZ_SIM_RESOURCE_PATH
                            |
             +--------------+---------------+
             |                              |
             v                              v
       sim.launch.py                  sim_real.launch.py
       动态无人机 + 无人车             显示无人机
```

`npu_visual_assets` 是资源目录，不是需要生成的 Gazebo 实体。现有两个 launch 已经追加：

```text
<install>/share/npu_sim_description/models
```

到 `GZ_SIM_RESOURCE_PATH`，因此无需新增资源服务器、下载节点或环境变量。

### 2.2 Component Design

#### A. 共享视觉资源目录

`models/npu_visual_assets/` 负责保存：

- 无人机机体、机臂、旋翼网格；
- 无人车底盘、轮胎、激光雷达网格；
- 草地、树木和长椅网格及纹理；
- 资源清单 `assets.json`；
- 第三方许可证；
- 必要的来源与修改说明。

目录只允许静态资源，不放置：

- Gazebo 系统插件；
- ROS 节点；
- donor 模型的控制配置；
- donor 模型的碰撞和惯性参数；
- 远程下载 URI。

#### B. 课程世界视觉层

`course_world.sdf` 分为两类内容：

1. **保护内容**
   - 物理步长和物理引擎；
   - 系统插件；
   - 地面碰撞与摩擦；
   - arena 围墙碰撞及位姿；
   - 既有障碍物碰撞及位姿；
   - ring include 的名称与位姿。

2. **可修改视觉内容**
   - `<scene>` 中背景和环境光；
   - 既有太阳灯的视觉参数，但不新增动态灯；
   - 地面、围墙和障碍物的 `<visual>`；
   - Gazebo GUI 观察相机；
   - 外围静态装饰。

#### C. 动态无人机视觉层

保留 `models/drone/model.sdf.template` 的整体功能结构：

- `base_link` 添加机体和机臂视觉；
- 四个既有 `rotor_*` link 添加旋翼视觉；
- 既有 `leg_front`、`leg_rear` 保留功能位置，可替换视觉；
- 不添加新的功能 link 或 joint；
- 不复制 donor 的 IMU、相机、电机插件或里程计插件；
- forward 渲染结果继续写入 `models/drone/model.sdf`。

#### D. 显示无人机视觉层

`drone_display/model.sdf` 继续使用：

- `<static>true</static>`；
- 单一显示模型；
- 无传感器、无插件、无物理控制。

其视觉引用与动态无人机相同的共享网格，但旋翼可作为静态视觉放在单一 `base_link` 中。

#### E. 无人车视觉层

保留现有功能 link 和关节：

- `base_link`：Waffle 底盘视觉；
- `left_wheel_link` / `right_wheel_link`：轮胎视觉；
- `lidar_link`：LDS 激光雷达外壳视觉；
- 脚轮保留原有简洁视觉或统一材质；
- marker include、焊接 joint 和纹理完全不变。

所有视觉缩放以现有碰撞包络为约束，不使用 donor 的轮距、轮半径或传感器位置。

### 2.3 Module Interactions

#### 联合仿真

1. `sim.launch.py` 加载 `course_world.sdf`。
2. 世界通过本地 `model://npu_visual_assets/...` 解析装饰资源。
3. launch 渲染指定相机预设的无人机 SDF。
4. Gazebo 创建 `npu_robot` 和 `npu_drone`。
5. 原适配器、桥接、控制和传感器数据流保持不变。

#### 虚实结合显示

1. `sim_real.launch.py` 加载同一世界。
2. Gazebo 创建 `npu_drone_display`。
3. `external_pose_display_adapter` 继续通过 `/blocking` 位姿服务移动显示实体。
4. 共享网格只影响显示效果，不影响超时、诊断或位姿语义。

#### 构建和安装

现有 CMake 已递归安装 `models`，新增资源随该目录自动安装。实施时需要通过测试证明 install 空间内所有 URI 均可解析，而不是只验证源码树。

### 2.4 File Structure

```text
src/npu_sim_description/
├── models/
│   ├── npu_visual_assets/                  [NEW]
│   │   ├── assets.json                     [NEW: 机器可读来源、版本、许可证和哈希]
│   │   ├── README.md                       [NEW: 人工可读资源说明]
│   │   ├── licenses/                       [NEW: 第三方许可证]
│   │   ├── drone/                          [NEW: 精选机体/旋翼资源]
│   │   ├── robot/                          [NEW: 精选底盘/轮胎/LDS 资源]
│   │   └── environment/                    [NEW: 草地/树木/长椅资源]
│   ├── drone/
│   │   ├── model.sdf.template              [MODIFY: 仅视觉组件]
│   │   └── model.sdf                       [REGENERATE: forward 预设]
│   ├── drone_display/
│   │   └── model.sdf                       [MODIFY: 共用无人机视觉资源]
│   ├── robot/
│   │   └── model.sdf                       [MODIFY: 仅视觉组件]
│   └── marker/                             [UNCHANGED]
├── worlds/
│   └── course_world.sdf                    [MODIFY: 材质、GUI 视角和外围装饰]
├── test/
│   ├── data/
│   │   └── functional_baseline.json        [NEW: 保护节点指纹]
│   ├── test_visual_assets.py               [NEW: 资源、许可证、大小和 URI 检查]
│   ├── test_functional_contract.py         [NEW: 非视觉功能结构回归]
│   ├── test_sdf_assets.py                  [MODIFY: 新资源结构断言]
│   ├── test_gz_spawn.py                    [MODIFY: 复制共享资源并覆盖显示模型]
│   └── test_camera_presets.py              [UNCHANGED]
└── CMakeLists.txt                          [MODIFY: 注册新增测试]

README.md                                     [MODIFY: 本地资源与许可证说明]
tasks/
├── prd-gazebo-visual-enhancement.md          [EXISTING]
├── gazebo-visual-enhancement-report.md       [NEW: 最终验收报告]
└── gazebo-visual-enhancement-logs/           [NEW: 基线、最终截图和性能证据]
```

不修改 `npu_tracker`、`npu_apriltag` 和 `npu_mobile_robot` 的运行代码、地图或 RViz 配置。

---

## 3. Data Model

### 3.1 Schema Changes

无数据库、ROS message、action 或配置服务变更。

新增两个 JSON 数据文件，仅用于资源追溯和测试。

### 3.2 `assets.json`

每个资源条目包含：

| Field | Type | Required | Meaning |
|---|---|---:|---|
| `id` | string | yes | 项目内唯一资源标识 |
| `purpose` | string | yes | `drone`、`robot` 或 `environment` |
| `source_type` | string | yes | `fuel` 或 `local_package` |
| `source_url` | string | yes | Fuel 页面或 ROS Index/上游页面 |
| `owner` | string | yes | Fuel owner 或包维护者 |
| `model_or_package` | string | yes | donor 模型或 ROS 包名称 |
| `version` | string | yes | Fuel 版本或本机包版本 |
| `license` | string | yes | SPDX 或 Fuel 许可证名称 |
| `license_file` | string | yes | 包内许可证相对路径 |
| `files` | array | yes | 实际复制到项目中的文件 |
| `sha256` | object | yes | 每个复制文件的 SHA-256 |
| `modifications` | array | yes | 裁减、缩放、节点拆分等修改；无修改时为空 |

测试要求：

- 每个 `files` 条目存在且位于 `npu_visual_assets` 内；
- 每个文件哈希匹配；
- 不允许 `..`、绝对路径或符号链接逃逸；
- 每个资源有许可证文件；
- 所有列入清单的新增资源总量不超过 50 MiB；
- 所有实际第三方网格和纹理均必须出现在清单中。

### 3.3 `functional_baseline.json`

| Field | Meaning |
|---|---|
| `source_commit` | 基线提交 `4df299f` |
| `drone_nonvisual_sha256` | forward 渲染后移除 `<visual>` 的规范化 SDF 哈希 |
| `robot_nonvisual_sha256` | 移除 `<visual>` 的规范化 SDF 哈希 |
| `world_protected_nodes` | 地面、arena、障碍物、ring、physics 和 plugin 的节点哈希 |
| `marker_files_sha256` | marker SDF、DAE 和 PNG 哈希 |
| `key_contracts` | 出生位姿、实体名、传感器参数和公开 frame 的可读快照 |

规范化时去除 XML 注释和无意义空白，但保留元素顺序、数值文本和属性。只有 `<visual>` 子树允许从无人机和无人车哈希输入中移除。

### 3.4 Evidence Records

性能结果使用 JSONL，每行至少包含：

| Field | Meaning |
|---|---|
| `phase` | `baseline` 或 `enhanced` |
| `wall_time` | 采样时间 |
| `sim_time` | Gazebo 仿真时间 |
| `real_time` | Gazebo 实际时间 |
| `interval_rtf` | 相邻样本的 `Δsim_time / Δreal_time` |
| `resources_bytes` | 新增资源总字节数 |
| `decorative_instances` | 装饰实例数量 |
| `light_count` | 世界中灯光数量 |

### 3.5 Migration Plan

无需运行时迁移。

若视觉改造验证失败：

1. 恢复对应模型的 `<visual>`；
2. 删除未使用的新增资源；
3. 保留基线文件和失败证据；
4. 不改变功能 SDF 来回避视觉问题。

---

## 4. API Design

### 4.1 Endpoints

不新增 HTTP、ROS topic、service、action 或 Gazebo transport API。

以下公开接口保持不变：

| Interface | Contract |
|---|---|
| `/npu/drone/cmd_vel` | 名称、消息类型、机体系语义不变 |
| `/npu/drone/pose` | `world` 坐标系不变 |
| `/npu/drone/camera/image_raw` | 640×480、30 Hz 配置不变 |
| `/npu/drone/camera/camera_info` | 与图像参数一致 |
| `/npu/robot/cmd_vel` | 继续经 `robot_adapter` 进入 Gazebo |
| `/npu/robot/odom` | frame 与发布频率配置不变 |
| `/npu/robot/scan` | 360 samples、10 Hz、8 m 上限不变 |
| `/npu/marker/pose` | 检测时间戳和 `world` 坐标系不变 |
| `/npu/external/drone_pose` | 显示模型位姿输入不变 |
| `world -> npu_robot/odom -> npu_robot/base_link` | TF 链不变 |

### 4.2 Resource URI Contract

所有新增资源使用：

```text
model://npu_visual_assets/<category>/<file>
```

禁止：

- `https://fuel.gazebosim.org/...` 形式的运行时 URI；
- `/home/ros/...` 等绝对路径；
- `package://nav2_minimal_tb3_sim/...` 形式的运行时外部包依赖；
- 指向 `/tmp` 或用户缓存的引用。

### 4.3 Error Responses

| Condition | Required behavior |
|---|---|
| 本地网格或纹理缺失 | 资源测试失败，Gazebo 启动不得判定通过 |
| SDF 含远程 URI | 静态资源测试失败 |
| 资源哈希不匹配 | 资源测试失败，禁止静默使用变化后的文件 |
| 保护节点哈希不匹配 | 功能契约测试失败 |
| 视觉模型遮挡传感器 | 对应传感器或工作流验收失败 |
| 显示模型资源缺失 | `sim_real` 验收失败，不退回其他实体代替 |

### 4.4 Breaking Changes

无允许的 breaking changes。

launch 文件名、参数名、实体名、公开话题和坐标系均保持兼容。

---

## 5. Business Logic

### 5.1 资源精选与导入

按以下顺序执行：

1. 记录本机 TurtleBot3 包版本、网格路径和 Apache 2.0 许可证。
2. 下载指定版本的 Fuel 模型，不使用未固定版本的 `tip` 作为最终来源。
3. 检查下载文件与许可证。
4. 仅复制实际需要的网格、材质和纹理。
5. 对 Parrot Bebop 2 分离机体与旋翼视觉节点。
6. 移除 donor 中不需要的传感器、插件、碰撞和动画引用。
7. 将资源转换为项目内相对路径。
8. 计算每个复制文件的 SHA-256。
9. 写入 `assets.json` 和许可证说明。
10. 运行资源总量和本地 URI 检查。

首选资源：

| Purpose | Source | Version | License |
|---|---|---:|---|
| 无人机 | OpenRobotics `Parrot Bebop 2` | 3 | CC0-1.0 |
| 无人车 | `nav2_minimal_tb3_sim` | 1.0.1 | Apache-2.0 |
| 草地 | `hexarotor/grasspatch` | 1 | CC-BY-4.0 |
| 树木 | OpenRobotics `Oak tree` | 7 | CC0-1.0 |
| 长椅 | OpenRobotics `FoodCourtBenchShort` | 2 | CC0-1.0 |

若首选无人机网格无法在不遮挡相机的情况下拆分或缩放，应在实施阶段更换为满足相同许可证、体积和功能约束的轻量四旋翼 donor，并完整更新清单；不得通过移动相机解决问题。

### 5.2 场景视觉生成

1. 保留地面碰撞平面和摩擦。
2. 使用 grasspatch 视觉或材质形成园区草地。
3. 教学区域内部使用低饱和、可清晰衬托机器人的地面视觉。
4. 地面视觉之间至少保留 1 mm 高度间隔，避免 Z-fighting。
5. 保留 arena 四面墙的碰撞，视觉改为协调的浅色围墙材质。
6. 保留三个圆柱障碍物碰撞，视觉使用统一、克制的障碍物材质。
7. ring 的位置、尺寸和碰撞不变，仅允许调整材质。
8. 树木最多放置 4 株，长椅最多放置 2 张。
9. 树木和长椅位于 arena 外围，不增加教学区域内的功能碰撞。
10. 装饰不得遮挡出生点、ring 或默认观察视角中的主要教学对象。
11. 保留唯一方向光，不新增点光源、聚光灯或闪烁特效。
12. 默认 GUI 相机调整至可看到 arena、两个出生点和外围装饰的斜俯视图。

### 5.3 无人机视觉映射

1. 将 donor 坐标统一为项目约定：机体前向为 `+X`，上向为 `+Z`。
2. 机体视觉中心对齐 `base_link`。
3. 机体和机臂不得超出既有旋翼布局形成的合理包络。
4. 旋翼视觉中心分别对齐既有四个 `rotor_*` link。
5. 单个旋翼视觉半径不得超过现有 0.14 m 碰撞半径。
6. 旋翼旋转轴继续为各 joint 的 `+Z`。
7. 使用机头颜色或小尺寸方向标识增强前向辨识度。
8. 保留相机安装点 `(0.16, 0, -0.25)`。
9. 保留 forward 下倾 15° 和 down 下倾 90°。
10. 检查机体、起落架和旋翼在所有预设下均不进入相机近裁剪区域。
11. 显示无人机复用同一机体视觉，不复制出第二份不一致的资源。
12. 从模板重新生成默认 forward `model.sdf`。

### 5.4 无人车视觉映射

1. 底盘网格采用统一缩放，优先适配现有 `0.14 × 0.10 × 0.05 m` 机体包络。
2. 视觉不得为了适配 donor 而改变 base collision。
3. 轮胎网格分别缩放至既有半径 0.0215 m 和宽度 0.008 m。
4. 轮胎视觉跟随原有左右 wheel link，不添加新的驱动关节。
5. LDS 外壳适配既有激光雷达视觉包络。
6. 激光传感器原点不得因外壳位置发生偏移。
7. 外壳不得覆盖激光扫描平面。
8. 保留向上 AprilTag 的完整可见面积。
9. 机头方向通过底盘原始朝向或轻量方向标识保持可辨认。
10. 视觉不得明显超出碰撞包络而造成“看似碰撞但未碰撞”的误导。

### 5.5 功能指纹校验

对无人机和无人车：

1. 解析修改后的 SDF。
2. 无人机先按 forward 预设渲染模板。
3. 移除所有 `<visual>` 子树。
4. 规范化剩余 XML。
5. 计算 SHA-256。
6. 与 `functional_baseline.json` 比较。

对世界：

- 分别比较受保护模型和节点，不对整个世界做单一哈希；
- 允许新增装饰模型；
- 不允许修改已有保护节点；
- 新增装饰必须无功能碰撞，或位于教学区域外且经回归证明不影响功能。

任何保护哈希变化都视为实现错误，不在本任务中更新基线来使其通过。

### 5.6 性能测量

使用默认联合仿真：

```bash
ros2 launch npu_sim_bringup sim.launch.py \
  headless:=true camera_preset:=forward
```

测量规则：

1. 使用同一机器、相同 Gazebo/ROS 版本和相同启动参数。
2. 不启动任务、导航、RViz 或其他额外负载。
3. 启动后预热 30 秒。
4. 从 `/world/course_world/stats` 采集 `sim_time` 和 `real_time`。
5. 连续测量 120 秒。
6. 以总时间增量计算窗口 RTF：

```text
window_rtf = (sim_time_end - sim_time_start)
             / (real_time_end - real_time_start)
```

7. 美化前后使用完全相同的计算方法。
8. 要求：

```text
rtf_ratio = enhanced_window_rtf / baseline_window_rtf
rtf_ratio >= 0.95
```

9. 基线 RTF 必须大于零且样本覆盖完整测量窗口，否则测量无效。
10. 测量结束后关闭所拥有的全部进程，再运行另一阶段。

### 5.7 State Machine

不新增或修改状态机。

`publish_follow_goal` 的 `IDLE/SENDING/ACTIVE/CANCELING`、任务状态机和显示超时逻辑均不在本任务修改范围内。

### 5.8 Edge Cases

| Edge Case | Handling |
|---|---|
| donor 使用毫米或不同坐标轴 | 在视觉引用或导入副本中修正缩放和旋转，不修改功能 link |
| donor 网格包含完整传感器 | 删除不需要的 donor 传感器节点，仅保留外观 |
| 草地与原地面共面 | 替换原视觉或设置微小高度间隔，禁止叠加共面平面 |
| 树木纹理含透明通道 | 检查 Ogre2 渲染，异常时关闭透明阴影或替换纹理 |
| 新机体遮挡 down 相机 | 裁减或调整视觉，不移动相机 |
| 无人车外壳导致自扫描 | 缩小或移除外壳遮挡部分，不放宽激光最小量程 |
| 装饰改变 AMCL 可通行区域 | 移出教学区域或删除装饰 |
| Fuel 暂时不可用 | 实施导入阶段重试；已交付项目运行不访问 Fuel |
| 资源超过 50 MiB | 删除非必要资源或更换轻量 donor |
| RTF 比值低于 0.95 | 依次减少装饰实例、阴影和网格开销后重新测量 |
| GUI 黑屏或截图无效 | 视觉项标记 BLOCKED，不以 headless 通过代替视觉通过 |

---

## 6. Error Handling

### 6.1 Error Taxonomy

| Category | Detection | Required handling |
|---|---|---|
| 资源来源不完整 | manifest 字段缺失 | 阻止验收，补齐来源和许可证 |
| 资源完整性失败 | SHA-256 不匹配 | 恢复固定版本资源 |
| 资源路径错误 | URI 无法解析或日志出现 missing mesh | 修正安装和相对路径 |
| 非视觉功能变化 | 功能指纹或关键字段断言失败 | 回退对应功能改动 |
| 视觉比例错误 | GUI 或包络检查失败 | 修正视觉 scale/pose |
| 传感器遮挡 | 图像、scan 或标记检测失败 | 调整视觉，不调整传感器参数 |
| 性能回归 | RTF 比值低于 0.95 | 降低视觉开销并重新测量 |
| Gazebo 实体生成失败 | spawn 或实体查询失败 | 判定实现失败，保留日志 |
| GUI 证据不可用 | 黑屏、空截图、窗口创建失败 | 标记视觉验收阻塞 |

### 6.2 Retry Strategy

- Fuel 下载仅在一次性资源导入阶段允许重试，最多两次。
- 功能测试失败不得通过重复运行挑选成功样本。
- 性能测量因外部负载或重复世界污染而无效时，可在清理后重新测量，并保留无效记录。
- GUI 基础设施失败可在修复显示环境后重采，不能伪造或复用历史图像。

### 6.3 Failure Modes

- 运行时不自动联网下载缺失模型。
- 运行时不静默回退到 donor 的其他版本。
- 视觉失败不得通过修改碰撞、惯性、传感器或导航阈值解决。
- 性能不达标不得通过降低相机、激光或控制频率解决。
- 自动化测试通过但截图缺失时，视觉验收仍不得判定通过。

---

## 7. Security

### 7.1 Authentication & Authorization

无新增认证、用户权限或网络服务。

### 7.2 Input Validation

- 仅下载清单中明确指定的公开模型。
- 检查来源、版本、许可证和文件哈希。
- 不执行 donor 随附的脚本、launch 或安装程序。
- 不导入 donor 的 Gazebo 插件。
- manifest 路径必须限制在项目资源目录内。
- 不使用 `sudo` 修改系统模型目录。

### 7.3 Data Protection

- 不上传项目截图、日志或本机路径到外部服务。
- 验收日志使用独立 domain 和 partition。
- 截图不得包含凭据、终端令牌或无关私人窗口。
- 第三方资源许可证随资源一起保存。

---

## 8. Performance

### 8.1 Expected Load

现有功能负载保持不变：

- 物理步长：0.004 秒；
- 无人机相机：640×480、30 Hz；
- 无人车激光：360 samples、10 Hz；
- 无人机和无人车里程计：50 Hz 配置；
- 单一 Gazebo 世界；
- 单一方向光。

新增视觉预算：

| Item | Budget |
|---|---:|
| 全部新增第三方资源 | ≤ 50 MiB |
| 树木实例 | ≤ 4 |
| 长椅实例 | ≤ 2 |
| 新增动态灯 | 0 |
| 新增 ROS 节点 | 0 |
| 新增 Gazebo 功能插件 | 0 |
| 新增传感器 | 0 |

### 8.2 Optimization Strategy

- 动态与显示无人机共享网格。
- 多个装饰实例复用同一网格，不复制文件。
- 不为小型透明部件启用高成本阴影。
- 不导入 donor 的碰撞网格作为渲染资源。
- 不使用高分辨率 PBR 纹理套装。
- 性能不达标时按以下顺序优化：
  1. 减少树木和长椅实例；
  2. 关闭非关键装饰阴影；
  3. 替换高面数装饰；
  4. 精简无人机和无人车非关键视觉细节。
- 优化后仍须保留场景、无人机和无人车三类核心改进。

### 8.3 Database Considerations

无数据库访问。证据使用 JSON、JSONL、PNG 和 Markdown。

---

## 9. Testing Strategy

### 9.1 Unit and Static Tests

#### `test_visual_assets.py`

- 解析并验证 `assets.json`。
- 检查所有文件存在。
- 检查 SHA-256。
- 检查许可证文件。
- 检查路径不逃逸。
- 检查总量不超过 50 MiB。
- 扫描世界和模型 SDF，拒绝远程 URI、绝对路径和临时路径。
- 检查共享资源目录不包含插件或可执行脚本。

#### `test_functional_contract.py`

- 比较无人机非视觉 SDF 哈希。
- 比较无人车非视觉 SDF 哈希。
- 比较世界保护节点。
- 比较 marker 文件哈希。
- 断言世界名、实体名和出生位姿。
- 断言相机、激光、DiffDrive、旋翼和里程计关键参数。
- 断言 `drone_display` 仍为 static 且无传感器、插件。

#### 现有测试

保持并通过：

- `test_sdf_assets.py`
- `test_camera_presets.py`
- `test_gz_spawn.py`
- `test_sim_launch.py`
- `test_sim_real_launch.py`
- `test_detection_rendered.py`
- 其余 package 自动化测试

### 9.2 Integration Tests

| Test ID | Scenario | Required evidence |
|---|---|---|
| T-BASE-01 | 美化前联合仿真 | 全景、无人机、无人车截图 |
| T-BASE-02 | 美化前显示与相机 | 显示无人机、forward/down 图像 |
| T-ASSET-01 | 资源静态检查 | manifest、许可证、哈希、体积通过 |
| T-ASSET-02 | 干净构建 | install 空间包含全部资源 |
| T-ASSET-03 | 隔离 Fuel 缓存启动 | 两个 launch 均不下载资源 |
| T-SDF-01 | 非视觉契约 | 所有保护哈希和字段通过 |
| T-SCENE-01 | 联合仿真启动 | 原实体和 ring 存在 |
| T-SCENE-02 | 固定位姿激光对比 | 无教学区域内新增障碍返回 |
| T-DRONE-01 | forward/down 启动 | 相机图像和 CameraInfo 正常 |
| T-DRONE-02 | 虚实结合显示 | 位姿移动、超时停止和诊断通过 |
| T-ROBOT-01 | 速度输入与里程计 | 命令路径和 TF 正常 |
| T-ROBOT-02 | down 相机检测 | ID 8 和 `/npu/marker/pose` 正常 |
| T-PERF-01 | 120 秒 RTF 对比 | `rtf_ratio >= 0.95` |
| T-REG-01 | 完整构建测试 | 零失败、README 命令和 diff 检查通过 |
| T-REG-02 | 九条工作流 | 9/9 符合既有标准 |
| T-VIS-01 | GUI 视觉检查 | 所有要求截图有效且人工检查通过 |

### 9.3 Edge Case Tests

- 空 Fuel 缓存且源码资源存在时，两个 launch 正常启动。
- install 空间脱离源码树运行时，无网格缺失。
- forward/down 图像中无新增机体遮挡。
- 无人车静止时无新增近距离自扫描。
- 无人车经过既有通道时，无视觉装饰引起的新导航阻挡。
- down 相机中 AprilTag 完整可见。
- 显示无人机超时行为不受新视觉影响。
- 装饰纹理含透明通道时无全黑或大面积闪烁。
- 同一资源被多个实体引用时只保存一份文件。

### 9.4 Acceptance Criteria Mapping

| US / FR | Verification | Type |
|---|---|---|
| US-001；FR-2、FR-3、FR-4、FR-30 | T-BASE-01、T-BASE-02、T-ASSET-01、性能基线 | 基线与资源审计 |
| US-002；FR-1、FR-6、FR-7、FR-8、FR-11、FR-12、FR-13、FR-25、FR-28、FR-30 | T-SCENE-01、T-SCENE-02、T-VIS-01、T-SDF-01 | 场景结构、传感器与 GUI |
| US-003；FR-9、FR-10、FR-14、FR-16、FR-17、FR-18、FR-19、FR-20、FR-21、FR-25、FR-26、FR-27、FR-28、FR-30 | T-SDF-01、T-DRONE-01、T-DRONE-02、T-VIS-01 | 无人机契约、图像与 GUI |
| US-004；FR-9、FR-10、FR-15、FR-16、FR-17、FR-22、FR-23、FR-24、FR-25、FR-26、FR-27、FR-28、FR-30 | T-SDF-01、T-ROBOT-01、T-ROBOT-02、T-SCENE-02、T-VIS-01 | 无人车结构、激光、标记与 GUI |
| US-005；FR-2、FR-3、FR-4、FR-5、FR-27、FR-29、FR-31 | T-ASSET-01、T-ASSET-02、T-ASSET-03 | 资源、离线与安装 |
| US-006；FR-28、FR-30、FR-31 | T-PERF-01、T-REG-01 | 性能与开销约束 |
| US-007；FR-26、FR-27、FR-30、FR-31、FR-32 | T-REG-01、T-REG-02、T-VIS-01、最终报告 | 全功能与视觉验收 |

最终验证序列：

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
colcon test
colcon test-result --verbose
ros2 run npu_sim_tools validate_readme_commands README.md src
git diff --check
```

---

## 10. Implementation Plan

### 10.1 Phases

1. **基线与资源审计**
   - 保存美化前截图、功能指纹和 RTF。
   - 获取首选资源并验证许可证。
   - 建立 manifest 和资源测试。

2. **场景美化**
   - 完成草地、地面、围墙、障碍物和外围装饰。
   - 验证世界保护节点、激光和相机视野。

3. **无人机美化**
   - 映射动态机体与四个旋翼视觉。
   - 同步显示无人机。
   - 重新生成 forward SDF。
   - 验证两种相机和外部位姿显示。

4. **无人车美化**
   - 映射底盘、轮胎和 LDS 外壳。
   - 验证驱动、激光和 AprilTag。

5. **离线与安装验证**
   - 完成资源文档。
   - 验证干净构建、install 空间和隔离 Fuel 缓存启动。
   - 核对资源总量。

6. **性能验证与优化**
   - 测量增强版 RTF。
   - 必要时按既定顺序减少视觉开销。
   - 保存对比结果。

7. **完整回归与视觉验收**
   - 执行完整自动化验证。
   - 执行 README 九条工作流。
   - 保存 GUI 证据和最终报告。

### 10.2 Issue Mapping

| Issue | SPEC Sections | PRD | Priority | Depends On |
|---|---|---|---|---|
| #1 基线、资源导入与契约测试 | 2.2、3、5.1、5.5、9.1 | US-001 | high | — |
| #2 课程场景视觉美化 | 2.2、5.2、5.8 | US-002 | high | #1 |
| #3 动态与显示无人机美化 | 2.2、5.3、5.8 | US-003 | high | #1 |
| #4 无人车视觉美化 | 2.2、5.4、5.8 | US-004 | high | #1 |
| #5 离线资源与安装验证 | 3.2、4.2、5.1、7、9.2 | US-005 | high | #2、#3、#4 |
| #6 性能测量与优化 | 5.6、8、9.2 | US-006 | high | #5 |
| #7 九条工作流与视觉验收 | 9、10.3 | US-007 | high | #6 |

### 10.3 Incremental Delivery

- 每个阶段先通过对应 focused tests，再进入下一阶段。
- 场景、无人机和无人车可分别审查，不等待全部完成后一次性排错。
- 每阶段保存独立日志和截图，避免证据混用。
- 不新增运行时 feature flag；美化完成后作为默认视觉资源交付。
- 不通过保留两套世界或两套功能模型来规避兼容性问题。
- 不提交、推送或创建 PR，除非用户后续明确要求。

---

## 11. Open Questions & Risks

### 11.1 Unresolved Questions

无阻塞性问题。

若首选 donor 无法满足相机遮挡或网格拆分约束，按第 5.1 节的替换规则处理，不需要改变产品需求或公开接口。

### 11.2 Technical Risks

| Risk | Impact | Mitigation |
|---|---|---|
| donor 坐标轴或单位不同 | 模型方向、比例异常 | 测量包围盒，统一缩放和旋转，使用近景截图复核 |
| 机体网格无法分离旋翼 | 旋翼重复或运动视觉异常 | 编辑允许修改的 donor 副本，或更换轻量 donor |
| 新视觉影响 GPU 激光 | SLAM/AMCL 或导航回归 | 固定出生位姿对比 scan，并执行真实导航工作流 |
| 新机体遮挡相机 | AprilTag 或任务失败 | 同时检查 forward/down 原始图像 |
| 外围装饰改变可通行空间 | Nav2 路径变化 | 装饰放在 arena 外，保持既有碰撞和地图 |
| 纹理透明或路径不兼容 | 黑屏、缺纹理、闪烁 | 使用本地相对 URI，检查 Ogre2 实际渲染 |
| 资源体积膨胀 | 仓库和安装包过大 | 精选文件、共享资源、50 MiB 自动检查 |
| 视觉负载增加 | 实时率下降 | 120 秒同机测量，按顺序削减装饰和阴影 |
| Fuel 服务变化或不可用 | 实施期资源获取失败 | 固定版本与哈希，下载后随项目保存 |
| GUI 证据黑屏 | 无法证明视觉提升 | 使用有效主机截图，阻塞时不得宣称视觉通过 |

### 11.3 Assumptions

- 基线提交 `4df299f` 的非视觉结构代表当前需要保留的功能行为。
- 首选 Fuel 资源的版本和许可证在导入时仍可核验。
- 本机 TurtleBot3 网格的 Apache 2.0 许可证覆盖所复制网格。
- 当前 Gazebo Harmonic/Ogre2 能渲染所选 DAE 和纹理格式。
- 50 MiB 预算按 `npu_visual_assets` 中新增第三方文件的实际字节数计算。
- 最终验收环境能够提供有效 Gazebo GUI 或等效真实渲染图像。
- 性能测量期间可以独占一个 Gazebo 世界，避免其他仿真污染结果。
