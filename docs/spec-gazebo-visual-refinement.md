# SPEC: Gazebo 模型细节视觉优化

> Technical specification derived from: `tasks/prd-gazebo-visual-refinement.md`
> Generated: 2026-12-03 | Target branch: `ros2` | Commit: `4df299f` + 当前工作树

## 1. Summary

### 1.1 What This SPEC Covers

本 SPEC 定义三项视觉改造及其验收方法：

- 将无人机两个长方体起落架替换为前后两个 U 形细管滑橇。
- 将无人车 Waffle 车身改为蓝灰色、LDS 外壳和轮胎改为近黑色。
- 将分段盒体圆环视觉替换为连续 torus OBJ，同时保留全部原分段碰撞。

实现只修改视觉资源、SDF `<visual>`、Collada 材质、资源清单和测试，不改变公开 ROS/Gazebo 功能接口、控制逻辑、传感器参数、碰撞或惯性。

### 1.2 PRD Reference

- Source: `tasks/prd-gazebo-visual-refinement.md`
- User Stories covered: US-001 至 US-004
- Functional Requirements covered: FR-1 至 FR-24

### 1.3 Design Decisions Summary

| Decision | Choice | Rationale |
|---|---|---|
| Fuel 资源策略 | 先筛选，无法满足时程序生成 | 满足用户优先使用现有模型的要求，同时保证视觉目标 |
| Fuel 候选结论 | `Small Gate` 等门框不适用 | 候选为矩形结构，并非连续 torus |
| 圆环资源 | 程序生成 64×16 torus OBJ | 连续、轻量、尺寸精确、无运行时依赖 |
| 起落架轮廓 | 前后两个 U 形细管滑橇 | 对应现有 `leg_front`、`leg_rear`，结构简洁 |
| 起落架碰撞 | 原盒体碰撞完全保留 | 避免改变落地、接触和飞行行为 |
| 圆环碰撞 | 8 个原分段盒体完全保留 | 保持过环任务及接触几何不变 |
| 车体配色 | 修改本地 Waffle/LDS/轮胎 DAE 材质 | 避免 SDF 对 Collada 材质覆盖不一致 |
| 动态/显示模型 | 共用同一个 `u_skid.obj` | 避免外观不一致和资源重复 |
| 资源交付 | OBJ 随项目保存并登记哈希 | 支持干净构建和空缓存启动 |
| 性能基线 | 沿用原 baseline 和 30+125 秒方法 | 可直接比较本次视觉修改的开销 |

---

## 2. Architecture

### 2.1 System Context

```text
现有功能 SDF
├── drone/model.sdf.template
│   ├── 保留 link/joint/collision/inertial/plugins
│   └── 仅替换 leg_front/leg_rear 的 visual
├── drone_display/model.sdf
│   └── 使用同一个 u_skid.obj
├── robot/model.sdf
│   └── 保持结构，仅修改 DAE 材质
└── ring/model.sdf
    ├── 删除 8 个 segment visual
    ├── 保留 8 个 segment collision
    └── 新增连续 torus visual

程序生成资源
├── torus.obj       64×16，主半径 0.49 m，管径半径 0.07 m
└── u_skid.obj      前后共用，细管 U 形滑橇
```

### 2.2 Component Design

#### A. 轻量 OBJ 生成器

新增一个项目内工具，仅用于生成和维护资源：

- 使用 Python 标准库，不引入 NumPy、trimesh 或 Blender 依赖。
- 输出顶点、三角形和参数注释。
- 使用确定性算法，重复运行产生相同文件内容。
- 同步更新 `assets.json` 的文件哈希、总量、来源和修改说明。

生成器属于开发工具，不在 launch 或正常构建时执行。

#### B. 无人机视觉组件

`drone/model.sdf.template` 中：

- 保留 `leg_front`、`leg_rear` 的 link 名称、pose、inertial、collision 和 fixed joint。
- 将原长方体 `<visual>` 替换为 `u_skid.obj`。
- `model.sdf` 继续由 forward 预设重新生成。

`drone_display/model.sdf` 中：

- 使用相同 URI 和视觉位姿。
- 保持 static、无插件、无传感器和无碰撞的显示模型约定。

#### C. 无人车材质组件

修改项目内 DAE 副本，而不是依赖 SDF 材质覆盖：

- `waffle_base.dae`：蓝灰车身。
- `lds.dae`：近黑色雷达外壳。
- `tire.dae`：近黑色或深灰轮胎。

只修改材质 effect，不改变顶点、节点矩阵、网格、场景节点或视觉缩放。

#### D. 圆环视觉组件

`ring/model.sdf` 中：

- 删除 `segment_0` 至 `segment_7` 的 `<visual>`。
- 保留同名 `<collision>`，包括 pose、box size 和元素顺序。
- 新增唯一 `<visual name="continuous_torus">`。
- 继续使用橙色 SDF 材质。

### 2.3 Module Interactions

#### 联合仿真

1. `sim.launch.py` 加载同一课程世界。
2. 动态无人机从模板渲染并生成。
3. 无人车和 ring 使用本地 OBJ/DAE 资源。
4. 原 ROS bridge、adapter、控制器、传感器和任务节点不变。
5. forward/down 相机验证起落架是否进入有效视场。
6. 过环任务验证连续视觉与原碰撞的兼容性。

#### 虚实结合显示

1. `sim_real.launch.py` 加载同一世界。
2. 显示无人机使用同一个 `u_skid.obj`。
3. 外部位姿继续通过 blocking set_pose 服务驱动显示实体。

#### 资源安装与离线运行

1. OBJ 随 `models/` 目录安装。
2. SDF 仅通过 `model://npu_visual_assets/...` 引用。
3. 干净非 symlink install 负责提供全部资源。
4. 空 Fuel 缓存下，launch 不访问远程模型服务。

### 2.4 File Structure

```text
src/npu_sim_description/
├── models/
│   ├── drone/
│   │   ├── model.sdf.template              [MODIFY: U 形起落架视觉]
│   │   └── model.sdf                       [REGENERATE: forward]
│   ├── drone_display/
│   │   └── model.sdf                       [MODIFY: 共用 U 形起落架]
│   ├── robot/
│   │   └── model.sdf                       [UNCHANGED]
│   ├── ring/
│   │   └── model.sdf                       [MODIFY: 单一 torus visual]
│   └── npu_visual_assets/
│       ├── drone/
│       │   ├── u_skid.obj                  [NEW: 前后共用]
│       │   ├── waffle_base.dae             [MODIFY: 蓝灰材质]
│       │   ├── tire.dae                    [MODIFY: 近黑材质]
│       │   └── lds.dae                     [MODIFY: 近黑材质]
│       ├── environment/
│       │   └── torus.obj                   [NEW: 连续圆环]
│       ├── assets.json                     [MODIFY: 生成资源与哈希]
│       └── README.md                       [MODIFY: 生成方式和预算]
├── test/
│   ├── test_visual_refinement.py           [NEW: OBJ、材质和结构契约]
│   ├── test_functional_contract.py         [MODIFY: 加强圆环碰撞校验]
│   ├── test_sdf_assets.py                  [MODIFY: 新视觉引用]
│   └── test_gz_spawn.py                    [UNCHANGED]
├── CMakeLists.txt                          [MODIFY: 注册新测试]
└── tools/
    └── generate_refinement_meshes.py       [NEW: 确定性 OBJ 生成器]

tasks/
├── prd-gazebo-visual-refinement.md          [EXISTING]
└── gazebo-visual-refinement-logs/           [NEW: 验收证据]
```

---

## 3. Data Model

### 3.1 Schema Changes

无数据库、ROS message、action 或服务结构变化。

`assets.json` 的 `source_type` 增加允许值 `generated`，用于项目内程序生成资源。生成资源的 `source_url` 使用项目仓库 URL，不使用虚构 Fuel 地址。

### 3.2 Torus OBJ 参数

| Parameter | Value |
|---|---:|
| 主半径 `R` | 0.49 m |
| 管径半径 `r` | 0.07 m |
| 主分段 `major_segments` | 64 |
| 管分段 `minor_segments` | 16 |
| 三角形数 | 2048 |
| 内半径 `R-r` | 0.42 m |
| 外半径 `R+r` | 0.56 m |
| OBJ 所在平面 | XY，局部轴向 +Z |
| SDF visual pose | `0 0 1.0 1.5707963 0 0` |

SDF 的 roll=+90° 将局部 +Z 转为世界 -Y，使圆环位于 world XZ 平面，保持无人机沿 world Y 方向过环。

顶点参数化：

```text
u = 2π * i / major_segments
v = 2π * j / minor_segments

x = (R + r*cos(v)) * cos(u)
y = (R + r*cos(v)) * sin(u)
z = r*sin(v)
```

索引按 `i ∈ [0,63]`、`j ∈ [0,15]` 生成，并复用首尾索引形成闭合网格。

### 3.3 U 形滑橇 OBJ 参数

前后两个 link 共用同一网格。网格局部坐标与现有 link 对齐：

| Parameter | Value |
|---|---:|
| U 形半宽 | 0.02 m |
| 管半径 | 0.005 m |
| 顶部 z | -0.025 m |
| 底部圆弧起点 z | -0.28 m |
| 最低点 z | -0.30 m |
| 两条 U 导轨的 y 位置 | `y=-0.09`、`y=+0.09` |
| 底部横杆 | 从 `y=-0.09` 到 `y=+0.09` |
| 管圆分段 | 16 |
| 底部圆弧分段 | 12 |

每侧导轨由两段竖直细管和底部半圆组成，再由底部横杆连接。滑橇采用开放向上的 U 形，避免大面积板状结构。

前侧视觉最大 x 坐标不得超过 0.145 m，以给 x=0.16 m 的相机安装点保留横向间隙。

### 3.4 DAE 材质参数

| Resource | diffuse |
|---|---|
| Waffle 车身 | `0.16 0.24 0.30 1` |
| LDS 外壳 | `0.03 0.035 0.04 1` |
| 轮胎 | `0.04 0.045 0.05 1` |
| 前向标识 | 保留现有橙色 |
| AprilTag | 不变 |

不得修改 DAE 的：

- 顶点和索引；
- scene node；
- node matrix；
- geometry ID；
- mesh URI；
- scale/pose。

### 3.5 生成资源清单

新增两个 manifest 条目：

| Field | Torus | U-skid |
|---|---|---|
| `id` | `npu_torus_obj_v1` | `npu_u_skid_obj_v1` |
| `purpose` | `environment` | `drone` |
| `source_type` | `generated` | `generated` |
| `owner` | NPU IUS Lab | NPU IUS Lab |
| `model_or_package` | `procedural OBJ` | `procedural OBJ` |
| `version` | `1` | `1` |
| `license` | `CC0-1.0` | `CC0-1.0` |
| `files` | `environment/torus.obj`、许可证 | `drone/u_skid.obj`、许可证 |
| `modifications` | 64×16 参数和生成器版本 | U 形尺寸和生成器版本 |

两个 OBJ 的总三角形数不得超过 8192，新增 OBJ 文件总量目标不超过 256 KiB。

### 3.6 Migration Plan

无需运行时迁移。

若验证失败：

- 恢复对应 `<visual>` 或 DAE 材质；
- 保留失败日志；
- 不通过修改碰撞、传感器或控制参数规避视觉问题；
- 新生成的 OBJ 可在修正生成器后确定性重建。

---

## 4. API Design

### 4.1 Endpoints

不新增 HTTP、ROS topic、service、action 或 Gazebo transport API。

以下接口保持原名称、类型、QoS 和语义：

- `/npu/drone/cmd_vel`
- `/npu/drone/pose`
- `/npu/drone/camera/image_raw`
- `/npu/drone/camera/camera_info`
- `/npu/robot/cmd_vel`
- `/npu/robot/odom`
- `/npu/robot/scan`
- `/npu/marker/pose`
- `/npu/external/drone_pose`
- `/navigate_to_pose`
- `world -> npu_robot/odom -> npu_robot/base_link`

### 4.2 Resource URI Contract

新增 URI 仅允许：

```text
model://npu_visual_assets/environment/torus.obj
model://npu_visual_assets/drone/u_skid.obj
```

禁止：

- Fuel 或其他远程 URI；
- 用户 home 或临时目录绝对路径；
- `package://` 外部包依赖；
- 运行时执行 OBJ 生成器。

### 4.3 Error Responses

| Condition | Required behavior |
|---|---|
| OBJ 缺失或不可解析 | 资源测试和 spawn 验收失败 |
| OBJ 参数不符合约定 | 几何契约测试失败 |
| 圆环碰撞发生变化 | 功能契约测试失败 |
| 起落架遮挡相机 | 对应视觉验收失败 |
| 车身材质导致雷达不可辨或自扫描 | 视觉或传感器验收失败 |
| 资源哈希不一致 | 资源清单测试失败 |
| 空缓存下载或资源缺失 | 离线验收失败 |

### 4.4 Breaking Changes

无允许的 breaking changes。

---

## 5. Business Logic

### 5.1 Fuel 候选筛选与兜底

按以下顺序执行：

1. 检查 Fuel 是否存在连续 torus 或可拆分的 U 形起落架资源。
2. 候选必须允许所需尺寸、材质和视觉拆分。
3. 候选不得引入额外插件、传感器或不兼容碰撞。
4. 若候选只是门框、分段结构或无法适配，则记录不适用原因。
5. 使用确定性生成器创建 torus 和 U 形滑橇。
6. 将生成资源、来源、许可证和哈希写入 manifest。

当前 `Small Gate` 已确认为矩形门框，不采用。

### 5.2 Torus 视觉生成

1. 按 64×16 参数生成闭合 torus。
2. 验证主半径、管径半径和内外半径。
3. 验证三角形数为 2048。
4. 在 `ring/model.sdf` 中删除全部分段 visual。
5. 添加唯一连续 torus visual。
6. 将 visual pose 设为 `0 0 1.0 1.5707963 0 0`。
7. 保持 8 个原 collision 不变。
8. 保持 world 中 ring include 位姿不变。
9. 在 Gazebo 中检查没有重复圆环或 Z-fighting。

### 5.3 U 形滑橇生成与映射

1. 按第 3.3 节尺寸生成一个共用 OBJ。
2. 前后 link 均引用该 OBJ。
3. 保持 link pose、collision 和 fixed joint 不变。
4. 保持动态和显示无人机一致。
5. 检查前侧视觉最大 x 不超过 0.145 m。
6. 检查滑橇最低点保持约 -0.30 m。
7. 检查 forward/down 原始图像没有新增有效区域遮挡。

### 5.4 无人车材质修改

1. 将 Waffle effect 改为蓝灰 diffuse。
2. 将 LDS effect 改为近黑 diffuse。
3. 将轮胎 effect 改为深灰 diffuse。
4. 保留前向橙色标识。
5. 不修改 AprilTag 任何文件。
6. 更新所有受影响文件的 SHA-256 和修改说明。
7. 通过近景和 down 图像确认车身、雷达、车轮和标记可区分。

### 5.5 功能契约强化

新增或扩展测试以验证：

- ring 的 8 个 collision 与基线完全一致。
- `leg_front`、`leg_rear` 的 collision 与基线完全一致。
- 无人车和无人机非视觉结构哈希保持匹配。
- 新视觉 URI 均能解析。
- `model.sdf` 与 forward 模板完全一致。
- 生成 OBJ 的参数、三角形数和包络符合本 SPEC。
- 受修改 DAE 的非材质结构没有变化。

### 5.6 State Machine

不新增或修改状态机。

过环任务仍使用现有 `TAKEOFF → APPROACH_RING → TRAVERSE_RING → APPROACH_WAYPOINT → COMPLETE` 流程。

### 5.7 Edge Cases

| Edge Case | Handling |
|---|---|
| Fuel 候选尺寸不匹配 | 不缩放其碰撞或控制结构，使用程序生成兜底 |
| torus 默认平面错误 | 用 visual roll=+90° 转到 XZ 平面，不修改 ring include |
| 分段 visual 与 torus 同时存在 | 删除全部分段 visual，禁止重复显示 |
| 前侧滑橇靠近相机 | 将最大 x 限制为 0.145 m，不移动相机 |
| DAE 材质覆盖失效 | 直接修改本地 DAE effect，不依赖 SDF 覆盖 |
| 深色车身降低标记对比 | 保持 AprilTag 白底黑码不变 |
| OBJ 哈希随生成变化 | 使用确定性算法并固定生成器版本 |
| 空缓存缺少 OBJ | 在干净构建前失败，不在运行时下载 |

---

## 6. Error Handling

### 6.1 Error Taxonomy

| Category | Detection | Required handling |
|---|---|---|
| 资源生成错误 | OBJ 解析或参数断言失败 | 修正生成器并重新生成 |
| 资源路径错误 | URI 无法解析 | 修正安装路径，禁止绝对路径兜底 |
| 非视觉功能变化 | 功能哈希或 collision 对比失败 | 回退对应功能修改 |
| 视觉比例错误 | 几何包络或 GUI 检查失败 | 修正生成参数 |
| 相机遮挡 | forward/down 图像异常 | 缩小或调整视觉，不移动传感器 |
| 传感器干扰 | scan 或 AprilTag 回归失败 | 移除遮挡视觉，不放宽阈值 |
| 性能下降 | RTF 比值低于 0.95 | 减少非关键分段或细节，不改变更新率 |
| GUI 证据无效 | 黑屏或空截图 | 标记 BLOCKED，不以 headless 替代 |

### 6.2 Retry Strategy

- Fuel 下载仅在资源筛选阶段允许重试，最多两次。
- 几何或功能错误不得通过重复运行挑选成功。
- 性能测量受外部负载污染时，可清理后重测并保留无效记录。
- GUI 采集失败只能在修复显示环境后重采。

### 6.3 Failure Modes

- 运行时不自动下载缺失模型。
- 不通过修改碰撞解决视觉穿插。
- 不通过降低相机、激光或控制频率解决性能问题。
- 不用历史截图替代当前视觉证据。
- 不用既有 Nav2 成功日志代替本次工作流结果。

---

## 7. Security

### 7.1 Authentication & Authorization

无新增认证、权限或网络服务。

### 7.2 Input Validation

- 仅使用许可证明确的 Fuel 或项目生成资源。
- 不执行 donor 随附脚本、launch 或插件。
- OBJ 生成器仅写入项目资源目录。
- manifest 路径不得包含绝对路径或 `..`。
- 不使用 sudo 修改系统模型目录。

### 7.3 Data Protection

- 不上传截图、日志或本机路径到外部服务。
- 每个场景使用独立 domain 和 partition。
- 生成资源保留许可证和生成器版本。
- 截图不包含凭据或无关私人窗口。

---

## 8. Performance

### 8.1 Expected Load

现有功能负载不变：

- 相机 640×480、30 Hz；
- 激光 360 samples、10 Hz；
- 无人机和无人车里程计 50 Hz；
- 物理步长 0.004 秒；
- 单一方向光；
- 既有场景装饰数量不变。

新增几何预算：

| Item | Budget |
|---|---:|
| Torus 三角形 | 2048 |
| 两个 OBJ 总三角形 | ≤8192 |
| 新增 OBJ 文件大小 | 目标 ≤256 KiB |
| 全部第三方/生成资源 | ≤50 MiB |
| 新增动态灯 | 0 |
| 新增传感器 | 0 |
| 新增功能插件 | 0 |

### 8.2 Optimization Strategy

- 圆环使用 64×16，而不是高密度网格。
- 前后滑橇共享一个 OBJ。
- 不引入 torus 网格碰撞。
- 不新增 PBR 纹理或动态灯。
- 若性能不达标，优先减少非关键管分段，保留连续圆环、U 形轮廓和深色车身。
- 不改变相机、激光或控制更新率。

### 8.3 Database Considerations

无数据库。证据使用 JSON、JSONL、OBJ、PNG 和 Markdown。

---

## 9. Testing Strategy

### 9.1 Unit and Static Tests

#### `test_visual_refinement.py`

- 解析 torus OBJ 的顶点、面、主半径和管径半径。
- 验证 torus 为闭合结构且三角形数为 2048。
- 验证 U-skid 的包络和最大前侧 x。
- 验证动态与显示无人机引用同一个 OBJ。
- 验证不再存在长方体 segment visual。
- 验证 8 个圆环 collision 完全不变。
- 验证 Waffle/LDS/轮胎材质值。
- 验证 AprilTag 文件哈希未变。

#### 现有测试

必须通过：

- `test_functional_contract.py`
- `test_visual_assets.py`
- `test_sdf_assets.py`
- `test_camera_presets.py`
- `test_gz_spawn.py`
- `test_sim_launch.py`
- `test_sim_real_launch.py`
- 其余 package 测试

### 9.2 Integration Tests

| Test ID | Scenario | Required evidence |
|---|---|---|
| T-MESH-01 | OBJ 静态检查 | 参数、面数、包络、哈希通过 |
| T-SPAWN-01 | 模型生成 | drone、robot、display、ring 全部生成且无资源错误 |
| T-DRONE-01 | forward/down 相机 | 图像无新增起落架遮挡 |
| T-ROBOT-01 | 激光与标记 | 无新增自扫描，ID 8 正常 |
| T-RING-01 | 过环任务 | 状态到达 COMPLETE，无 FAILED |
| T-DISPLAY-01 | 虚实显示 | 位姿移动、超时停止和诊断正常 |
| T-OFFLINE-01 | 空缓存启动 | sim 和 sim_real 缓存文件数均为 0 |
| T-PERF-01 | 性能测量 | `rtf_ratio >= 0.95` |
| T-WORKFLOW-01 | 九条工作流 | 9/9 PASS，独立 domain/partition |
| T-VIS-01 | GUI 对比 | 起落架、车体、雷达和圆环前后图有效 |

### 9.3 Edge Case Tests

- torus 与分段 collision 同时存在时不重复渲染。
- 前侧滑橇接近但不侵入相机横向间隙。
- forward/down 图像中无新增大块遮挡。
- 深色车身不影响白底黑码检测。
- 空 Fuel 缓存中所有 OBJ/DAE 均可解析。
- 非 symlink install 中所有 OBJ/DAE 均为普通文件。
- 生成器重复运行产生相同文件哈希。
- 过环任务不能仅凭模型生成成功判定通过。

### 9.4 Acceptance Criteria Mapping

| US / FR | Verification | Type |
|---|---|---|
| US-001；FR-1 至 FR-6 | T-MESH-01、T-SPAWN-01、T-DRONE-01、T-VIS-01 | OBJ、结构、相机和 GUI |
| US-002；FR-7 至 FR-11 | T-MESH-01、T-ROBOT-01、T-VIS-01 | 材质、激光、标记和 GUI |
| US-003；FR-12 至 FR-17、FR-20 | T-MESH-01、T-SPAWN-01、T-RING-01、T-OFFLINE-01 | 圆环结构、碰撞、任务和资源 |
| US-004；FR-18、FR-19、FR-21 至 FR-24 | T-PERF-01、T-WORKFLOW-01、T-OFFLINE-01、T-VIS-01、完整 colcon | 全功能、性能、离线和证据 |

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

1. **生成资源与静态契约**
   - 完成 OBJ 生成器、torus、U-skid 和 manifest。
   - 添加几何及碰撞契约测试。

2. **无人机起落架**
   - 修改动态与显示无人机视觉。
   - 重新生成 forward SDF。
   - 验证相机和 GUI。

3. **无人车配色**
   - 修改 Waffle/LDS/轮胎材质。
   - 验证近景、激光和 AprilTag。

4. **连续圆环**
   - 移除分段 visual，加入 torus。
   - 验证原碰撞和过环任务。

5. **综合验收**
   - 执行九条工作流、完整 colcon、性能、离线和最终视觉对比。
   - 保存 JSONL、日志、截图和最终报告。

### 10.2 Issue Mapping

| Issue | SPEC Sections | PRD | Priority | Depends On |
|---|---|---|---|---|
| #1 轻量 OBJ 生成与资源契约 | 2.2、3、5.1、5.5、9.1 | US-003 基础资源 | high | — |
| #2 U 形无人机起落架 | 2.2、3.3、5.3、5.7 | US-001 | high | #1 |
| #3 无人车车身与雷达配色 | 2.2、3.4、5.4、5.7 | US-002 | high | #1 |
| #4 连续圆环视觉与过环验证 | 2.2、3.2、5.2、5.5、9.2 | US-003 | high | #1 |
| #5 全量回归与最终验收 | 8、9、10.3 | US-004 | high | #2、#3、#4 |

### 10.3 Incremental Delivery

- 每个 Issue 先通过对应 focused tests，再进入下一项。
- 起落架、无人车和圆环分别保存前后对比证据。
- 不新增运行时 feature flag，完成后的资源作为默认视觉交付。
- 不通过两套世界或两套功能模型规避回归。
- 不提交、推送或创建 PR，除非用户明确要求。

---

## 11. Open Questions & Risks

### 11.1 Unresolved Questions

无阻塞性问题。

Fuel 候选不满足连续圆环要求时，已确定使用程序生成兜底，无需额外产品决策。

### 11.2 Technical Risks

| Risk | Impact | Mitigation |
|---|---|---|
| OBJ 平面或轴向错误 | 圆环方向错误 | 静态检查局部轴向，并验证 roll=+90° |
| 分段 visual 未完全移除 | 重复显示或 Z-fighting | 测试禁止 `segment_*` visual 存在 |
| U 形滑橇靠近相机 | down 图像遮挡 | 限制前侧最大 x，检查原始图像 |
| DAE 材质覆盖差异 | 配色不生效 | 直接修改 DAE effect |
| 生成文件不确定 | 哈希变化、难以复现 | 固定算法、参数和生成器版本 |
| 网格碰撞误改 | 过环或落地行为变化 | 对所有相关 collision 做精确基线比较 |
| 新网格增加渲染开销 | RTF 降低 | 限制三角形预算并按相同方法测量 |
| GUI 黑屏或证据无效 | 无法证明视觉提升 | 标为 BLOCKED，不使用 headless 代替 |

### 11.3 Assumptions

- 当前工作树的非视觉功能结构是本次必须保留的基线。
- Gazebo Harmonic 能正常加载项目生成的 OBJ。
- 项目现有 `model://` 资源解析机制适用于新增 OBJ。
- 原 8 个圆环碰撞及两个起落架碰撞是需要精确保留的功能几何。
- 最终验收环境可提供真实 Gazebo GUI 或有效原始渲染图像。
- 性能测量期间可以独占一个 Gazebo 世界，避免其他负载污染。
