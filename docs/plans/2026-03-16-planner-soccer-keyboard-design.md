# Planner 模式下键盘触发 Soccer Standard 动作设计

## 1. 背景

当前项目已经支持：

- 普通参考动作播放；
- `--input-type keyboard` 下的 planner mode；
- planner mode 中用 `W/A/S/D/Q/E/,/.` 控制行走；
- planner mode 中用数字键 `1-8` 选择 locomotion mode，用 `9/0` 调速度。

仓库中新增了 `motions/soccer-standard/`，其中包含 10 个以 `.npz` 保存的足球动作片段。需求是在**正常行走的 planner mode** 下，通过按键快速触发这些动作。

## 2. 目标

在 **`--input-type keyboard`** 的 planner mode 下：

- 使用 `Shift+1..0`，即 `!@#$%^&*()`，分别触发 `motions/soccer-standard` 中的 10 个动作；
- 触发时打断当前 planner 行走；
- 完整播放一次选中的 soccer 动作；
- 播放完成后自动回到 **planner 已开启但 IDLE 静止** 状态；
- 保留触发前的 planner 模式、速度设定和朝向设定，但不会自动继续移动。

## 3. 非目标

- 不支持 `--input-type manager`；
- 不复用原有数字键 `1..0`，避免破坏已有 planner 键位；
- 不把 soccer 动作并入普通 `P/N/T/R` 的参考动作列表；
- 不把 soccer 动作伪装成 planner 原生生成轨迹参与 blending。

## 4. 已确认的交互约束

### 4.1 键位

- `!` -> `soccer-standard-001`
- `@` -> `soccer-standard-002`
- `#` -> `soccer-standard-003`
- `$` -> `soccer-standard-004`
- `%` -> `soccer-standard-005`
- `^` -> `soccer-standard-006`
- `&` -> `soccer-standard-007`
- `*` -> `soccer-standard-008`
- `(` -> `soccer-standard-009`
- `)` -> `soccer-standard-010`

### 4.2 触发条件

只允许在 **standing planner 状态** 下触发。具体实现上收敛为：

- 允许：`motion_set 0`（基础站立/行走类）；
- 允许：`motion_set 3`（风格走路类）；
- 不允许：`motion_set 1`（squat / kneel / crawling）；
- 不允许：`motion_set 2`（boxing）。

若不满足条件，则忽略按键并打印提示。

### 4.3 播放结束后的恢复

播放结束后：

- 回到 planner mode；
- planner 保持 enabled；
- movement state 写回 IDLE；
- 保留触发前选中的 locomotion mode、速度设定、朝向设定；
- 不恢复 movement momentum，因此不会自动继续行走。

## 5. 方案选型

### 方案 A：新增 planner-soccer 一次性动作覆盖层（采用）

做法：

- 启动时单独加载 `motions/soccer-standard/*.npz`；
- keyboard handler 接收 `!@#$%^&*()`；
- 满足 standing planner 条件时，发出一次“soccer 动作播放请求”；
- 主控制循环切换 `current_motion_` 到对应 soccer clip；
- 播放期间阻止 planner 输出覆盖该 clip；
- 播放结束后恢复到 planner enabled + IDLE。

优点：

- 对现有 keyboard planner 主流程侵入最小；
- 不破坏普通 reference motion 行为；
- 更容易保证“播完回 planner idle”。

### 方案 B：切回普通 reference motion 再播

缺点是 planner 和普通 motion 的来回切换更绕，恢复上下文脆弱，因此不采用。

### 方案 C：将 soccer clip 伪装为 planner 输出

缺点是会和现有 planner blending / replan 逻辑强耦合，风险最高，因此不采用。

## 6. 总体架构

本次改动引入一个很薄的“planner-soccer 覆盖层”：

1. `SimpleKeyboard` 负责识别热键并在满足条件时提出播放请求；
2. `G1Deploy` 维护 soccer 动作库、播放状态和恢复逻辑；
3. `CurrentFrameAdvancement()` 在 soccer 动作播放期间禁止 planner 抢占 `current_motion_`；
4. soccer clip 播放完成后，重新让 planner 从当前机器人姿态初始化，并以 IDLE 状态接管。

## 7. 数据设计

### 7.1 新增 soccer 动作库

在 `G1Deploy` 中新增独立容器，例如：

- `planner_soccer_motions_`：planner 足球动作库。

该容器与现有 `motion_reader_.motions` 分离，避免影响普通参考动作播放链路。

### 7.2 `.npz -> MotionSequence` 映射

`motions/soccer-standard/*.npz` 当前包含：

- `joint_pos`
- `joint_vel`
- `body_pos_w`
- `body_quat_w`
- `body_lin_vel_w`
- `body_ang_vel_w`
- `fps`
- `kick_leg`

加载时映射为 `MotionSequence`：

- `name`：文件名 stem；
- `timesteps`：`joint_pos.shape[0]`；
- `num_joints`：29；
- `num_bodies`：30；
- `num_body_quaternions`：30；
- `body_part_indexes`：直接设为 `0..29`；
- `encode_mode`：继承当前系统初始化时的 encoder 可用状态。

这样 soccer clip 可以直接走现有 `current_motion_` 播放链路。

## 8. 状态机设计

### 8.1 新增运行时状态

建议在 `G1Deploy` 中增加：

- `planner_soccer_active_`：是否正在播放 soccer 动作；
- `planner_soccer_pending_index_`：待播放动作索引；
- `planner_soccer_saved_mode_`：保存的 planner 运动模式；
- `planner_soccer_saved_speed_`：保存的 planner 速度设定；
- `planner_soccer_saved_facing_angle_`：保存的 planner 朝向角；
- `planner_soccer_restore_to_planner_`：soccer 动作结束后是否等待恢复 planner。

这些状态只服务于 keyboard planner 的一次性动作覆盖。

### 8.2 触发流程

1. 用户在 planner mode 中按下 `!@#$%^&*()`；
2. `keyboard_handler.hpp` 将其映射为 0..9 的 soccer 索引；
3. 若当前不处于允许的 standing planner set，则拒绝触发；
4. 若允许：
   - 保存当前 planner 的 mode / speed / facing；
   - 将 `movement_momentum` 归零；
   - 向 `movement_state_buffer` 写入 IDLE；
   - 向 `G1Deploy` 提交待播放的 soccer 索引；
5. `G1Deploy` 切换 `current_motion_` 到对应 soccer clip，并开始播放。

### 8.3 播放期间

播放期间：

- `planner_soccer_active_ = true`；
- `CurrentFrameAdvancement()` 不允许 planner 输出重新覆盖 `current_motion_`；
- 当前帧只按普通 motion 播放路径前进，直到 soccer clip 结束。

### 8.4 播放结束后的恢复

soccer clip 播放结束后：

- 清理 `planner_soccer_active_`；
- planner 状态改为 `enabled = true` 且 `initialized = false`，要求重新初始化；
- 向 `movement_state_buffer` 写入：
  - `mode = IDLE`
  - `movement_direction = {0, 0, 0}`
  - `facing_direction = 保存的朝向`
  - `speed = 保存的速度`
  - `height = -1`
- keyboard 内部保留原先选中的 locomotion mode；
- planner 从当前机器人真实姿态重新生成一段 IDLE 轨迹后，再重新接管。

这样可以满足“播完回 planner，但不自动继续走”的要求。

## 9. 代码改动点

### 9.1 `gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/include/input_interface/keyboard_handler.hpp`

需要增加：

- planner soccer 热键解析；
- standing planner 资格判断；
- 保存 planner 现场信息；
- 向主循环传递“待播放 soccer 动作”的请求。

注意：

- 原有 `1-8`、`9/0`、`WASD` 等键位不变；
- `!@#$%^&*()` 只在 `use_planner == true` 且 `--input-type keyboard` 时生效。

### 9.2 `gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/src/g1_deploy_onnx_ref.cpp`

需要增加：

- soccer `.npz` 动作加载函数；
- planner soccer 动作库；
- 播放请求消费逻辑；
- soccer 动作播放结束后的 planner 恢复逻辑；
- 对 `CurrentFrameAdvancement()` 的保护，避免播放期间被 planner_motion_ 抢占。

### 9.3 可能的辅助头文件

如果不希望在 `keyboard_handler.hpp` 中塞太多状态，可增加一个小型共享状态结构，例如：

- `gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/include/input_interface/...`

但本次需求不大，优先保持 YAGNI，能在现有类中局部扩展就不额外拆文件。

## 10. 错误处理

以下场景需要安全降级并打印日志，而不是崩溃：

- `motions/soccer-standard` 文件夹不存在；
- 某个索引对应的 `.npz` 文件缺失；
- `.npz` 维度不符合预期；
- 当前不是 standing planner set；
- 正在播放 soccer 动作时再次触发；
- planner 未加载或尚未初始化。

日志建议明确说明原因，例如：

- `Soccer motion rejected: only available in standing planner sets`
- `Soccer motion rejected: planner not initialized`
- `Soccer motion rejected: clip 4 not loaded`

## 11. 测试设计

### 11.1 单元测试

建议加入 C++ 单测，覆盖：

- `!@#$%^&*()` 到动作索引的映射；
- standing / non-standing 条件判断；
- `.npz` 加载后的维度与 `body_part_indexes`；
- soccer 动作结束后恢复到 planner IDLE 的状态写回。

### 11.2 手工验证

在 sim 中验证：

1. `--input-type keyboard` 启动；
2. 进入 planner mode；
3. 在 `motion_set 0` 或 `3` 中先正常行走；
4. 按 `!`、`@` 等触发 soccer 动作；
5. 确认动作完整播放，期间 planner 不抢占；
6. 动作结束后回到 planner idle；
7. 再按移动键可以恢复行走；
8. 切到 squat / boxing set 后再次按热键，应拒绝触发。

## 12. 文档改动

需要更新：

- `docs/source/tutorials/keyboard.md`

补充 planner mode 下的热键说明，并标注：

- 仅适用于 `--input-type keyboard`；
- 仅 standing planner set 可用；
- 动作播完自动回 planner idle。

## 13. 风险与缓解

### 风险 1：planner 播放链路抢回 `current_motion_`

缓解：

- 在 `CurrentFrameAdvancement()` 中增加 `planner_soccer_active_` 保护分支。

### 风险 2：soccer clip 的 body 数据与观察提取逻辑不兼容

缓解：

- 加载时显式设置 `body_part_indexes = 0..29`；
- 单测校验 `GetNumBodies()`、`GetNumBodyQuaternions()` 与观察访问兼容。

### 风险 3：播完恢复后 heading 跳变

缓解：

- planner 恢复时从当前真实机器人姿态重新初始化；
- movement state 只恢复到 IDLE，不自动续走。

## 14. 结论

采用“**keyboard planner 下的一次性 soccer 动作覆盖层**”方案：

- 键位不破坏现有 planner 控制；
- 播放链路复用 `MotionSequence`；
- 播放期间冻结 planner 覆盖；
- 播放结束后安全恢复到 planner idle。

该方案实现复杂度适中、侵入面小，且最符合用户期望行为。
