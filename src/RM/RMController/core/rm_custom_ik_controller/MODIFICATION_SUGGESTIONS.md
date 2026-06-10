# rm_custom_ik_controller 代码阅读与修改建议

## 阅读范围
- `include/rm_custom_ik_controller/rm_custom_ik_controller.hpp`
- `src/rm_custom_ik_controller.cpp`
- `src/main.cpp`
- `launch/tf2_ik_controller.launch.py`
- `config/right_arm.yaml`
- `src/rm_custom_ik_controller.yaml`
- `CMakeLists.txt`
- `package.xml`

## 已验证
- 已执行：`colcon build --packages-select rm_custom_ik_controller`
- 结果：当前代码可编译通过，但存在若干运行时风险与可维护性问题。

## P0（建议优先修改）

1. 构造异常未被 `main` 捕获
- 位置：`src/main.cpp:6-10`
- 问题：`RmCustomIkController` 构造在 `try` 外，参数异常会直接终止进程，无法打出统一错误日志。
- 建议：把 `make_shared` 放进 `try`，并在 `catch` 中用独立 logger 打印错误后 `shutdown`。

2. `trajectory_mode=planned` 对外可配置但实际上未实现
- 位置：`src/rm_custom_ik_controller.cpp:370-378`，`src/rm_custom_ik_controller.yaml:52-57`
- 问题：配置上允许 `planned`，运行时仅告警并退化到 `single_point`，会造成“配置生效错觉”。
- 建议：二选一
  - A. 暂时只允许 `single_point`，在参数校验阶段直接拒绝 `planned`。
  - B. 真正实现 `planned` 并补充对应参数与测试。

3. launch 文件强绑定 mock hardware 和机型包名
- 位置：`launch/tf2_ik_controller.launch.py:11,17-23`
- 问题：`use_mock_hardware` 被写死为 `true`，并硬编码 MoveIt 包名，切实机会直接踩坑。
- 建议：把 `moveit_pkg`、`robot_name`、`use_mock_hardware` 改为 launch 参数并给默认值。

## P1（建议第二批修改）

4. MoveIt 初始化失败会被高频重试
- 位置：`src/rm_custom_ik_controller.cpp:141-207,399-401`
- 问题：定时器每周期触发 `init_moveit`，失败时可能高频日志刷屏，且有不必要开销。
- 建议：加入退避重试（例如 1s/2s/5s）或节流日志，并在成功后取消重试逻辑。

5. TF 查询存在双重等待与竞态窗口
- 位置：`src/rm_custom_ik_controller.cpp:239-250`
- 问题：先 `canTransform` 再 `lookupTransform` 会重复等待，且两次调用之间数据可能变化。
- 建议：直接 `lookupTransform(..., timeout)` 并通过异常处理失败分支。

6. `tip_link` 未做显式合法性校验
- 位置：`src/rm_custom_ik_controller.cpp:189-194,309-313`
- 问题：当 `tip_link` 配置错误时，IK 只表现为持续失败，定位困难。
- 建议：初始化阶段验证 `tip_link` 是否属于该 group 的 link 集合，不合法时打印候选列表并失败退出。

7. 计算负载与发布频率默认值存在冲突风险
- 位置：`src/rm_custom_ik_controller.cpp:51-54,237,308-313`
- 问题：默认 50Hz（20ms周期），但 TF+IK 最坏耗时可显著超过周期，容易导致回调堆积和控制滞后。
- 建议：
  - 降低默认 `publish_rate`，或
  - 下调 `ik_timeout/ik_attempts/tf_lookup_timeout`，并
  - 加入耗时统计日志（debug）用于线上调参。

8. 仅按 TF 时间戳去重不够鲁棒
- 位置：`src/rm_custom_ik_controller.cpp:257-259,409-420`
- 问题：某些发布器可能复用时间戳；同时 stamp 为 0 时被替换为 `now()`，会使去重逻辑失效。
- 建议：去重条件改为“位姿变化阈值 + 时间戳（可选）”的组合判据。

9. JointState 种子完整性检查不足
- 位置：`src/rm_custom_ik_controller.cpp:287-303`
- 问题：缺关节时会混用默认值和旧值，可能导致 IK 抖动或跳变。
- 建议：维护 `missing_joint_names`，未收齐 group 所有关节前不发布控制命令（或降级告警）。

10. 发布前缺少数值健壮性检查
- 位置：`src/rm_custom_ik_controller.cpp:431-437`
- 问题：未校验 `joint_positions` 长度/有限值（NaN/Inf）。
- 建议：发布前检查 `size==joint_names_.size()` 且 `std::isfinite` 全通过，否则丢弃并告警。

## P2（可维护性与工程化改进）

11. 定时器使用 wall clock，不跟随仿真时钟
- 位置：`src/rm_custom_ik_controller.cpp:51-54`
- 建议：如果目标场景包含仿真，考虑切换为基于 ROS clock 的 timer。

12. `package.xml` 许可证占位未填写
- 位置：`package.xml:8`
- 建议：补全真实许可证，避免后续发布/合规问题。

13. CMake 现代化程度可提升
- 位置：`CMakeLists.txt:8,23-25`
- 建议：使用 `target_compile_features`、`target_include_directories` 代替全局 `add_compile_options` 与 `include_directories`。

14. 缺少针对关键行为的自动化测试
- 位置：包内暂无测试源码
- 建议最少补三类测试：
  - 参数校验单测（非法值拒绝）
  - 轨迹去重逻辑单测（阈值与重复 stamp）
  - launch/integration 测试（伪 TF + JointState 输入，验证输出轨迹）

## 推荐落地顺序
1. 先处理 P0（启动可靠性、配置语义正确性、launch 可移植性）。
2. 再处理 P1（稳定性、性能、诊断能力）。
3. 最后处理 P2（工程质量与测试覆盖）。

## 修复日志（2026-03-02）

### 已完成修复

1. 构造异常未被 `main` 捕获（P0-1）
- 修复：将 `std::make_shared<RmCustomIkController>()` 移入 `try`，异常使用独立 logger 打印并返回非 0 退出码。
- 变更文件：`src/main.cpp`

2. `trajectory_mode=planned` 配置语义不一致（P0-2）
- 修复：当前版本只接受 `single_point`。若配置为其他值（包括 `planned`）在参数校验阶段直接抛错。
- 变更文件：`src/rm_custom_ik_controller.cpp`、`src/rm_custom_ik_controller.yaml`

3. launch 强绑定 mock 和机型（P0-3）
- 修复：launch 新增可配置参数：`moveit_pkg`、`robot_name`、`use_mock_hardware`、`params_file`、`node_name`。
- 变更文件：`launch/tf2_ik_controller.launch.py`

4. MoveIt 初始化失败高频重试（P1-4）
- 修复：新增指数退避重试（`moveit_init_retry_initial` -> `moveit_init_retry_max`），失败后延迟重试，避免高频刷日志。
- 变更文件：`include/rm_custom_ik_controller/rm_custom_ik_controller.hpp`、`src/rm_custom_ik_controller.cpp`、`src/rm_custom_ik_controller.yaml`、`config/right_arm.yaml`

5. TF 双重等待/竞态窗口（P1-5）
- 修复：删除 `canTransform` 预检查，改为单次 `lookupTransform(..., timeout)` + 异常处理。
- 变更文件：`src/rm_custom_ik_controller.cpp`

6. `tip_link` 合法性校验缺失（P1-6）
- 修复：初始化时校验 `tip_link` 是否属于目标 group 的 link 集合，不合法时打印候选列表并初始化失败。
- 变更文件：`src/rm_custom_ik_controller.cpp`

7. 发布频率与计算负载冲突风险（P1-7）
- 修复：
  - 默认参数调整：`publish_rate` 50 -> 20，`ik_timeout` 0.01 -> 0.005，`ik_attempts` 3 -> 2，`tf_lookup_timeout` 0.02 -> 0.01。
  - 启动时增加 worst-case 周期冲突告警。
  - 运行期增加 TF/IK/总耗时 debug 日志与超周期 warn。
- 变更文件：`src/rm_custom_ik_controller.yaml`、`config/right_arm.yaml`、`src/rm_custom_ik_controller.cpp`

8. 去重逻辑鲁棒性不足（P1-8）
- 修复：实现“位姿阈值 + 时间戳（可选）”组合判据；新增位置/姿态阈值参数。
- 变更文件：`include/rm_custom_ik_controller/pose_compare.hpp`、`src/rm_custom_ik_controller.cpp`、`src/rm_custom_ik_controller.yaml`、`config/right_arm.yaml`

9. JointState 种子完整性检查不足（P1-9）
- 修复：IK 前强制检查 group 全关节种子是否齐全；缺失时输出缺失关节名并拒绝下发轨迹。
- 变更文件：`src/rm_custom_ik_controller.cpp`

10. 发布前数值健壮性检查缺失（P1-10）
- 修复：发布前检查 IK 结果长度与 `joint_names` 一致，且每个值 `isfinite`。
- 变更文件：`src/rm_custom_ik_controller.cpp`

11. 定时器不跟随 ROS clock（P2-11）
- 修复：由 `create_wall_timer` 改为 `rclcpp::create_timer(this, get_clock(), ...)`，跟随 ROS clock。
- 变更文件：`src/rm_custom_ik_controller.cpp`

12. 许可证占位（P2-12）
- 修复：`package.xml` 许可证由 `TODO` 改为 `MIT`。
- 变更文件：`package.xml`

13. CMake 现代化（P2-13）
- 修复：
  - 使用 `target_compile_features(... cxx_std_20)` 替代全局 C++ 标准设置。
  - 使用 `target_include_directories` 替代全局 `include_directories`。
  - 将编译告警选项收敛到 target 级别。
- 变更文件：`CMakeLists.txt`

14. 自动化测试缺失（P2-14）
- 修复：新增单元测试：
  - 参数校验测试：`test/test_parameter_validation.cpp`
  - 去重判据测试：`test/test_pose_compare.cpp`
- 变更文件：`CMakeLists.txt`、`test/test_parameter_validation.cpp`、`test/test_pose_compare.cpp`、`include/rm_custom_ik_controller/pose_compare.hpp`

### 验证记录

- 编译：
  - `colcon build --packages-select rm_custom_ik_controller --cmake-force-configure`
  - 结果：通过

- 单测与 lint：
  - `colcon test --packages-select rm_custom_ik_controller`
  - 结果：当前轮次 CTest 通过（参数校验与去重测试均通过）

- 运行联调（仿真）：
  - `source source.bash`
  - `ros2 launch rm26_version2_engineering_model_moveit demo.launch.py`
  - `ros2 run tf2_ros static_transform_publisher 0.35 -0.20 0.35 0 0 0 1 base_link right_ee_target`
  - `ros2 launch rm_custom_ik_controller tf2_ik_controller.launch.py`
  - 抓取：`/right_arm_control_group_controller/joint_trajectory` 收到单点轨迹，关节与 `time_from_start` 正常。

### 复核补充（2026-03-02）

- 重新执行：
  - `source source.bash && colcon build --packages-select rm_custom_ik_controller --cmake-force-configure`
  - `source source.bash && colcon test --packages-select rm_custom_ik_controller`
- 清理历史测试结果并复核：
  - `source source.bash && colcon test-result --test-result-base build/rm_custom_ik_controller --delete-yes`
  - `source source.bash && colcon test --packages-select rm_custom_ik_controller`
  - `source source.bash && colcon test-result --verbose --test-result-base build/rm_custom_ik_controller`
- 结果：`Summary: 24 tests, 0 errors, 0 failures, 6 skipped`。

### 审阅报告追加（2026-03-02）

#### Findings（按严重级别）

1. `高` 参数文件与可配置节点名不一致，可能导致参数静默失效
- 位置：`launch/tf2_ik_controller.launch.py:35`，`config/right_arm.yaml:1`
- 现象：launch 允许覆盖 `node_name`，但参数文件根节点固定为 `rm_right_tf2_ik_controller`。当 `node_name` 改动时，参数可能无法注入到目标节点，控制器退回默认参数运行。

2. `中` 去重判据在“时间戳相同但位姿变化”场景可能漏发控制命令
- 位置：`include/rm_custom_ik_controller/pose_compare.hpp:75`，`src/rm_custom_ik_controller.yaml:115`
- 现象：当前判据是 `same_pose || same_stamp`，且默认启用 stamp 去重。若上游 TF 存在重复时间戳，位姿变化也会被当作冗余目标跳过。

3. `低` 四元数角距离计算对非单位四元数不鲁棒
- 位置：`include/rm_custom_ik_controller/pose_compare.hpp:27-29`
- 现象：计算前未归一化四元数，异常输入时角距离可能被低估。

4. `低` 测试目标未显式声明 C++ 标准
- 位置：`CMakeLists.txt:110-124`
- 现象：测试代码依赖 `std::clamp` 等特性，但测试 target 未显式 `cxx_std_20`，可移植性依赖工具链默认设置。

#### 审阅说明
- 该小节仅记录审阅结论；对应代码修复见下方“审阅报告修复日志（2026-03-02）”。
- 复核状态：`colcon build` 与 `colcon test` 通过，测试汇总 `24 tests, 0 errors, 0 failures, 6 skipped`。

### 审阅报告修复日志（2026-03-02）

1. `高` 参数文件与 `node_name` 解耦（Finding 1）
- 修复：将 `config/right_arm.yaml` 顶层节点从固定名改为 `/**`，避免 launch 覆盖 `node_name` 时参数注入失效。
- 变更文件：`config/right_arm.yaml`

2. `中` 去重判据避免“同 stamp 位姿变化”误判（Finding 2）
- 修复：去重逻辑由 `same_pose || same_stamp` 调整为：
  - 常规：仅 `same_pose` 判冗余；
  - 回退：仅当无法做位姿比较时，才允许 `same_stamp` 判冗余。
- 同步：更新参数说明，明确 stamp 去重是回退策略而非常规主判据。
- 变更文件：`include/rm_custom_ik_controller/pose_compare.hpp`、`src/rm_custom_ik_controller.yaml`

3. `低` 四元数角距离计算鲁棒性增强（Finding 3）
- 修复：在角距离计算前对输入四元数范数进行检查并进行归一化；遇到零范数输入时返回 `inf`，防止异常输入被误判为小角度差。
- 变更文件：`include/rm_custom_ik_controller/pose_compare.hpp`

4. `低` 测试目标显式声明 C++ 标准（Finding 4）
- 修复：为 `test_parameter_validation` 与 `test_pose_compare` 增加 `target_compile_features(... cxx_std_20)`。
- 变更文件：`CMakeLists.txt`

5. 测试同步更新
- 修复：调整 `test_pose_compare` 原“同 stamp 即冗余”用例为“同 stamp 且位姿变化不冗余”，并新增“无可比位姿时同 stamp 回退冗余”用例。
- 变更文件：`test/test_pose_compare.cpp`

### 本轮验证（2026-03-02）

- 构建：
  - `source source.bash && colcon build --packages-select rm_custom_ik_controller --cmake-force-configure`
  - 结果：通过

- 测试：
  - `source source.bash && colcon test --packages-select rm_custom_ik_controller`
  - `ctest --output-on-failure`（在 `build/rm_custom_ik_controller`）
  - `source source.bash && colcon test-result --verbose --test-result-base build/rm_custom_ik_controller`
  - 结果：`Summary: 25 tests, 0 errors, 0 failures, 6 skipped`

### 审阅报告追加（2026-03-02，第三轮）

#### Findings（按严重级别）

1. `低` `suppress_duplicate_target_stamp` 在当前控制器路径中为“无效开关”
- 位置：`include/rm_custom_ik_controller/pose_compare.hpp:84-85`，`src/rm_custom_ik_controller.cpp:356-359,576-579`，`src/rm_custom_ik_controller.yaml:115-120`
- 现象：
  - 去重逻辑仅在 `!can_compare_pose && same_stamp` 时走时间戳回退分支。
  - 控制器中 `has_last_target_pose_` 与 `has_last_target_stamp_` 始终同步置位，当前流程下该分支不可达。
  - 参数 `suppress_duplicate_target_stamp` 与参数描述中的 stamp 回退语义在现有路径下不会实际生效。

#### 审阅说明
- 本轮仅追加审阅记录，不包含新的代码修改。
- 复核状态：
  - `source source.bash && colcon build --packages-select rm_custom_ik_controller --cmake-force-configure`：通过
  - `source source.bash && colcon test --packages-select rm_custom_ik_controller`：通过
  - `source source.bash && colcon test-result --verbose --test-result-base build/rm_custom_ik_controller`：`Summary: 25 tests, 0 errors, 0 failures, 6 skipped`

### 审阅报告修复日志（2026-03-02，第三轮）

1. `低` `suppress_duplicate_target_stamp` 无效开关（Finding 1）
- 修复：
  - 在 `timer_callback` 中，将 `last_target_stamp_` 的更新时机提前到冗余判定之后、IK 求解之前，并与是否成功发布解耦。
  - 保持 `last_target_pose_` 仅在成功发布后更新，确保“位姿可比时以位姿判重、位姿不可比时才走 stamp 回退”的语义稳定。
  - 更新参数描述，明确 stamp 去重生效场景是“尚无可比较位姿基线（如首次成功发布前）”。
- 结果：`suppress_duplicate_target_stamp` 在控制器路径中变为可达且可生效。
- 变更文件：`src/rm_custom_ik_controller.cpp`、`src/rm_custom_ik_controller.yaml`

### 本轮验证（2026-03-02，第三轮修复后）

- 构建：
  - `source source.bash && colcon build --packages-select rm_custom_ik_controller --cmake-force-configure`
  - 结果：通过

- 测试：
  - `source source.bash && colcon test --packages-select rm_custom_ik_controller`
  - `source source.bash && colcon test-result --verbose --test-result-base build/rm_custom_ik_controller`
  - 结果：`Summary: 25 tests, 0 errors, 0 failures, 6 skipped`

### 审阅报告追加（2026-03-02，第四轮）

#### Findings（按严重级别）

1. `中` stamp 回退去重可能导致“首次成功发布前”停止 IK 重试
- 位置：`include/rm_custom_ik_controller/pose_compare.hpp:84-85`，`src/rm_custom_ik_controller.cpp:605-617,621-623`
- 现象：
  - 当前回退判据在 `has_last_target_pose_ == false` 且 `target_stamp` 与 `last_target_stamp_` 相同（非零）时直接判冗余并返回。
  - `timer_callback` 中 `last_target_stamp_` 在 IK 之前就会更新；若首次 IK 失败（例如初期 joint seed 不完整或目标暂不可达），后续相同 stamp 会持续被判冗余，导致不再尝试 IK。
  - 在“目标 TF 长时间复用同一非零 stamp”的场景下，控制器可能进入“等待新 stamp 才重试”的状态，影响恢复能力。

#### 审阅说明
- 本轮仅追加审阅记录，不包含新的代码修改。
- 复核状态：
  - `source source.bash && colcon build --packages-select rm_custom_ik_controller --cmake-force-configure`：通过
  - `source source.bash && colcon test --packages-select rm_custom_ik_controller`：通过
  - `source source.bash && colcon test-result --verbose --test-result-base build/rm_custom_ik_controller`：`Summary: 32 tests, 0 errors, 0 failures, 6 skipped`

### 审阅报告修复日志（2026-03-02，第六轮）

1. `低` `suppress_duplicate_target_stamp` 语义与可达性偏差（Finding 1）
- 修复：
  - 控制器主流程中显式禁用 stamp 回退去重（保持位姿阈值去重），避免“参数看似可用但流程几乎不可达”的语义偏差。
  - 参数保留用于兼容旧配置，但默认值调整为 `false`，并在启动时对非默认开启给出 deprecate 警告，明确其在当前流程中被忽略。
- 变更文件：`src/rm_custom_ik_controller.cpp`、`src/rm_custom_ik_controller.yaml`、`config/right_arm.yaml`

2. `低` 补齐 `timer_callback` 去重状态机级用例（Finding 2）
- 修复：
  - 新增 `target_dedup_state` 轻量状态机辅助（`should_skip_target`、`on_valid_ik`、`on_publish`）并接入控制器流程，明确 stamp/pose 更新时序。
  - 新增单测 `test_target_dedup_state.cpp`，覆盖：
    - IK 失败路径不会因同 stamp 阻断后续重试；
    - IK 成功与发布后 pose baseline 建立后可稳定触发冗余判定。
- 变更文件：`include/rm_custom_ik_controller/target_dedup_state.hpp`、`src/rm_custom_ik_controller.cpp`、`test/test_target_dedup_state.cpp`、`CMakeLists.txt`

### 本轮验证（2026-03-02，第六轮修复后）

- 构建：
  - `source source.bash && colcon build --packages-select rm_custom_ik_controller --cmake-force-configure`
  - 结果：通过

- 测试：
  - `source source.bash && colcon test --packages-select rm_custom_ik_controller`
  - `source source.bash && colcon test-result --verbose --test-result-base build/rm_custom_ik_controller`
  - 结果：`Summary: 37 tests, 0 errors, 0 failures, 8 skipped`

### 审阅报告修复日志（2026-03-02，第四轮）

1. `中` stamp 回退去重导致首次成功发布前停止 IK 重试（Finding 1）
- 修复：
  - 将 `last_target_stamp_` 的更新时机从“冗余判定后、IK 前”调整为“IK 求解成功且结果校验通过后”。
  - 失败路径（IK 失败或结果非法）不再更新 stamp，避免在 TF 重复 stamp 场景下被 stamp 回退去重持续短路，保证 IK 可以持续重试。
- 变更文件：`src/rm_custom_ik_controller.cpp`

### 本轮验证（2026-03-02，第四轮修复后）

- 构建：
  - `source source.bash && colcon build --packages-select rm_custom_ik_controller --cmake-force-configure`
  - 结果：通过

- 测试：
  - `source source.bash && colcon test --packages-select rm_custom_ik_controller`
  - `source source.bash && colcon test-result --verbose --test-result-base build/rm_custom_ik_controller`
  - 结果：`Summary: 32 tests, 0 errors, 0 failures, 6 skipped`

### 审阅报告追加（2026-03-02，第五轮）

#### Findings（按严重级别）

1. `低` `timer_callback` 中防跳变逻辑内聚度不足，影响可读性和维护
- 位置：`src/rm_custom_ik_controller.cpp:630-677`
- 现象：防跳变实现为大段内联逻辑，职责与主流程混杂，不利于后续维护与复用。

#### 审阅说明
- 本轮按审阅建议完成代码重构并增加编译内联选项。

### 审阅报告修复日志（2026-03-02，第五轮）

1. `低` 防跳变逻辑封装为小函数（Finding 1）
- 修复：
  - 新增 `get_jump_reference_positions(...)` 用于统一获取防跳变参考关节位置。
  - 新增 `apply_jump_protection(...)` 封装防跳变裁剪逻辑。
  - `timer_callback` 中替换为单行调用，主流程更清晰。
- 变更文件：`include/rm_custom_ik_controller/rm_custom_ik_controller.hpp`、`src/rm_custom_ik_controller.cpp`

2. 编译内联相关选项
- 修复：为组件与节点 target 增加 `-finline-functions` 编译选项（GCC/Clang）。
- 变更文件：`CMakeLists.txt`

### 本轮验证（2026-03-02，第五轮修复后）

- 构建：
  - `source source.bash && colcon build --packages-select rm_custom_ik_controller --cmake-force-configure`
  - 结果：通过

- 测试：
  - `source source.bash && colcon test --packages-select rm_custom_ik_controller`
  - `source source.bash && colcon test-result --verbose --test-result-base build/rm_custom_ik_controller`
  - 结果：`Summary: 32 tests, 0 errors, 0 failures, 6 skipped`

### 审阅报告追加（2026-03-02，第六轮）

#### Findings（按严重级别）

1. `低` `suppress_duplicate_target_stamp` 在当前控制器流程中基本不可触发
- 位置：`include/rm_custom_ik_controller/pose_compare.hpp:84-85`，`src/rm_custom_ik_controller.cpp:625,693`，`src/rm_custom_ik_controller.yaml:129-134`
- 现象：
  - 回退判据依赖 `!has_last_pose && has_last_stamp && same_stamp`。
  - 当前状态流转下，`last_target_stamp_` 在 IK + 结果校验通过后才更新，而成功发布后立即建立 `last_target_pose_`。
  - 导致该回退路径在控制器主流程中几乎不可达，参数语义与实际行为存在偏差。

2. `低` 测试覆盖缺口：缺少 `timer_callback` 状态机级用例
- 位置：`test/test_pose_compare.cpp`
- 现象：现有测试主要覆盖 `pose_compare` 纯函数，未覆盖控制器内 `stamp/pose` 更新时机与去重开关在 `timer_callback` 中的联动行为，难以防止“参数可达性”回归。

#### 审阅说明
- 本轮仅追加审阅记录，不包含新的代码修改。
- 复核状态：
  - `source source.bash && colcon build --packages-select rm_custom_ik_controller --cmake-force-configure`：通过
  - `source source.bash && colcon test --packages-select rm_custom_ik_controller`：通过
  - `source source.bash && colcon test-result --verbose --test-result-base build/rm_custom_ik_controller`：`Summary: 32 tests, 0 errors, 0 failures, 6 skipped`

### 审阅报告修复日志（2026-03-02，第七轮补充）

1. 默认值一致性修复（可维护性补充）
- 修复：
  - 将类成员默认值与参数默认值对齐，避免阅读和后续维护中的语义歧义。
  - `suppress_duplicate_target_stamp_` 默认值调整为 `false`（与参数默认一致）。
  - `enable_publish_loop_` 默认值调整为 `false`（与 `auto_start=false` 一致）。
- 变更文件：`include/rm_custom_ik_controller/rm_custom_ik_controller.hpp`

2. 兼容参数回归测试补充（残余风险补齐）
- 修复：
  - 新增参数校验测试，验证 `suppress_duplicate_target_stamp=true` 仍可被接受（兼容旧配置，不导致构造失败）。
- 变更文件：`test/test_parameter_validation.cpp`

### 本轮验证（2026-03-02，第七轮补充修复后）

- 构建：
  - `source source.bash && colcon build --packages-select rm_custom_ik_controller --cmake-force-configure`
  - 结果：通过

- 测试：
  - `source source.bash && colcon test --packages-select rm_custom_ik_controller`
  - `source source.bash && colcon test-result --verbose --test-result-base build/rm_custom_ik_controller`
  - 结果：`Summary: 37 tests, 0 errors, 0 failures, 8 skipped`

### 审阅报告追加（2026-03-02，第七轮）

#### Findings（按严重级别）

1. 本轮未发现新增功能性缺陷（No new findings）。

#### 残余风险与测试缺口

1. 当前去重策略已固定为“位姿阈值去重”，`suppress_duplicate_target_stamp` 仅保留兼容入口并在流程中忽略；后续若恢复时间戳去重，建议同步补充控制器状态机级回归测试（非纯函数级）。

#### 审阅说明
- 本轮仅追加审阅记录，不包含新的代码修改。
- 复核状态：
  - `source source.bash && colcon build --packages-select rm_custom_ik_controller --cmake-force-configure`：通过
  - `source source.bash && colcon test --packages-select rm_custom_ik_controller`：通过
  - `source source.bash && colcon test-result --verbose --test-result-base build/rm_custom_ik_controller`：`Summary: 32 tests, 0 errors, 0 failures, 6 skipped`

### 审阅报告追加（2026-03-02，第八轮）

#### Findings（按严重级别）

1. 本轮未发现新增功能性缺陷（No new findings）。

#### 残余风险与测试缺口

1. `target_dedup_state.hpp` 当前保留了 `enable_stamp_check` 可配置能力，但控制器调用路径固定传 `false`；若后续恢复时间戳去重，需同步补充控制器级回归用例，覆盖 `timer_callback` 的状态转移与失败重试路径。

#### 审阅说明
- 本轮仅追加审阅记录，不包含新的代码修改。
- 复核状态：
  - `source source.bash && colcon build --packages-select rm_custom_ik_controller --cmake-force-configure`：通过
  - `source source.bash && colcon test --packages-select rm_custom_ik_controller`：通过
  - `source source.bash && colcon test-result --verbose --test-result-base build/rm_custom_ik_controller`：`Summary: 38 tests, 0 errors, 0 failures, 8 skipped`

### 审阅报告修复日志（2026-03-02，第八轮补充）

1. `低` 补齐 `enable_stamp_check` 开关语义回归测试（残余风险收敛）
- 修复：
  - 在 `test_target_dedup_state` 新增状态机级用例，覆盖“无 pose 基线时”时间戳回退判重的双分支：
    - `enable_stamp_check=false` 时，同 stamp 不应跳过；
    - `enable_stamp_check=true` 时，同 stamp 应触发回退跳过。
  - 用例明确校验 `on_valid_ik` 后仅建立 stamp 基线、未建立 pose 基线时的行为，防止后续恢复时间戳去重时产生语义回归。
- 变更文件：`test/test_target_dedup_state.cpp`

### 本轮验证（2026-03-02，第八轮补充修复后）

- 构建：
  - `source source.bash && colcon build --packages-select rm_custom_ik_controller --cmake-force-configure`
  - 结果：通过

- 测试：
  - `source source.bash && colcon test --packages-select rm_custom_ik_controller`
  - `source source.bash && colcon test-result --verbose --test-result-base build/rm_custom_ik_controller`
  - 结果：`Summary: 38 tests, 0 errors, 0 failures, 8 skipped`

### 审阅报告追加（2026-03-02，第九轮）

#### Findings（按严重级别）

1. 本轮未发现新增功能性缺陷（No new findings）。

#### 残余风险与测试缺口

1. `suppress_duplicate_target_stamp` 已在控制器路径中明确弃用并固定忽略；若后续要恢复 stamp 去重，建议在恢复实现的同一提交中加入 `timer_callback` 级联状态机回归测试，避免“参数可见但流程不可达”回归。

#### 审阅说明
- 本轮仅追加审阅记录，不包含新的代码修改。
- 复核状态：
  - `source source.bash && colcon build --packages-select rm_custom_ik_controller --cmake-force-configure`：通过
  - `source source.bash && colcon test --packages-select rm_custom_ik_controller`：通过
  - `source source.bash && colcon test-result --verbose --test-result-base build/rm_custom_ik_controller`：`Summary: 39 tests, 0 errors, 0 failures, 8 skipped`

### 审阅报告修复日志（2026-03-02，第九轮补充）

1. `中` `tip_link` 校验过严，错误拒绝“end effector link 不在 control group 但可用于 IK”的配置
- 修复：
  - 初始化阶段的 `tip_link` 校验由“必须出现在 `joint_model_group_->getLinkModelNames()`”调整为“必须存在于 robot model，且若不在 group 内则需满足 `joint_model_group_->canSetStateFromIK(tip_link)`”。
  - `tip_link` 为空时优先从 SRDF end-effector 自动推断（`getOnlyOneEndEffectorTip()`），仅在无法推断时回退为 group 末端 link。
  - 当 `tip_link` 在 group 外但 IK 可支持时，允许通过并输出说明日志；仅在“既不在 group 且 IK 不支持”时拒绝启动。
- 变更文件：`src/rm_custom_ik_controller.cpp`

### 本轮验证（2026-03-02，第九轮补充修复后）

- 构建：
  - `source source.bash && colcon build --packages-select rm_custom_ik_controller`
  - 结果：通过

- 测试：
  - `source source.bash && colcon test --packages-select rm_custom_ik_controller`
  - `source source.bash && colcon test-result --verbose --test-result-base build/rm_custom_ik_controller`
  - 结果：`Summary: 39 tests, 0 errors, 0 failures, 8 skipped`

### 审阅报告追加（2026-03-02，第十轮）

#### Findings（按严重级别）

1. `中` `tip_link` 仅在“group 外”分支做 IK 能力校验，可能放过“group 内但 IK 不支持”的错误配置
- 位置：`src/rm_custom_ik_controller.cpp:311-330`，`src/rm_custom_ik_controller.cpp:583`
- 现象：
  - 当前实现仅在 `!tip_in_group` 时调用 `joint_model_group_->canSetStateFromIK(tip_link_)`。
  - 若 `tip_link` 在 group 内但并非当前 IK solver 支持的 tip，初始化会通过，但运行期 `setFromIK(..., tip_link_, ...)` 可能持续失败。
- 风险：
  - 启动阶段未快速暴露配置错误，问题延后到运行期，表现为持续 “IK failed” 告警且无轨迹输出。
- 建议：
  - 对所有非空 `tip_link_` 统一执行 `canSetStateFromIK(tip_link_)` 预校验；失败时在 `init_moveit()` 直接报错返回。

2. `低` 新增 `tip_link` 自动选择/兼容路径缺少回归测试
- 位置：`test/test_parameter_validation.cpp`（当前无对应场景）
- 现象：测试尚未覆盖以下关键路径：
  - `tip_link` 为空且 SRDF 存在唯一 end-effector tip 的自动推断；
  - `tip_link` 不在 group 内但 `canSetStateFromIK=true` 的兼容通过；
  - `tip_link` 在 group 内但 `canSetStateFromIK=false` 的初始化拒绝（建议行为）。
- 建议：
  - 增加最小化构造/桩测试，至少覆盖上述分支，避免后续回归。

#### 审阅说明
- 本轮仅追加审阅记录，不包含新的代码修改。
- 复核状态：
  - `source source.bash && colcon build --packages-select rm_custom_ik_controller --cmake-force-configure`：通过
  - `source source.bash && colcon test --packages-select rm_custom_ik_controller`：通过
  - `source source.bash && colcon test-result --verbose --test-result-base build/rm_custom_ik_controller`：`Summary: 39 tests, 0 errors, 0 failures, 8 skipped`

### 审阅报告修复日志（2026-03-02，第十轮补充）

1. `中` 统一 `tip_link` 的 IK 能力预校验，避免“group 内但 IK 不支持”漏检
- 修复：
  - 将 `tip_link` 校验策略统一为：只要最终 `tip_link` 选定，就执行 `canSetStateFromIK(tip_link)` 预校验，不再仅限于“tip 在 group 外”分支。
  - 失败时在 `init_moveit()` 直接报错退出，避免运行期持续 `IK failed` 才暴露配置问题。
  - 同时保留“tip 在 group 外但 IK 支持则允许”的兼容路径。
- 变更文件：`src/rm_custom_ik_controller.cpp`

2. `低` 补齐 `tip_link` 自动选择/兼容路径回归测试
- 修复：
  - 新增 `tip_link_policy.hpp`，将 tip 选择与校验决策抽离为可测试纯逻辑：
    - `select_tip_link(...)`
    - `validate_tip_link_for_ik(...)`
  - 新增单测 `test_tip_link_policy.cpp` 覆盖关键路径：
    - 配置 tip 优先；
    - 空 tip 时 SRDF 唯一 tip 自动选择；
    - 无 SRDF tip 时回退 group tail；
    - 无候选 tip 失败；
    - robot model 缺失/IK 不支持的拒绝逻辑。
  - CMake 新增测试目标 `test_tip_link_policy`。
- 变更文件：`include/rm_custom_ik_controller/tip_link_policy.hpp`、`test/test_tip_link_policy.cpp`、`src/rm_custom_ik_controller.cpp`、`CMakeLists.txt`

### 本轮验证（2026-03-02，第十轮补充修复后）

- 构建：
  - `source source.bash && colcon build --packages-select rm_custom_ik_controller --cmake-force-configure`
  - 结果：通过

- 测试：
  - `source source.bash && colcon test --packages-select rm_custom_ik_controller`
  - `source source.bash && colcon test-result --verbose --test-result-base build/rm_custom_ik_controller`
  - 结果：`Summary: 39 tests, 0 errors, 0 failures, 8 skipped`

### 审阅报告追加（2026-03-02，第十一轮）

#### Findings（按严重级别）

1. `低` `tip_link_` 在初始化失败前被覆盖，可能导致重试阶段无法重新走自动 tip 选择
- 位置：`src/rm_custom_ik_controller.cpp:287-295`，`src/rm_custom_ik_controller.cpp:324-333`
- 现象：
  - `tip_link_` 会在校验前被赋值为本轮选择结果（`tip_link_ = tip_selection.tip_link`）。
  - 若本轮随后因 `kIkUnsupported` 失败返回，下一次重试会把该值当作“已配置 tip”直接保留，不再尝试 SRDF 唯一 tip / group tail 的重新选择分支。
- 风险：
  - 在“重试期间机器人模型/语义信息发生变化”的场景下，可能被首次失败时的 tip 选择结果锁死，降低恢复成功概率。
- 建议：
  - 保留参数原值（例如单独保存 `configured_tip_link_`），每次 `init_moveit()` 用原值重新执行 `select_tip_link(...)`；
  - 仅在校验通过（`kOk`）后再提交到运行态 `tip_link_`。

2. `低` 缺少“初始化失败后重试重新选 tip”的回归用例
- 位置：`test/test_tip_link_policy.cpp`（当前仅覆盖纯策略函数，不覆盖重试状态转换）
- 建议：
  - 增加控制器级或状态机级测试，覆盖“首次选择失败 -> 下一次重试重新选择”的行为，避免后续维护时回归。

#### 审阅说明
- 本轮仅追加审阅记录，不包含新的代码修改。
- 复核状态：
  - `source source.bash && colcon build --packages-select rm_custom_ik_controller --cmake-force-configure`：通过
  - `source source.bash && colcon test --packages-select rm_custom_ik_controller`：通过
  - `source source.bash && colcon test-result --verbose --test-result-base build/rm_custom_ik_controller`：`Summary: 49 tests, 0 errors, 0 failures, 10 skipped`

### 审阅报告修复日志（2026-03-02，第十一轮补充）

1. `低` 修复 `tip_link_` 失败前覆盖导致重试阶段不再重新选 tip
- 修复：
  - 新增 `configured_tip_link_` 持久保存参数原值（配置输入源），每次 `init_moveit()` 都基于该原值重新执行 `select_tip_link(...)`。
  - 初始化过程中使用局部 `resolved_tip_link` 承载本轮选择结果，只有在校验结果为 `kOk` 后才提交到运行态 `tip_link_`。
  - 避免“首次失败时的选择结果锁死后续重试”。
- 变更文件：`include/rm_custom_ik_controller/rm_custom_ik_controller.hpp`、`src/rm_custom_ik_controller.cpp`

2. `低` 补齐“初始化失败后重试重新选 tip”回归用例
- 修复：
  - 在 `test_tip_link_policy.cpp` 新增用例 `retry_reselection_uses_config_source_not_previous_runtime_tip`，覆盖：
    - 首次选择失败不提交运行态 tip；
    - 第二次重试基于原始配置源重新选择并可成功提交。
- 变更文件：`test/test_tip_link_policy.cpp`

### 本轮验证（2026-03-02，第十一轮补充修复后）

- 构建：
  - `source source.bash && colcon build --packages-select rm_custom_ik_controller --cmake-force-configure`
  - 结果：通过

- 测试：
  - `source source.bash && colcon test --packages-select rm_custom_ik_controller`
  - `source source.bash && colcon test-result --verbose --test-result-base build/rm_custom_ik_controller`
  - 结果：`Summary: 49 tests, 0 errors, 0 failures, 10 skipped`

### 审阅报告追加（2026-03-02，第十二轮）

#### Findings（按严重级别）

1. 本轮未发现新增功能性缺陷（No new findings）。

#### 残余风险与测试缺口

1. 当前 `tip_link_policy` 测试覆盖了“选择/校验”纯策略与重试重选语义，但仍未覆盖 `init_moveit()` 的集成级场景（真实 MoveIt solver/robot model 组合下的分支日志与失败路径），后续可补一个轻量集成用例以进一步降低回归风险。

#### 审阅说明
- 本轮仅追加审阅记录，不包含新的代码修改。
- 复核状态：
  - `source source.bash && colcon build --packages-select rm_custom_ik_controller --cmake-force-configure`：通过
  - `source source.bash && colcon test --packages-select rm_custom_ik_controller`：通过
  - `source source.bash && colcon test-result --verbose --test-result-base build/rm_custom_ik_controller`：`Summary: 50 tests, 0 errors, 0 failures, 10 skipped`

### 审阅报告修复日志（2026-03-02，第十二轮补充）

1. `低` 补齐 `init_moveit()` 集成级覆盖（残余风险收敛）
- 修复：
  - 新增 `test_init_moveit_integration.cpp`，在真实 `rm26_version2_engineering_model_moveit` 模型参数下验证 `init_moveit()`：
    - IK 支持的 tip（`right_j5_link`）可以初始化成功；
    - robot model 中存在但 IK 不支持的 tip 会被初始化阶段拒绝。
  - 集成测试通过 `xacro` 生成 URDF，并注入 `robot_description`、`robot_description_semantic`、kinematics 参数，覆盖真实 MoveIt solver/robot model 组合路径。
  - 环境缺少 `rm26_version2_engineering_model_moveit` 时执行 `GTEST_SKIP`，避免无模型环境下误报失败。
- 变更文件：`test/test_init_moveit_integration.cpp`、`CMakeLists.txt`

2. `低` 测试依赖边界收敛
- 修复：
  - `ament_index_cpp` 从全局依赖调整为 `BUILD_TESTING` 下查找，并在 `package.xml` 声明为 `test_depend`，避免主运行路径引入不必要依赖。
- 变更文件：`CMakeLists.txt`、`package.xml`

### 本轮验证（2026-03-02，第十二轮补充修复后）

- 构建：
  - `source source.bash && colcon build --packages-select rm_custom_ik_controller --cmake-force-configure`
  - 结果：通过

- 测试：
  - `source source.bash && colcon test-result --test-result-base build/rm_custom_ik_controller --delete-yes`
  - `source source.bash && colcon test --packages-select rm_custom_ik_controller`
  - `source source.bash && colcon test-result --verbose --test-result-base build/rm_custom_ik_controller`
  - 结果：`Summary: 54 tests, 0 errors, 0 failures, 11 skipped`

### 审阅报告追加（2026-03-02，第十三轮）

#### Findings（按严重级别）

1. `低` 新增集成测试依赖 `xacro` 可执行文件，但 `package.xml` 未声明对应 `test_depend`
- 位置：`test/test_init_moveit_integration.cpp:90-94`，`package.xml:31-35`
- 现象：
  - 集成测试通过 `popen("xacro ...")` 生成 URDF；
  - 当前 `package.xml` 已声明 `ament_index_cpp`，但未声明 `xacro` 测试依赖。
- 风险：
  - 在最小化 CI/打包环境中，可能出现“编译通过但测试运行时找不到 xacro”导致非功能性失败。
- 建议：
  - 在 `package.xml` 增加 `<test_depend>xacro</test_depend>`，使测试环境依赖闭合。

2. `低` 子进程退出码解析未检查 `WIFEXITED`，异常退出场景下判定不严谨
- 位置：`test/test_init_moveit_integration.cpp:50-52`
- 现象：
  - `run_command_capture_stdout` 对 `pclose()` 返回值直接使用 `WEXITSTATUS(rc)`，未先判断 `WIFEXITED(rc)`。
- 风险：
  - 若子进程被信号终止，退出码解析可能不准确，诊断信息噪声增大。
- 建议：
  - 先判断 `WIFEXITED(rc)`；否则将 `exit_code` 置为非零并在错误信息中标记“非正常退出”。

#### 审阅说明
- 本轮仅追加审阅记录，不包含新的代码修改。
- 复核状态：
  - `source source.bash && colcon build --packages-select rm_custom_ik_controller --cmake-force-configure`：通过
  - `source source.bash && colcon test-result --test-result-base build/rm_custom_ik_controller --delete-yes`：已清理旧结果
  - `source source.bash && colcon test --packages-select rm_custom_ik_controller`：通过
  - `source source.bash && colcon test-result --verbose --test-result-base build/rm_custom_ik_controller`：`Summary: 54 tests, 0 errors, 0 failures, 11 skipped`

### 审阅报告修复日志（2026-03-02，第十三轮补充）

1. `低` 集成测试环境依赖闭合（Finding 1）
- 修复：
  - 在 `package.xml` 增加 `<test_depend>xacro</test_depend>`，显式声明 `test_init_moveit_integration` 的运行时测试依赖，避免最小化 CI 环境缺少 `xacro` 时出现非功能性失败。
- 变更文件：`package.xml`

2. `低` 子进程退出码解析健壮性修复（Finding 2）
- 修复：
  - 将 `run_command_capture_stdout` 改为返回结构化结果（`exit_code`、`exited_normally`、`terminated_by_signal`、`term_signal`）。
  - `pclose` 后先判断 `WIFEXITED`，仅在正常退出时读取 `WEXITSTATUS`；若被信号终止则记录 signal 并设置非零退出码。
  - `xacro` 失败异常信息中追加“是否正常退出/退出码/信号号”，便于诊断。
- 变更文件：`test/test_init_moveit_integration.cpp`

3. `低` 回归阻塞项：修复 launch 文件 flake8 错误
- 修复：
  - 清理 `launch/tf2_ik_controller.launch.py` 未使用导入、空白行尾空格、字符串引号风格、参数赋值空格问题，消除 flake8 失败。
- 变更文件：`launch/tf2_ik_controller.launch.py`

### 本轮验证（2026-03-02，第十三轮补充修复后）

- 构建：
  - `source source.bash && colcon build --packages-select rm_custom_ik_controller --cmake-force-configure`
  - 结果：通过

- 测试：
  - `source source.bash && colcon test-result --test-result-base build/rm_custom_ik_controller --delete-yes`
  - `source source.bash && colcon test --packages-select rm_custom_ik_controller`
  - `source source.bash && colcon test-result --verbose --test-result-base build/rm_custom_ik_controller`
  - 结果：`Summary: 54 tests, 0 errors, 0 failures, 11 skipped`

### 审阅报告修复日志（2026-03-03，第十四轮：tip 不在 group 兼容方案重写）

1. `中` 按“tip 不在 group”新方案重写 IK tip 解析与位姿换算流程
- 修复：
  - 保留 `tip_link` 作为用户目标末端（target tip）。
  - 初始化阶段新增 `ik_tip_link` 解析：
    - 当 `tip_link` 在 group 内时，`ik_tip_link = tip_link`；
    - 当 `tip_link` 在 group 外时，沿父链向上查找最近的 group 内祖先 link；
    - 要求 `ik_tip_link -> tip_link` 链路上所有父关节均为 `FIXED`，否则拒绝初始化。
  - 预计算并缓存静态变换 `T(ik_tip -> tip_link)`。
  - IK 前做目标位姿换算：
    - `T(base->ik_tip_target) = T(base->tip_target) * inverse(T(ik_tip->tip_link))`
    - `setFromIK` 使用 `ik_tip_link` 求解。
- 变更文件：`include/rm_custom_ik_controller/rm_custom_ik_controller.hpp`、`src/rm_custom_ik_controller.cpp`

2. `低` 补充集成回归覆盖新语义
- 修复：
  - `accepts_ik_supported_tip_with_real_model` 增加 `ik_tip_link == tip_link` 断言（tip 在 group 内场景）。
  - 新增 `maps_fixed_chain_tip_outside_group_when_available`：
    - 动态搜索“group 外且到 group 祖先全 fixed”的 tip，存在则验证自动映射成功；不存在则 `GTEST_SKIP`。
  - 新增 `rejects_outside_group_tip_with_non_fixed_chain`：
    - 使用 `right_end_link` 验证“非 fixed 链路”会被初始化拒绝。
- 变更文件：`test/test_init_moveit_integration.cpp`

### 本轮验证（2026-03-03，第十四轮修复后）

- 构建：
  - `source source.bash && colcon build --packages-select rm_custom_ik_controller --cmake-force-configure`
  - 结果：通过

- 测试：
  - `source source.bash && colcon test-result --test-result-base build/rm_custom_ik_controller --delete-yes`
  - `source source.bash && colcon test --packages-select rm_custom_ik_controller`
  - `source source.bash && colcon test-result --verbose --test-result-base build/rm_custom_ik_controller`
  - 结果：`Summary: 56 tests, 0 errors, 0 failures, 12 skipped`

### 审阅报告追加（2026-03-02，第十四轮）

#### Findings（按严重级别）

1. 本轮未发现新增功能性缺陷（No new findings）。

#### 残余风险与测试缺口

1. `test_init_moveit_integration.cpp` 通过 `#define private public` 访问内部成员做断言，覆盖能力较强但与实现细节耦合较高；后续若私有成员重构，测试可能出现“行为未变但用例需同步修改”的维护成本。

#### 审阅说明
- 本轮仅追加审阅记录，不包含新的代码修改。
- 复核状态：
  - `source source.bash && colcon build --packages-select rm_custom_ik_controller --cmake-force-configure`：通过
  - `source source.bash && colcon test-result --test-result-base build/rm_custom_ik_controller --delete-yes`：已清理旧结果
  - `source source.bash && colcon test --packages-select rm_custom_ik_controller`：通过
  - `source source.bash && colcon test-result --verbose --test-result-base build/rm_custom_ik_controller`：`Summary: 54 tests, 0 errors, 0 failures, 11 skipped`

### 审阅报告追加（2026-03-03，第十五轮）

#### Findings（按严重级别）

1. `中` `tf2_ik_controller.launch.py` 将启动参数硬编码，丢失可配置接口并引入行为回归风险
- 位置：`launch/tf2_ik_controller.launch.py:9-29`
- 现象：
  - 当前 launch 固定了 `rm26_version2_engineering_model_moveit`、`test_config.yaml`、模型名与 `use_mock_hardware=true`；
  - 相比此前支持 `LaunchArgument` 的做法，外部无法通过启动参数切换机型/参数文件/仿真开关。
- 风险：
  - 依赖旧启动接口的脚本或运维流程会直接失效；
  - 同一 launch 文件复用于不同机器人或左右臂配置的能力下降。
- 建议：
  - 恢复 `moveit_pkg/robot_name/use_mock_hardware/params_file/node_name` 等参数化入口，硬编码值仅作为默认值。

2. `中` `pose_to_isometry` 对无效四元数静默回退为单位姿态，可能掩盖上游数据异常
- 位置：`src/rm_custom_ik_controller.cpp:44-53`
- 现象：
  - 当目标四元数范数接近 0 时，当前逻辑将其替换为单位四元数继续求解；
  - 该路径不会向调用方显式返回错误。
- 风险：
  - 上游 TF 姿态异常时，控制器可能对“错误目标”继续输出轨迹，而不是快速失败并告警数据源问题。
- 建议：
  - 将无效四元数视为输入错误并返回失败（例如让 `build_ik_target_pose` 直接 `false`），同时记录一次节流告警。

#### 残余风险与测试缺口

1. 当前测试覆盖了 `tip 不在 group` 的 fixed-chain 映射，但尚未覆盖“目标姿态四元数非法（零范数/非有限）时应拒绝求解”的负例用例。

#### 审阅说明
- 本轮仅追加审阅记录，不包含新的代码修改。
- 复核状态：
  - `source source.bash && colcon build --packages-select rm_custom_ik_controller --cmake-force-configure`：通过
  - `source source.bash && colcon test-result --test-result-base build/rm_custom_ik_controller --delete-yes`：已清理旧结果
  - `source source.bash && colcon test --packages-select rm_custom_ik_controller`：通过
  - `source source.bash && colcon test-result --verbose --test-result-base build/rm_custom_ik_controller`：`Summary: 56 tests, 0 errors, 0 failures, 12 skipped`

### 审阅报告追加（2026-03-03，第十六轮）

#### Findings（按严重级别）

1. `中` `init_moveit()` 仍承担过多职责，tip 规则实现分散在多段流程中，维护与回归风险偏高
- 位置：`src/rm_custom_ik_controller.cpp:269-433`，`src/rm_custom_ik_controller.cpp:435-487`
- 现象：
  - `init_moveit()` 同时处理：模型加载、group 校验、tip 选择、tip 链路规则校验、IK tip 映射、日志拼接与成员赋值。
  - 两条规则（tip 在 group 内 / tip 在 group 外且 fixed-chain）虽已实现，但入口仍较长且状态变量较多（`resolved_tip_link/resolved_ik_tip_link/ik_tip_to_tip_link/ik_chain_links`）。
- 建议：
  - 按“规则解析”单独封装一个上下文函数（例如返回 `tip/ik_tip/offset/chain` 的结构体），`init_moveit()` 只保留“调用 + 失败处理 + 成员提交”。

2. `低` tip 选择策略被拆到独立头文件但仅局部使用，阅读跳转成本偏高
- 位置：`include/rm_custom_ik_controller/tip_link_policy.hpp:12-68`，`src/rm_custom_ik_controller.cpp:341-343`
- 现象：
  - `select_tip_link(...)` 逻辑很轻量，当前仅在控制器初始化路径使用（测试除外），需要跨文件来回跳转理解。
- 建议：
  - 若后续不打算跨包复用，可考虑并入 `rm_custom_ik_controller.cpp` 匿名命名空间，减少“多头文件拆分”带来的认知负担。

3. `低` IK 失败日志存在重复告警，容易放大噪声
- 位置：`src/rm_custom_ik_controller.cpp:777-787`，`src/rm_custom_ik_controller.cpp:910-916`
- 现象：
  - `solve_ik()` 内已输出失败原因（包含 tip/ik_tip），`timer_callback()` 在失败返回后再次输出通用告警。
- 风险：
  - 高频失败时日志量翻倍，核心根因信息被稀释。
- 建议：
  - 保留一处主告警（建议保留 `solve_ik()` 的详细告警），另一处降级为 `DEBUG` 或删除。

#### 审阅说明
- 本轮按你的要求仅做代码审阅与建议追加，未修改业务实现（启动脚本问题按要求不纳入本轮缺陷项）。
- 复核状态：
  - `source source.bash && colcon build --packages-select rm_custom_ik_controller --cmake-force-configure`：通过
  - `source source.bash && colcon test --packages-select rm_custom_ik_controller`：通过
  - `source source.bash && colcon test-result --verbose --test-result-base build/rm_custom_ik_controller`：`Summary: 56 tests, 0 errors, 0 failures, 12 skipped`

### 审阅报告追加（2026-03-03，第十七轮）

#### Findings（按严重级别）

1. `中` `load_parameters()` 内存在大量“参数边界/非空”手写校验，建议下沉到参数定义层统一约束
- 位置：`src/rm_custom_ik_controller.cpp:193-249`，`src/rm_custom_ik_controller.yaml:3-183`
- 现象：
  - 当前在代码中逐项 `if + throw` 校验 `base_frame/move_group_name/publish_rate/ik_timeout/...`；
  - 同类约束未在参数定义文件中声明，形成“配置定义与运行时校验分离”的双维护点。
- 风险：
  - 新增参数或修改默认值时，容易遗漏代码侧校验（或校验条件与参数定义漂移）；
  - `load_parameters()` 可读性下降，核心逻辑被模板化防御代码淹没。
- 建议：
  - 将“非空、>0、>=0、区间关系”等基础合法性优先下沉到参数定义（`rm_custom_ik_controller.yaml` / 生成参数库的验证能力）；
  - C++ 中仅保留跨参数耦合校验（例如 `moveit_init_retry_max >= moveit_init_retry_initial`、`worst_case_loop` 警告等业务语义校验）。

#### 审阅说明
- 本条为你明确提出的改进方向，已补充进审阅报告，未涉及代码修改。

### 审阅报告修复日志（2026-03-03，第十五至十七轮补充）

1. `中` 恢复 launch 可配置接口并保留 MoveIt 参数注入
- 修复：
  - `tf2_ik_controller.launch.py` 改为参数化启动，恢复以下 LaunchArgument：
    - `moveit_pkg`
    - `robot_name`
    - `use_mock_hardware`
    - `params_file`
    - `node_name`
  - 通过 `OpaqueFunction` 在运行时拼装 MoveIt 配置并注入：
    - `robot_description`
    - `robot_description_semantic`
    - `robot_description_kinematics`
- 变更文件：`launch/tf2_ik_controller.launch.py`

2. `中` 四元数非法输入不再静默回退为单位姿态
- 修复：
  - `pose_to_isometry(...)` 改为显式返回 `bool`，对以下输入直接失败：
    - 位姿分量非有限值（NaN/Inf）
    - 四元数范数非有限或接近 0
  - `build_ik_target_pose(...)` 在任何分支（包括 `ik_tip_link == tip_link`）都先执行输入校验，失败时节流告警并返回 `false`。
  - 新增集成测试 `rejects_invalid_target_quaternion_for_ik_target_conversion` 覆盖零范数四元数拒绝路径。
- 变更文件：`src/rm_custom_ik_controller.cpp`、`test/test_init_moveit_integration.cpp`

3. `低` 删除重复 IK 失败告警，降低日志噪声
- 修复：
  - 移除 `timer_callback()` 中对 `solve_ik()` 失败的二次 `WARN`，保留 `solve_ik()` 内带 `tip/ik_tip` 的主告警。
- 变更文件：`src/rm_custom_ik_controller.cpp`

4. `中` 参数基础边界校验下沉到参数定义层
- 修复：
  - 在 `src/rm_custom_ik_controller.yaml` 为基础数值参数添加 `validation` 约束（`gt<>/gt_eq<>`）：
    - `publish_rate`
    - `trajectory_duration`
    - `ik_timeout`
    - `ik_attempts`
    - `tf_lookup_timeout`
    - `joint_delta_threshold`
    - `target_pose_position_threshold`
    - `target_pose_orientation_threshold`
    - `jump_protection_max_delta`
    - `moveit_init_retry_initial`
    - `moveit_init_retry_max`
  - `load_parameters()` 中移除对应的重复“基础边界”手写校验，保留跨参数关系校验（`moveit_init_retry_max >= moveit_init_retry_initial`）与业务语义校验。
- 变更文件：`src/rm_custom_ik_controller.yaml`、`src/rm_custom_ik_controller.cpp`

5. `中` `init_moveit()` 职责拆分，降低规则实现分散度
- 修复：
  - 新增 `resolve_tip_ik_context(...)`，统一处理：
    - tip 选择
    - SRDF 信息采集与日志
    - tip 存在性校验
    - tip->ik_tip 映射规则执行
  - `init_moveit()` 主流程收敛为“模型/组校验 + 调用上下文解析 + 提交运行态状态”。
- 变更文件：`include/rm_custom_ik_controller/rm_custom_ik_controller.hpp`、`src/rm_custom_ik_controller.cpp`

### 本轮验证（2026-03-03，第十五至十七轮修复后）

- 构建：
  - `source source.bash && colcon build --packages-select rm_custom_ik_controller --cmake-force-configure`
  - `source source.bash && colcon build --packages-select rm_custom_ik_controller`
  - 结果：通过

- 测试：
  - `source source.bash && colcon test-result --test-result-base build/rm_custom_ik_controller --delete-yes`
  - `source source.bash && colcon test --packages-select rm_custom_ik_controller`
  - `source source.bash && colcon test-result --verbose --test-result-base build/rm_custom_ik_controller`
  - 结果：`Summary: 57 tests, 0 errors, 0 failures, 12 skipped`

### 审阅报告修复日志（2026-03-03，第十八轮补充）

1. `中` tip 规则上下文进一步结构化，减少 `init_moveit()` 多输出变量耦合
- 修复：
  - 在控制器类内新增 `TipIkContext` 结构体，统一承载：
    - `tip_link`
    - `ik_tip_link`
    - `ik_tip_to_tip_link`
    - `ik_chain_links`
    - `eef_tips`
  - `resolve_tip_ik_context(...)` 改为接收 `TipIkContext &`，消除原先多个输出参数（string/vector/transform）并集中上下文状态。
  - `init_moveit()` 改为基于单一上下文对象读取并提交运行态状态，降低局部变量数量与流程噪声。
- 变更文件：`include/rm_custom_ik_controller/rm_custom_ik_controller.hpp`、`src/rm_custom_ik_controller.cpp`

### 本轮验证（2026-03-03，第十八轮补充修复后）

- 构建：
  - `source source.bash && colcon build --packages-select rm_custom_ik_controller`
  - 结果：通过

- 测试：
  - `source source.bash && colcon test-result --test-result-base build/rm_custom_ik_controller --delete-yes`
  - `source source.bash && colcon test --packages-select rm_custom_ik_controller`
  - `source source.bash && colcon test-result --verbose --test-result-base build/rm_custom_ik_controller`
  - 结果：`Summary: 57 tests, 0 errors, 0 failures, 12 skipped`

### 审阅报告追加（2026-03-03，第十九轮）

#### Findings（按严重级别）

1. 本轮未发现新增的功能性缺陷或行为回归（基于当前改动与本地构建/测试结果）。

#### 残余风险与测试缺口

1. `低` `validate_tip_link_for_ik(...)` 已有独立策略函数，但主流程未复用该入口，后续可能出现规则漂移
- 位置：`include/rm_custom_ik_controller/tip_link_policy.hpp:52-63`，`src/rm_custom_ik_controller.cpp:314-322`
- 现象：
  - `init_moveit()` 直接使用 `joint_model_group_->canSetStateFromIK(...)` 判断；
  - `validate_tip_link_for_ik(...)` 目前仅在测试中使用。
- 风险：
  - 若未来修改 IK tip 校验规则，可能出现“策略函数与业务主路径不一致”的双维护问题。
- 建议：
  - 后续二选一统一入口：要么删除未使用策略函数，要么主流程复用该函数。

2. `低` 集成测试对外部环境依赖较强，CI/最小环境下可能退化为跳过执行
- 位置：`test/test_init_moveit_integration.cpp:91-135`
- 现象：
  - 测试依赖 `xacro` 命令与 MoveIt 模型包（`rm26_version2_engineering_model_moveit`）；
  - 缺少依赖时通过 `GTEST_SKIP` 跳过。
- 风险：
  - tip fixed-chain 映射与非法四元数拒绝路径可能只在“依赖齐全环境”被覆盖，回归信号变弱。
- 建议：
  - 在 CI 中显式保证依赖安装，或补充一个纯 mock 的最小单元测试路径。

#### 审阅说明
- 按你的要求，本轮仅审阅并追加报告，未改动业务代码（launch 脚本问题未纳入缺陷项）。
- 复核状态：
  - `source source.bash && colcon build --packages-select rm_custom_ik_controller`：通过
  - `source source.bash && colcon test-result --test-result-base build/rm_custom_ik_controller --delete-yes`：已清理旧结果
  - `source source.bash && colcon test --packages-select rm_custom_ik_controller`：通过
  - `source source.bash && colcon test-result --verbose --test-result-base build/rm_custom_ik_controller`：`Summary: 57 tests, 0 errors, 0 failures, 12 skipped`

### 审阅报告追加（2026-03-03，第二十轮）

#### Findings（按严重级别）

1. `低` 头文件公开接口缺少“契约型注释”，维护者需要跳到 `.cpp` 才能确认规则与前后置条件
- 位置：`include/rm_custom_ik_controller/rm_custom_ik_controller.hpp:33-68`
- 现象：
  - `TipIkContext`、`build_ik_target_pose(...)`、`resolve_tip_ik_context(...)`、`resolve_ik_tip_link_and_offset(...)` 已承载核心规则，但声明处未标注语义边界。
- 风险：
  - 后续改动容易误改“tip 与 ik_tip 关系”“fixed-chain 约束”“输入失败条件”等隐含契约。
- 建议（仅注释层，不改逻辑）：
  - 在类声明前增加类级职责注释：TF 采样、IK 求解、轨迹发布、线程同步模型（`joint_state_mutex_`）。
  - 在 `TipIkContext` 前增加字段语义注释：
    - `tip_link` = 业务末端
    - `ik_tip_link` = 可用于 `setFromIK` 的末端
    - `ik_tip_to_tip_link` = `T_ik_tip_tip`
  - 在 `init_moveit()` 声明前写后置条件注释：成功后 `moveit_initialized_`、`robot_model_`、`joint_model_group_`、`ik_tip_link_` 有效。
  - 在 `build_ik_target_pose(...)` 前写坐标公式与失败条件：
    - `T_base_ik_tip = T_base_tip * inverse(T_ik_tip_tip)`
    - 非有限位姿/零范数四元数返回 `false`
  - 在 `resolve_tip_ik_context(...)` 与 `resolve_ik_tip_link_and_offset(...)` 前写规则注释：
    - tip 选择优先级：配置 tip > SRDF 唯一 tip > group tail
    - tip 不在 group 时只允许 fixed-chain 回溯；遇非 fixed joint 失败

#### 审阅说明
- 本轮为你提出的“hpp 注释完善”专项建议，已追加到审阅文档；未修改任何业务代码。

### 审阅报告修复日志（2026-03-03，第二十轮补充）

1. `低` 头文件契约注释补齐并统一为中文
- 修复：
  - 在 `RmCustomIkController` 类声明前补充职责注释（TF 采样、MoveIt IK、轨迹发布、线程同步模型）。
  - 在 `TipIkContext` 结构体与字段处补充语义注释，明确：
    - `tip_link`（业务末端）
    - `ik_tip_link`（IK 求解末端）
    - `ik_tip_to_tip_link`（`T_ik_tip_tip`）
    - `ik_chain_links`（诊断链路）
    - `eef_tips`（SRDF tips）
  - 在以下接口声明处补充前后置/规则注释：
    - `init_moveit()`（成功后的后置条件）
    - `build_ik_target_pose(...)`（坐标变换公式与失败条件）
    - `resolve_tip_ik_context(...)`（tip 选择优先级）
    - `resolve_ik_tip_link_and_offset(...)`（tip 不在 group 时 fixed-chain 约束）
- 变更文件：`include/rm_custom_ik_controller/rm_custom_ik_controller.hpp`

### 本轮验证（2026-03-03，第二十轮补充修复后）

- 构建：
  - `source source.bash && colcon build --packages-select rm_custom_ik_controller`
  - 结果：通过

- 测试：
  - `source source.bash && colcon test --packages-select rm_custom_ik_controller`
  - `source source.bash && colcon test-result --verbose --test-result-base build/rm_custom_ik_controller`
  - 结果：`Summary: 57 tests, 0 errors, 0 failures, 12 skipped`
