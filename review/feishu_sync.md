# 飞书同步记录

同步时间：2026-06-10（Asia/Shanghai）

## 目标

- 本地目录：`D:\Code\rm26_upper_control_opensource_report`
- 本地文件：`report/README.md`，`report/01_*.md` 到 `report/10_*.md`
- 飞书路径：队务 > RM26 > 车组/技术组文档 > 工程 > RM26工程机器人上位机开源报告
- 同步策略：不合并章节；README 作为根节点索引页；01-10 各自作为根节点下独立子页面。

## lark-cli doctor

命令：`lark-cli doctor`

结果：通过。

- cli_version: `1.0.50`
- cli_update: `1.0.50 (up to date)`
- config_file: `config.json found`
- app_resolved: `app: cli_aaa2a8c910385cbd (feishu)`
- bot_identity: ready
- user_identity: ready
- identity_ready: at least one identity is available
- endpoint_open: `https://open.feishu.cn reachable`
- endpoint_mcp: `https://mcp.feishu.cn/mcp reachable`
- workspace: `local`

本次所有飞书操作均显式使用 `--as user`。

## Skill 读取

已按要求读取：

- `C:\Users\18384\.agents\skills\lark-shared\SKILL.md`
- `C:\Users\18384\.agents\skills\lark-wiki\SKILL.md`
- `C:\Users\18384\.agents\skills\lark-doc\SKILL.md`
- `C:\Users\18384\.agents\skills\lark-markdown\SKILL.md`
- `C:\Users\18384\.agents\skills\lark-drive\SKILL.md`
- `lark-cli skills read lark-doc references/lark-doc-create.md`
- `lark-cli skills read lark-doc references/lark-doc-fetch.md`
- `lark-cli skills read lark-doc references/lark-doc-update.md`
- `lark-cli skills read lark-doc references/lark-doc-md.md`

## 路径定位

命令：

```powershell
lark-cli drive +search --as user --query "RM26工程机器人上位机开源报告" --only-title --format json
lark-cli drive +inspect --as user --url "https://zanpw3z2hb6.feishu.cn/wiki/Qpa1w1uBCiIVlnkQEqCcXtaHnmd" --format json
```

定位结果：

- 根节点标题：`RM26工程机器人上位机开源报告`
- 根节点 wiki URL：`https://zanpw3z2hb6.feishu.cn/wiki/Qpa1w1uBCiIVlnkQEqCcXtaHnmd`
- space_id：`7361362070174498820`
- root node_token：`Qpa1w1uBCiIVlnkQEqCcXtaHnmd`
- root obj_type：`docx`
- root obj_token / doc token：`DsPFdsuV7ob6GYxCXk3cZRk9nKg`
- root doc URL：`https://www.feishu.cn/docx/DsPFdsuV7ob6GYxCXk3cZRk9nKg`

备注：`lark-cli wiki +node-get --as user --node-token Qpa1w1uBCiIVlnkQEqCcXtaHnmd` 对该 raw token 返回 validation，要求 `--obj-type` 或 typed URL；本次使用 `drive +inspect` 成功完成 wiki 解包。初次 `wiki +node-list` 显示根节点下无子节点，随后创建 10 个子页面。

## 创建与覆盖结果

根节点 README 覆盖命令：

```powershell
lark-cli docs +update --as user --api-version v2 --doc DsPFdsuV7ob6GYxCXk3cZRk9nKg --command overwrite --doc-format markdown --content @report/README.md --format json
```

结果：success，revision_id `4`，warnings `[]`。

子节点均通过以下模式创建并覆盖：

```powershell
lark-cli wiki +node-create --as user --space-id 7361362070174498820 --parent-node-token Qpa1w1uBCiIVlnkQEqCcXtaHnmd --obj-type docx --title "<file>.md" --format json
lark-cli docs +update --as user --api-version v2 --doc <obj_token> --command overwrite --doc-format markdown --content @report/<file>.md --format json
```

| 本地文件 | 远端标题 | node_token | doc token / obj_token | 覆盖结果 | revision_id |
|---|---|---|---|---|---|
| `README.md` | RM26工程机器人上位机开源报告 | `Qpa1w1uBCiIVlnkQEqCcXtaHnmd` | `DsPFdsuV7ob6GYxCXk3cZRk9nKg` | success | 4 |
| `01_overall_architecture.md` | 01 整体框架介绍 | `SOXuw0UdKiK7lEkZ2mkcl0vznMd` | `PtN8dWLoCoiRFVxhpeec5AF4nEf` | success | 3 |
| `02_deploy_build_run.md` | 02 部署、构建与启动 | `U0tZwlgFui6WqtkZCDTcTdpJnpg` | `NahSd3r87o4pu3xIvagcqEGWnLb` | success | 2 |
| `03_ecat2can_and_sland_can.md` | 03 ecat2can 与 Sland CAN | `F90zwak6zik0I3km3bhcEHpRnpb` | `QqVMdoEQAoSaprx2Sg1cs52OnZb` | success | 3 |
| `04_write_hardware_interface.md` | 04 如何编写 hardware interface | `VEUXwvO1GiwbV9k0tdRcXKh7nvb` | `Bs1AdDwajoH6I3xpoePcwb0hnDc` | success | 3 |
| `05_can_device_interface_development.md` | 05 基于 CANDeviceInterface 开发 CAN 设备 | `INC0wrJv1ikdBAkooO6c8TAjnff` | `DMHKdbWeKosYs2xKCZXcd9RunKf` | success | 3 |
| `06_existing_hardware_interface_usage.md` | 06 现有 hardware interface 功能与使用 | `F7pSweenxi2qAEkop0PctC0Mnsd` | `Lse3dLSoYocXb3xDXPgcgOMAnOg` | success | 4 |
| `07_write_controller.md` | 07 如何编写 controller | `EF0EwpUaCiJWwvkMqSAcPAQen8g` | `JKPNdD2nGoxvFcxawFHcU0tCnOg` | success | 3 |
| `08_control_launch_data_flow.md` | 08 整车 control.launch.py 数据流 | `Ml0MwVsTviDXTUkJE0PcYZQLnhf` | `EXpUd48qaobgZwxSKokcWhb0nHb` | success | 3 |
| `09_arm_and_chassis_power_features.md` | 09 机械臂控制与底盘功率控制特点 | `QluDwIm9aioMd3k5NIycgGHAn28` | `Gm0WdAsC3oMQo5xWqgcc2oijnHd` | success | 3 |
| `10_rm_manager_referee_vtm.md` | 10 rm_manager、裁判系统与图传 | `PsbBwZsXEiAbX6ky3fXcSCp2nRe` | `DEUhd0jaXoJIk9xDknkcBF80nkd` | success | 4 |

创建/覆盖过程中未返回权限错误，未返回 warnings。

## 子节点校验

命令：

```powershell
lark-cli wiki +node-list --as user --space-id 7361362070174498820 --parent-node-token Qpa1w1uBCiIVlnkQEqCcXtaHnmd --page-all --format json
```

结果：根节点下共有 10 个子节点，均为 `obj_type: docx`，`parent_node_token` 均为 `Qpa1w1uBCiIVlnkQEqCcXtaHnmd`。飞书会根据 Markdown 一级标题更新页面标题，因此子节点标题显示为章节中文标题，而不是原始文件名；token 映射见上表。

## Fetch / Diff 验证

逐文件执行：

```powershell
lark-cli docs +fetch --as user --api-version v2 --doc <doc_token> --doc-format markdown --format json
```

验证结果：

| 本地文件 | fetch | 差异结论 |
|---|---|---|
| `README.md` | OK | 有导出规范化差异：表格分隔线、相对 Markdown 链接退化为文本编号 |
| `01_overall_architecture.md` | OK | 与本地字节级一致 |
| `02_deploy_build_run.md` | OK | 仅表格分隔线规范化差异 |
| `03_ecat2can_and_sland_can.md` | OK | 仅表格分隔线规范化差异 |
| `04_write_hardware_interface.md` | OK | 仅表格分隔线规范化差异 |
| `05_can_device_interface_development.md` | OK | 仅表格分隔线规范化差异 |
| `06_existing_hardware_interface_usage.md` | OK | 仅表格分隔线规范化差异 |
| `07_write_controller.md` | OK | 仅表格分隔线规范化差异 |
| `08_control_launch_data_flow.md` | OK | 与本地字节级一致 |
| `09_arm_and_chassis_power_features.md` | OK | 与本地字节级一致 |
| `10_rm_manager_referee_vtm.md` | OK | 表格分隔线规范化；裸 URL 链接导出为 `<https://...>` |

抽样 diff：

- 本地表格分隔线 `| --- | --- |` 被飞书导出为 `|-|-|` 或同类紧凑格式。
- `README.md` 中 `[整体框架介绍](01_overall_architecture.md)` 等相对 Markdown 链接，飞书 docx 导出为 `整体框架介绍` 纯文本；这是 docx 导入/导出对本地相对路径链接的格式限制。
- `10_rm_manager_referee_vtm.md` 中 `官方入口：[https://...](https://...)` 导出为 `官方入口：<https://...>`。

上述差异均发生在飞书 docx 的 Markdown 导出层；写入命令均使用本地原始 Markdown 文件作为 `--content @report/<file>.md`，并且 fetch 均成功。

## 权限与格式限制

- 权限：本次 user 身份可搜索、解包、创建子节点、覆盖 docx、fetch 验证；未遇到权限阻塞。
- 格式：远端为飞书 docx/wiki 节点，不是 Drive 原生 `.md` 文件。飞书 docx 支持 Markdown 写入，但 fetch 回 Markdown 时会规范化表格分隔线、URL/链接表现、页面标题等，不能保证与本地 `.md` 字节级完全一致。
- 本次未修改 `report/` 内容，未同步 zip 或 `_source` 文件。

## 增量同步 2026-06-10

触发原因：主线程修改了 `report/README.md`、`report/02_deploy_build_run.md`、`report/08_control_launch_data_flow.md`。本次只处理这三个文件的飞书覆盖与验证，不修改 `report/` 内容，不合并章节，不触碰 zip 或 `_source`。

重新读取的本地文件：

| 本地文件 | 本地大小 | 本地修改时间 |
|---|---:|---|
| `README.md` | 3282 bytes | 2026/6/10 2:11:16 |
| `02_deploy_build_run.md` | 7097 bytes | 2026/6/10 2:07:39 |
| `08_control_launch_data_flow.md` | 7204 bytes | 2026/6/10 2:09:15 |

覆盖命令模式：

```powershell
lark-cli docs +update --as user --api-version v2 --doc <doc_token> --command overwrite --doc-format markdown --content @report/<file>.md --format json
```

覆盖结果：

| 本地文件 | doc token | 覆盖结果 | revision_id | warnings |
|---|---|---|---:|---|
| `README.md` | `DsPFdsuV7ob6GYxCXk3cZRk9nKg` | success | 6 | none |
| `02_deploy_build_run.md` | `NahSd3r87o4pu3xIvagcqEGWnLb` | success | 5 | none |
| `08_control_launch_data_flow.md` | `EXpUd48qaobgZwxSKokcWhb0nHb` | success | 7 | none |

Fetch / diff 验证命令模式：

```powershell
lark-cli docs +fetch --as user --api-version v2 --doc <doc_token> --doc-format markdown --format json
```

验证结果：

| 本地文件 | fetch | raw diff | normalized diff | diff 结论 |
|---|---|---:|---:|---|
| `README.md` | OK | 32 | 2 | 飞书 docx Markdown 导出规范化差异：表格分隔线；相对 Markdown 链接 `[文本](xx.md)` 导出为纯文本编号 |
| `02_deploy_build_run.md` | OK | 2 | 2 | 仅表格分隔线规范化差异：`| --- | --- | --- |` 导出为 `|-|-|-|` |
| `08_control_launch_data_flow.md` | OK | 0 | 0 | 与本地 fetch 回读一致 |

本次未遇到权限错误或 API 阻塞。

## 增量同步 2026-06-10 - 移除 README 交付状态

触发原因：用户要求最终报告不包含 `交付状态` 小节。本次只修改 `report/README.md` 并覆盖飞书根页面，不合并章节，不触碰 zip 或 `_source`。

本地变更：删除 `README.md` 末尾 `## 交付状态` 及其两段交付/验证说明；远程验证结论仍保留在 `review/remote_verify.md`。

覆盖命令：

```powershell
lark-cli docs +update --as user --api-version v2 --doc DsPFdsuV7ob6GYxCXk3cZRk9nKg --command overwrite --doc-format markdown --content @report/README.md --format json
```

覆盖结果：

| 本地文件 | doc token | 覆盖结果 | revision_id | warnings |
|---|---|---|---:|---|
| `README.md` | `DsPFdsuV7ob6GYxCXk3cZRk9nKg` | success | 10 | none |

Fetch 验证命令：

```powershell
lark-cli docs +fetch --as user --api-version v2 --doc DsPFdsuV7ob6GYxCXk3cZRk9nKg --doc-format markdown --format json
```

验证结果：fetch OK，远端 revision_id 为 10，回读内容不再包含 `交付状态`，页面内容截止到 `官方资料` 章节。

## 增量同步 2026-06-10 - 调整 01 依赖关系为仓库级

触发原因：用户要求 `01 整体框架介绍` 中的 `包之间的依赖关系` 不再描述每个仓库内部包之间的依赖，而是讲清四个仓库之间的联系。

本地变更：
- 将 `## 2. 包之间的依赖关系` 改为 `## 2. 仓库之间的依赖关系`。
- 删除 `HardwareInterface 侧`、`Controller 侧`、`RMManager 侧`、`ecat2can 侧` 这类包级展开。
- 改为用仓库关系表和运行时边界图说明 `RMController`、`RMHardwearInterface`、`RMManager`、`ecat_interface-main` 之间的连接。
- 将总图中的具体底盘 reference topic 改为更泛化的 `controller reference topics`，避免在总览中断言某条遥控链路必然直接闭环。

审阅：subagent `Hooke` 完成专项审阅，建议保留四个仓库名、`control.launch.py` 集成入口、`RM_CanDeviceHardwareInterface` 跨仓库插件接口、SocketCAN `canX` 运行时边界、`/rm_manager/remote_control` 到 `remote_controller`/应用节点的间接输入链路；同时删除包级依赖清单和控制器内部链式细节。本次修改已按该建议落地。

覆盖命令：

```powershell
lark-cli docs +update --as user --api-version v2 --doc PtN8dWLoCoiRFVxhpeec5AF4nEf --command overwrite --doc-format markdown --content @report/01_overall_architecture.md --format json
```

覆盖结果：

| 本地文件 | doc token | 覆盖结果 | revision_id | warnings |
|---|---|---|---:|---|
| `01_overall_architecture.md` | `PtN8dWLoCoiRFVxhpeec5AF4nEf` | success | 14 | none |

Fetch 验证：
- 远端 revision_id 为 14。
- 远端包含 `## 2. 仓库之间的依赖关系`。
- 远端不再包含 `HardwareInterface 侧`、`Controller 侧`、`典型底盘链路`、`hardware_interface：` 等原包级描述关键词。

## 增量同步 2026-06-10 - 全篇读者视角清理

触发原因：用户要求 subagent 审查整套文档，删除不应出现在最终报告中的内部交付/审阅/验证口吻，并在整体架构中强调通信解耦、CAN 以外的可扩展性，以及给上层 controller 的抽象接口。

审阅：subagent `Tesla` 完成全篇读者视角审查，建议清理 `pnx-m600 验证中`、`审阅日`、`报告应提醒`、`验证记录中区分`、发布前内部 checklist 等正文内容；保留读者部署、扩展和排障需要的结论。

本地变更：
- `01_overall_architecture.md`：强化上层 controller 与底层通信解耦；补充 `state interface`、`command interface`、链式 `reference interface`；将 `关键约束` 改为 `架构边界与扩展点`。
- `02_deploy_build_run.md`：移除具体机器验证口吻和报告仓库管理说明；保留普通 `colcon build` 更稳妥、`--symlink-install` 可能出错等读者可复现建议。
- `05_can_device_interface_development.md`：将 `最小开发 checklist` 改为 `最小开发步骤`。
- `06_existing_hardware_interface_usage.md`：删除发布前内部许可证/维护者复核项。
- `08_control_launch_data_flow.md`：将“验证记录”口吻改为读者诊断口吻。
- `10_rm_manager_referee_vtm.md`：删除协议审阅日期和写作提醒口吻，改为使用前需要核对的官方协议项。

覆盖命令模式：

```powershell
lark-cli docs +update --as user --api-version v2 --doc <doc_token> --command overwrite --doc-format markdown --content @report/<file>.md --format json
```

覆盖结果：

| 本地文件 | doc token | 覆盖结果 | revision_id | warnings |
|---|---|---|---:|---|
| `01_overall_architecture.md` | `PtN8dWLoCoiRFVxhpeec5AF4nEf` | success | 17 | none |
| `02_deploy_build_run.md` | `NahSd3r87o4pu3xIvagcqEGWnLb` | success | 10 | none |
| `05_can_device_interface_development.md` | `DMHKdbWeKosYs2xKCZXcd9RunKf` | success | 5 | none |
| `06_existing_hardware_interface_usage.md` | `Lse3dLSoYocXb3xDXPgcgOMAnOg` | success | 7 | none |
| `08_control_launch_data_flow.md` | `EXpUd48qaobgZwxSKokcWhb0nHb` | success | 10 | none |
| `10_rm_manager_referee_vtm.md` | `DEUhd0jaXoJIk9xDknkcBF80nkd` | success | 7 | none |

Fetch 验证：
- `01` 远端包含 `架构边界与扩展点`、`state interface`、`command interface`、`reference interface`，不再包含 `关键约束`。
- `02` 远端包含 `工控机或上位机`、`普通 colcon build 更稳妥`，不再包含 `pnx-m600`、`报告仓库`、`不应在报告中宣称`、`验证中`。
- `05` 远端包含 `## 8. 最小开发步骤`，不再包含 `最小开发 checklist`。
- `06` 远端不再包含 `开源发布前`。
- `08` 远端不再包含 `验证记录`。
- `10` 远端包含 `使用前需要核对的官方协议项`，不再包含 `审阅日`、`报告应提醒`。

## 增量同步 2026-06-10 - 02 增加前置知识

触发原因：用户要求 `部署、构建与启动` 部分补充前置条件，说明读者应具备一定 ROS 2 基础，了解 ROS 2 通信逻辑、插件系统、回调等，并给出官方学习指引。

本地变更：
- 在 `02_deploy_build_run.md` 开头新增 `## 1. 前置知识`。
- 明确默认读者理解 ROS 2 workspace/package/colcon、node/topic/service/action/parameter、callback/executor/callback group、pluginlib、ros2_control 的 controller/hardware/interface 基本概念。
- 增加 ROS 2 Jazzy 官方教程、topic/service/action、pluginlib、executor/callback group、ros2_control Jazzy、controller manager、hardware interface 类型等官方链接。
- 后续章节编号顺延为 `## 2. 系统要求` 到 `## 8. 常见问题`。

覆盖命令：

```powershell
lark-cli docs +update --as user --api-version v2 --doc NahSd3r87o4pu3xIvagcqEGWnLb --command overwrite --doc-format markdown --content @report/02_deploy_build_run.md --format json
```

覆盖结果：

| 本地文件 | doc token | 覆盖结果 | update revision_id | fetch revision_id | warnings |
|---|---|---|---:|---:|---|
| `02_deploy_build_run.md` | `NahSd3r87o4pu3xIvagcqEGWnLb` | success | 11 | 12 | none |

Fetch 验证：远端包含 `## 1. 前置知识`、`ROS graph 中 node、topic、service、action、parameter 的通信逻辑`、`pluginlib 插件系统`、`executor 与 callback 执行模型`、`ros2_control Jazzy`，并包含顺延后的 `## 8. 常见问题`。

## 增量同步 2026-06-10 - 02 调整为双工作区组织

触发原因：用户要求 `工作区组织` 部分采用两个工作区：`ecat_interface` 独立编译，RM 控制框架在另一个工作区的 `RM/` 目录下编译。

本地变更：
- 删除单 workspace + `COLCON_IGNORE` 处理重复 `candriver` 的旧逻辑。
- 新增工作区 1：`~/rm26_ecat_ws/src/ecat_interface-main/`，用于独立编译 `ecat_interface`。
- 新增工作区 2：`~/rm26_upper_ws/src/RM/`，下放 `RMHardwearInterface/`、`RMController/`、`RMManager/`。
- 构建步骤拆成先构建 ecat_interface 工作区，再构建 RM 控制框架工作区。
- 注明 `ecat_interface-main` 是为了适配战队后续 ecat2can 硬件开源而提供的通信桥接层，当前可先用 Sland CAN、slcan 或原生 SocketCAN 替代，后续硬件开源尽请期待。

覆盖命令：

```powershell
lark-cli docs +update --as user --api-version v2 --doc NahSd3r87o4pu3xIvagcqEGWnLb --command overwrite --doc-format markdown --content @report/02_deploy_build_run.md --format json
```

覆盖结果：

| 本地文件 | doc token | 覆盖结果 | revision_id | warnings |
|---|---|---|---:|---|
| `02_deploy_build_run.md` | `NahSd3r87o4pu3xIvagcqEGWnLb` | success | 14 | none |

Fetch 验证：远端包含 `两个独立 colcon workspace`、`~/rm26_ecat_ws/`、`~/rm26_upper_ws/`、`RMHardwearInterface/`、`RMController/`、`RMManager/`、`尽请期待`、`source ~/rm26_ecat_ws/install/setup.bash`。

## 增量同步 2026-06-10 - 02 统一依赖安装策略

触发原因：用户要求被 ROS 2 package 管理的依赖统一使用 rosdep；非 ROS package 管理的脚本和系统工具应在部署部分提供统一安装命令。

本地变更：
- 在 `系统要求` 中新增 `依赖安装原则`。
- 明确 ROS 2 package 依赖统一写入 `package.xml` 并通过 `rosdep install` 安装。
- 删除手工维护 `ros-jazzy-*` 依赖清单的写法。
- 增加非 ROS 依赖统一 apt 命令，覆盖 `colcon`、`rosdep`、`vcs`、`unzip`、`git`、`can-utils`、`iproute2`、`usbutils` 等工具。
- 在构建部分强调两个工作区都先执行 `rosdep install --from-paths src --ignore-src -r -y`，再执行 `colcon build`。

覆盖命令：

```powershell
lark-cli docs +update --as user --api-version v2 --doc NahSd3r87o4pu3xIvagcqEGWnLb --command overwrite --doc-format markdown --content @report/02_deploy_build_run.md --format json
```

覆盖结果：

| 本地文件 | doc token | 覆盖结果 | revision_id | warnings |
|---|---|---|---:|---|
| `02_deploy_build_run.md` | `NahSd3r87o4pu3xIvagcqEGWnLb` | success | 16 | none |

Fetch 验证：远端包含 `依赖安装原则`、`通过 rosdep install 安装`、`非 ROS 依赖统一安装命令`、`rosdep install --from-paths src --ignore-src -r -y`、`不建议在报告中手工维护 ros-jazzy-* 依赖清单`。

## 增量同步 2026-06-10 - 源码目录清理后多章节同步

触发原因：主线程正在整理源码目录并去除顶层源码目录后缀，本同步侧按用户指定 token 将当前本地已修改的章节覆盖同步到飞书知识库 `队务 > RM26 > 车组/技术组文档 > 工程 > RM26 工程机器人上位机开源报告`，保持与本地 `report/*.md` 一致的多文件结构，不合并。

执行边界：本次只执行飞书覆盖更新、fetch 回读校验，并追加本记录到 `review/feishu_sync.md`；未修改 `report/`、`src/`、`.gitignore`，未执行 git stage/commit。

`doctor` 结果：
- 先按要求尝试 `lark-cli doctor --as user`，当前 CLI 版本不支持该参数，返回 `unknown flag "--as"`。
- 随后执行 `lark-cli doctor` 成功，CLI 版本 `1.0.50`，配置文件、bot identity、user identity、Feishu endpoint、MCP endpoint 均为 pass；后续 `docs +update` 和 `docs +fetch` 均显式使用 `--as user`。

覆盖命令模式：

```powershell
lark-cli docs +update --as user --api-version v2 --doc <doc_token> --command overwrite --doc-format markdown --content @report/<file>.md --format json
```

覆盖结果：

| 本地文件 | doc token | 覆盖结果 | update revision_id | fetch revision_id | warnings |
|---|---|---|---:|---:|---|
| `report/README.md` | `DsPFdsuV7ob6GYxCXk3cZRk9nKg` | success | 15 | 15 | none |
| `report/01_overall_architecture.md` | `PtN8dWLoCoiRFVxhpeec5AF4nEf` | success | 21 | 21 | none |
| `report/02_deploy_build_run.md` | `NahSd3r87o4pu3xIvagcqEGWnLb` | success | 19 | 19 | none |
| `report/03_ecat2can_and_sland_can.md` | `QqVMdoEQAoSaprx2Sg1cs52OnZb` | success | 5 | 5 | none |
| `report/05_can_device_interface_development.md` | `DMHKdbWeKosYs2xKCZXcd9RunKf` | success | 7 | 7 | none |
| `report/06_existing_hardware_interface_usage.md` | `Lse3dLSoYocXb3xDXPgcgOMAnOg` | success | 10 | 10 | none |
| `report/08_control_launch_data_flow.md` | `EXpUd48qaobgZwxSKokcWhb0nHb` | success | 13 | 13 | none |
| `report/10_rm_manager_referee_vtm.md` | `DEUhd0jaXoJIk9xDknkcBF80nkd` | success | 11 | 11 | none |

Fetch 回读验证：
- 8 个章节均可用 `lark-cli docs +fetch --as user --api-version v2 --doc <doc_token> --doc-format markdown --format json` 正常回读。
- 8 个章节的 fetch revision_id 均与本次 update revision_id 一致。
- 8 个章节正文均未命中旧后缀关键词 `-20260609-opensource`、`ecat_interface-main`。
- 标题检查均通过：飞书回读正文包含对应本地 Markdown 一级标题。
- 关键词抽查通过：README 命中 `RM26 工程机器人上位机开源报告`、`源码目录`；01 命中 `整体框架介绍`；02 命中 `部署、构建与启动`、`工作区组织`；03 命中 `ecat2can`、`Sland CAN`、`SocketCAN`；05 命中 `CANDeviceInterface`、`CAN 设备`、`开发`；06 命中 `现有 hardware interface`、`DJIMotor`、`RMSuperCap`；08 命中 `control.launch.py`、`controller_manager`；10 命中 `rm_manager`、`裁判系统`、`图传`。

## 增量同步 2026-06-10 - 绝对路径清理与单 DJI 3508 PID demo

触发原因：用户要求去掉代码中的本机绝对路径，并在开发与部署部分加入一个单 DJI 3508 电机 PID 控制 demo。

本地变更：
- 新增 `src/RM/RMController/core/test/rm26_single_3508_pid_demo` demo 包，包含 `single_3508_pid.launch.py`、`single_3508.urdf.xacro` 和 `single_3508_pid_controller.yaml`。
- `02_deploy_build_run.md` 新增 `单 DJI 3508 PID 控制 demo`，覆盖硬件前提、构建、Sland CAN/SocketCAN 准备、启动、使能、归零、目标发布和 PID 调参。
- `03_ecat2can_and_sland_can.md` 改为按 `~/rm26_ecat_ws/install/setup.bash` 启动 ecat2can，并说明 systemd 读取 `/etc/default/ecat2can` 中的 `ECAT2CAN_INSTALL_DIR`。
- `05_can_device_interface_development.md` 与 `06_existing_hardware_interface_usage.md` 增加 demo 引用。
- `08_control_launch_data_flow.md` 更新轨迹路径说明，强调 package share 和相对路径，不再描述本机专属路径。

本地与远端验证：
- 本地 `rg -n -- "/home/pnx|/path/to" src report` 无命中。
- 本地 `python -m py_compile` 检查新增 demo launch、v3 `control.launch.py`、handle arm launch、gravity identification launch 通过。
- 本地 XML/YAML 解析通过：`rm26_single_3508_pid_demo/package.xml`、`single_3508.urdf.xacro`、`single_3508_pid_controller.yaml`。
- 远端 `pnx-m600` 临时目录 `/tmp/rm26_verify_20260610_175613/rm_ws` 中，`rosdep install --from-paths src --ignore-src -r -y` 与 `colcon build --packages-up-to rm26_single_3508_pid_demo --cmake-args -DDEBUG=ON` 完成；二次针对 demo 相关包构建 9 个包通过。
- 远端 `ros2 launch rm26_single_3508_pid_demo single_3508_pid.launch.py --show-args` 通过。
- 远端 xacro 展开确认包含 `RM_hardware_interface/RM_CanDeviceHardwareInterface`、`RM_hardware_interface/DJIMotor`、`can0`、`C620`、`joint_1`。

飞书覆盖命令模式：

```powershell
lark-cli docs +update --as user --api-version v2 --doc <doc_token> --command overwrite --doc-format markdown --content @report/<file>.md --format json
```

覆盖结果：

| 本地文件 | doc token | 覆盖结果 | update revision_id | fetch revision_id | warnings |
|---|---|---|---:|---:|---|
| `report/02_deploy_build_run.md` | `NahSd3r87o4pu3xIvagcqEGWnLb` | success | 22 | 22 | none |
| `report/03_ecat2can_and_sland_can.md` | `QqVMdoEQAoSaprx2Sg1cs52OnZb` | success | 7 | 7 | none |
| `report/05_can_device_interface_development.md` | `DMHKdbWeKosYs2xKCZXcd9RunKf` | success | 9 | 9 | none |
| `report/06_existing_hardware_interface_usage.md` | `Lse3dLSoYocXb3xDXPgcgOMAnOg` | success | 13 | 13 | none |
| `report/08_control_launch_data_flow.md` | `EXpUd48qaobgZwxSKokcWhb0nHb` | success | 16 | 16 | none |

Fetch 回读验证：
- 5 个章节均可用 `lark-cli docs +fetch --as user --api-version v2 --doc <doc_token> --doc-format markdown --format json` 正常回读。
- 5 个章节的 fetch revision_id 均与本次 update revision_id 一致。
- `02` 命中 `单 DJI 3508 PID 控制 demo`、`rm26_single_3508_pid_demo`、`PositionSpeedCommand`、`ros2 topic pub -r 50 /single_3508/command`、`轨迹文件找不到`。
- `03` 命中 `source ~/rm26_ecat_ws/install/setup.bash`、`ECAT2CAN_INSTALL_DIR`、`Sland CAN`。
- `05` 命中 `CANDeviceInterface`、`rm26_single_3508_pid_demo`、`最小开发步骤`。
- `06` 命中 `现有 hardware interface`、`单 DJI 3508 PID demo`、`RMZeroSpeedPositionController`。
- `08` 命中 `control.launch.py`、`package share`、`Trajectory file does not exist`。

审阅后补丁：
- Bohr 审阅指出 `RMZeroSpeedPositionController` 的 PID 参数在 `on_configure()` 读取，02 章调参步骤需要说明修改 YAML 后重新启动或重新加载 controller 才生效。
- 已在 `02_deploy_build_run.md` 中补充：Sland CAN 同名接口占用提醒、硬件/controller 检查来源、双层归零中间读取 `/joint_states`、`velocity_lpf_alpha` 越小滤波越强、修改 `single_3508_pid_controller.yaml` 后需要重启 launch 或重新 spawn controller。
- 已二次覆盖同步 02 章到飞书，`NahSd3r87o4pu3xIvagcqEGWnLb` update revision_id = fetch revision_id = 25。
- 二次 fetch 命中 `on_configure`、`停止当前 launch 后重新启动`、`ros2 topic echo /joint_states --once`、`velocity_lpf_alpha`、`single_3508_hardware`。

## 增量同步 2026-06-10 - Ubuntu 24.04 容器部署验证反馈

触发原因：用户要求让 subagent 在远端 `pnx-m600` 拉取 Ubuntu 24.04 镜像，并按当前文档完成项目部署验证，再根据反馈修改文档。

Subagent 反馈：
- Beauvoir 已连接 `pnx-m600`，确认宿主机是 Ubuntu 24.04.3 LTS，已有 `/opt/ros/jazzy`、`colcon`、`rosdep`。
- Docker 客户端存在，版本为 `Docker version 29.5.3`。
- 当前用户无法访问 Docker socket，`docker info` 和 `docker pull ubuntu:24.04` 均因 `/var/run/docker.sock` 权限失败。
- `sudo -n docker info` 失败，提示需要密码；`root@pnx-m600` SSH 失败；当前用户 `pnx` 不在 `docker` 组。
- 未发现可用的 rootless `podman`、`nerdctl` 或 `apptainer` 替代命令。
- 因此本轮严格 Ubuntu 24.04 容器部署验证被环境权限阻断，未进入容器内 ROS/Jazzy 安装、rosdep、colcon 或 launch smoke test。

本地变更：
- 新增 `review/ubuntu24_container_deploy_feedback.md`，记录本次远端容器验证目标、已执行步骤、阻断点、未执行项和结论。
- `02_deploy_build_run.md` 增加 Docker 权限检查、`docker pull ubuntu:24.04`、Docker socket 权限错误处理方式。
- `02_deploy_build_run.md` 增加 `干净 Ubuntu 24.04 安装 ROS 2 Jazzy` 小节，按官方 Jazzy deb 流程给出 ROS apt source、`ros-jazzy-desktop`/`ros-jazzy-ros-base`、`ros-dev-tools` 安装入口。
- `02_deploy_build_run.md` 增加容器 smoke test 失败分类：容器权限、容器能力、真实硬件缺失、源码/package metadata 问题。

飞书覆盖结果：

| 本地文件 | doc token | 覆盖结果 | update revision_id | fetch revision_id | warnings |
|---|---|---|---:|---:|---|
| `report/02_deploy_build_run.md` | `NahSd3r87o4pu3xIvagcqEGWnLb` | success | 29 | 29 | none |

Fetch 回读验证：
- 02 命中 `docker pull ubuntu:24.04`、`/var/run/docker.sock`、`干净 Ubuntu 24.04 安装 ROS 2 Jazzy`、`ros-jazzy-desktop`、`ros-dev-tools`、`容器 smoke test`。

## 增量同步 2026-06-10 - 开发章节官方文档链接补充

触发原因：用户要求“如何编写 hardware interface”等可以对应官方文档的章节都附上官方文档链接。

本地变更：
- `03_ecat2can_and_sland_can.md` 增加 Linux SocketCAN 内核文档与 can-utils 上游工具仓库链接，并说明 Sland CAN/SLCAN 最终应整理成 `canX` 接口后交给 hardware interface。
- `04_write_hardware_interface.md` 增加 ros2_control hardware component、hardware interface 类型、controller_manager 生命周期、ROS 2 pluginlib 官方链接。
- `05_can_device_interface_development.md` 说明 `CANDeviceInterface` 是工程自定义层，但其插件加载、state/command interface 语义和上层 hardware component 写法应对照 ROS 2/ros2_control 官方文档。
- `07_write_controller.md` 增加 ros2_control controller 编写、controller chaining/cascade control、controller_manager/spawner 生命周期、ROS 2 pluginlib 官方链接。
- `src/ecat_interface/core/soem/soem_rsl/soem_rsl/appveyor.yml` 去掉 Windows SDK 绝对路径，改用 Visual Studio 环境变量初始化。

链接验证：
- `https://control.ros.org/jazzy/doc/ros2_control/hardware_interface/doc/writing_new_hardware_component.html` -> 200
- `https://control.ros.org/jazzy/doc/ros2_control/hardware_interface/doc/hardware_interface_types_userdoc.html` -> 200
- `https://control.ros.org/jazzy/doc/ros2_control/controller_manager/doc/userdoc.html` -> 200
- `https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Pluginlib.html` -> 200
- `https://control.ros.org/jazzy/doc/ros2_controllers/doc/writing_new_controller.html` -> 200
- `https://control.ros.org/jazzy/doc/ros2_control/controller_manager/doc/controller_chaining.html` -> 200
- `https://docs.kernel.org/networking/can.html` -> 200
- `https://github.com/linux-can/can-utils` -> 200

飞书覆盖命令模式：
```powershell
lark-cli docs +update --as user --api-version v2 --doc <doc_token> --command overwrite --doc-format markdown --content @report/<file>.md --format json
```

覆盖结果：
| 本地文件 | doc token | 覆盖结果 | update revision_id | fetch revision_id | warnings |
|---|---|---|---:|---:|---|
| `report/03_ecat2can_and_sland_can.md` | `QqVMdoEQAoSaprx2Sg1cs52OnZb` | success | 9 | 9 | none |
| `report/04_write_hardware_interface.md` | `VEUXwvO1GiwbV9k0tdRcXKh7nvb` | success | 6 | 6 | none |
| `report/05_can_device_interface_development.md` | `DMHKdbWeKosYs2xKCZXcd9RunKf` | success | 11 | 11 | none |
| `report/07_write_controller.md` | `JKPNdD2nGoxvFcxawFHcU0tCnOg` | success | 5 | 5 | none |

Fetch 回读验证：
- 03 命中 `docs.kernel.org/networking/can.html`、`github.com/linux-can/can-utils`。
- 04 命中 `writing_new_hardware_component.html`、`hardware_interface_types_userdoc.html`、`Pluginlib.html`。
- 05 命中 `CANDeviceInterface`、`官方文档不会直接覆盖这一层`、`writing_new_hardware_component.html`。
- 07 命中 `writing_new_controller.html`、`controller_chaining.html`、`Pluginlib.html`。

本地检查：
- `git diff --check` 通过。

## 增量同步 2026-06-10 - SLCAN USB2CAN 采购提醒与 CAN 章去 ecat2can 化

触发原因：用户提供淘宝 USB2CAN 采购参考链接，并要求选择 `slcan` 版本、不要选择 `pcan`；同时报告中不应继续引导读者使用不存在的 ecat2can 相关包。

本地变更：
- `README.md` 将阅读路径中的第 03 章改为 `CAN 通信与 Sland CAN`，并把通信概览改为 CAN 通信接入、Sland CAN、ros2_control 与 rm_manager 数据流。
- `01_overall_architecture.md` 去掉当前使用 ecat2can 的表述，改为强调 vcan、Sland CAN、原生 SocketCAN 与后续 EtherCAT-CAN 适配均属于通信接入层，controller 只依赖 ros2_control 抽象接口。
- `02_deploy_build_run.md` 的 CAN 准备部分删除“使用 ecat2can + vcan”启动路径，改为推荐临时 USB2CAN 选择 SLCAN/slcan 版本，明确不要选择仅 PCAN 模式的版本，并加入用户给出的淘宝采购参考链接。
- 第 03 章本地文件由 `report/03_ecat2can_and_sland_can.md` 改为 `report/03_can_and_sland_can.md`，正文重写为 SocketCAN、vcan、Sland CAN/SLCAN、原生 USB2CAN 和整车 `can_port` 映射说明。

飞书覆盖结果：

| 本地文件 | doc token | 覆盖结果 | update revision_id | fetch revision_id | warnings |
|---|---|---|---:|---:|---|
| `report/README.md` | `DsPFdsuV7ob6GYxCXk3cZRk9nKg` | success | 20 | 20 | none |
| `report/01_overall_architecture.md` | `PtN8dWLoCoiRFVxhpeec5AF4nEf` | success | 30 | 30 | none |
| `report/02_deploy_build_run.md` | `NahSd3r87o4pu3xIvagcqEGWnLb` | success | 60 | 60 | none |
| `report/03_can_and_sland_can.md` | `QqVMdoEQAoSaprx2Sg1cs52OnZb` | success | 15 | 15 | none |

Fetch 回读验证：
- 远端 README 命中 `CAN 通信与 Sland CAN`。
- 远端 02 与 03 均命中 `SLCAN/slcan`、`PCAN`、`https://e.tb.cn/h.R9i2Tk8acoS17TB?tk=uFwRgdj4tdI`。
- 远端 03 标题为 `# 03 CAN 通信与 Sland CAN`，并命中 `当前部署不需要启动额外通信桥接包`。

本地检查：
- `rg -n "03_ecat2can_and_sland_can|ecat2can|rm_ecat2can|service/ecat2can|launch rm_ecat2can" report` 无命中。
- `rg -n "SLCAN|slcan|PCAN|pcan|淘宝|uFwRgdj4tdI|R9i2Tk8|CANable" report/README.md report/02_deploy_build_run.md report/03_can_and_sland_can.md` 命中预期采购提醒与 SLCAN 使用说明。
- `git diff --check` 通过。

二次审阅修正：
- 根据 subagent 审阅反馈，`02_deploy_build_run.md` 将 `ecat_interface` 改为后续通信适配的可选预留工作区；当前 demo 必需构建路径只保留 RM 控制框架工作区。
- `03_can_and_sland_can.md` 去掉“队内”这类内部语气，采购链接改为中性的“临时采购参考”，PCAN 说明改为“本文档命令和 SocketCAN 调试流程”。
- 飞书二次覆盖：`report/02_deploy_build_run.md` update/fetch revision_id = 64；`report/03_can_and_sland_can.md` update/fetch revision_id = 18；warnings 均为 none。

## 增量同步 2026-06-10 - 02 章精简 ROS 2 Jazzy 安装与 RM 工作区构建

触发原因：用户要求 `安装 ROS 2 Jazzy` 部分直接采用官方教程，给链接即可；同时指出部署章中不存在“同一终端使用 ecat2can 相关包”的需求，应删除该描述。

本地变更：
- `02_deploy_build_run.md` 的 `干净 Ubuntu 24.04 安装 ROS 2 Jazzy` 小节删除手写 apt source、`ros2-apt-source`、`ros-jazzy-desktop` 等安装命令。
- 改为直接引用 ROS 2 Jazzy 官方 Ubuntu deb 安装教程：`https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html`。
- 保留安装后校验命令：`source /opt/ros/jazzy/setup.bash` 和 `ros2 --help`。
- `安装依赖并构建` 中删除“若需要在同一终端中使用 ecat2can 相关包，可以先 source ecat workspace”的描述。
- RM 工作区构建命令删除 `source ~/rm26_ecat_ws/install/setup.bash`。

飞书覆盖结果：
| 本地文件 | doc token | 覆盖结果 | update revision_id | fetch revision_id | warnings |
|---|---|---|---:|---:|---|
| `report/02_deploy_build_run.md` | `NahSd3r87o4pu3xIvagcqEGWnLb` | success | 48 | 48 | none |

Fetch 回读验证：
- 远端正文命中 `docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html`、`ros2 --help`、`再构建 RM 控制框架工作区`。
- 远端正文中未见旧的 ROS apt source 安装块，也未见 RM 工作区构建命令中的 `source ~/rm26_ecat_ws/install/setup.bash`。

本地检查：
- `rg -n "ros2-apt-source|ROS_APT_SOURCE_VERSION|source ~/rm26_ecat_ws/install/setup.bash|ecat2can 相关包|ros-jazzy-desktop|ros-jazzy-ros-base" report/02_deploy_build_run.md` 无命中。
- `git diff --check` 通过。

## 增量同步 2026-06-10 - 02 章单 DJI 3508 demo 改为参数设置说明

触发原因：用户要求 `单 DJI 3508 PID 控制 demo` 不讲“怎么才能调好”，只讲如何设置参数。

本地变更：
- `02_deploy_build_run.md` 中 `7.6 观察 PID 与调参` 改为 `7.6 设置 PID 参数`。
- 删除 `调参顺序建议` 以及关于正反方向、输出弱、速度抖动/啸叫、静差等调参策略描述。
- 增加 `single_3508_pid_controller.yaml` 参数文件位置。
- 用表格说明 controller 参数：绑定 joint/interface、`control_mode`、`command_topic`、`reference_timeout`、位置环 PID、速度环 PID、摩擦补偿、前馈、位置范围、归零 topic、归零过程参数和 `debug_mode`。
- 增加硬件侧参数说明：`can_port`、`motor_can_id`、`motor_type`、`reverse`。

飞书覆盖结果：
| 本地文件 | doc token | 覆盖结果 | update revision_id | fetch revision_id | warnings |
|---|---|---|---:|---:|---|
| `report/02_deploy_build_run.md` | `NahSd3r87o4pu3xIvagcqEGWnLb` | success | 52 | 52 | none |

Fetch 回读验证：
- 远端正文命中 `### 7.6 设置 PID 参数`、`single_3508_pid_controller.yaml`、`vel_MaxOut`、`硬件侧参数不在这个 YAML 中`。
- 抽取远端 `7.6` 附近正文，确认已显示参数表和生效方式，不再显示旧的调参步骤段落。

本地检查：
- `rg -n "调参|调好|逐步|抖动|啸叫|静差|观察 PID" report/02_deploy_build_run.md` 未命中旧调参建议。
- `git diff --check` 通过。

## 增量同步 2026-06-10 - 02 章重构为四段式结构

触发原因：用户要求 `部署、构建与启动` 章节直接分成 `环境配置`、`模型获取`、`demo`、`常见问题` 四个部分，并在 `demo` 下分成 `单 DJI 3508 demo` 和 `本赛季整机 version3 demo` 两章。

本地变更：
- `02_deploy_build_run.md` 顶层标题调整为：
  - `1. 环境配置`
  - `2. 模型获取`
  - `3. demo`
  - `4. 常见问题`
- 原 `前置知识`、`系统要求`、`安装 ROS 2 Jazzy`、`工作区组织`、`安装依赖并构建`、`CAN 与串口准备` 下沉为 `环境配置` 的子节。
- 原 `URDF/xacro 模型准备与可视化调试` 合并为 `模型获取`。
- `demo` 下新增两个子节结构：`3.1 单 DJI 3508 demo`、`3.2 本赛季整机 version3 demo`。
- 原单电机 demo 的硬件前提、构建、准备 CAN、启动、使能归零、参数设置下沉到 `3.1` 的四级标题。
- 原整机启动和启动后检查下沉到 `3.2`。

飞书覆盖结果：
| 本地文件 | doc token | 覆盖结果 | update revision_id | fetch revision_id | warnings |
|---|---|---|---:|---:|---|
| `report/02_deploy_build_run.md` | `NahSd3r87o4pu3xIvagcqEGWnLb` | success | 55 | 56 | none |

Fetch 回读验证：
- 远端命中 `## 1. 环境配置`、`## 2. 模型获取`、`## 3. demo`、`## 4. 常见问题`。
- 远端命中 `### 3.1 单 DJI 3508 demo`、`### 3.2 本赛季整机 version3 demo`。

本地检查：
- `rg -n "^## |^### |^#### " report/02_deploy_build_run.md` 确认标题层级符合新结构。
- `git diff --check` 通过。

## 增量同步 2026-06-10 - 流程图改用 Mermaid

触发原因：用户希望报告中的流程图如果可以就使用 Mermaid 绘制。

本地变更：
- `01_overall_architecture.md` 将总体数据方向、整车主入口、仓库运行时边界改为 Mermaid `flowchart`。
- `02_deploy_build_run.md` 将单 DJI 3508 PID demo 最小闭环改为 Mermaid。
- `03_ecat2can_and_sland_can.md` 将 ecat2can 桥接链路改为 Mermaid。
- `05_can_device_interface_development.md` 将 `CANDeviceInterface` 生命周期与 read/write 数据流改为 Mermaid。
- `08_control_launch_data_flow.md` 将硬件接口、底盘、机械臂、末端差动、图传 pitch 数据流改为 Mermaid。
- `09_arm_and_chassis_power_features.md` 将机械臂主链路、末端差动链路、底盘功率控制链路改为 Mermaid。
- 插件名、文件路径、topic 列表、命令示例等仍保留为普通代码块，便于复制。

本地检查：
- Markdown 代码围栏计数检查通过。
- `git diff --check` 通过。

飞书覆盖结果：
| 本地文件 | doc token | 覆盖结果 | update revision_id | fetch revision_id | Mermaid 回读数量 | warnings |
|---|---|---|---:|---:|---:|---|
| `report/01_overall_architecture.md` | `PtN8dWLoCoiRFVxhpeec5AF4nEf` | success | 28 | 28 | 3 | none |
| `report/02_deploy_build_run.md` | `NahSd3r87o4pu3xIvagcqEGWnLb` | success | 44 | 44 | 1 | none |
| `report/03_ecat2can_and_sland_can.md` | `QqVMdoEQAoSaprx2Sg1cs52OnZb` | success | 11 | 11 | 1 | none |
| `report/05_can_device_interface_development.md` | `DMHKdbWeKosYs2xKCZXcd9RunKf` | success | 13 | 13 | 1 | none |
| `report/08_control_launch_data_flow.md` | `EXpUd48qaobgZwxSKokcWhb0nHb` | success | 25 | 25 | 5 | none |
| `report/09_arm_and_chassis_power_features.md` | `Gm0WdAsC3oMQo5xWqgcc2oijnHd` | success | 11 | 11 | 3 | none |

飞书同步说明：
- 首次覆盖 08 章时，底盘与图传 pitch 两个 Mermaid 块因 label 过复杂导致 `partial_success`，回读只有 3 个 Mermaid 块。
- 已将 08 章相关节点 label 简化后再次覆盖，飞书返回 5 个 whiteboard block，fetch 回读 `MermaidCount=5`，并命中 `四轮 effort command`、`image_pitch_controller reference`、`RMMitController`。

## 增量同步 2026-06-10 - 02 章补充 URDF 获取与 Foxglove 调试

触发原因：用户要求在部署部分增加如何获取 URDF 文件：使用 SolidWorks URDF Exporter 从 SolidWorks 转成 URDF，并说明可用 Robot Viewer 检查 link 设置；调试推荐 Foxglove。

本地变更：
- `02_deploy_build_run.md` 在 `CAN 与串口准备` 后新增 `URDF/xacro 模型准备与可视化调试` 小节。
- 说明当前工程模型文件位置为 `RMController/core/models/` 与 v3 moveit config。
- 增加从 SolidWorks 导出 URDF、整理 mesh/package 路径、拆分 xacro、补充 `<ros2_control>` 和 controller YAML 的流程。
- 增加 SolidWorks URDF Exporter 插件仓库、用户给出的 CSDN 安装导出参考、Robot Viewer 检查入口和 Foxglove ROS 2/foxglove_bridge 官方文档链接。
- 说明 Robot Viewer 用于检查 link 树、joint 方向、mesh 路径等；Foxglove 推荐观察 Robot Model、TF、`/joint_states`、controller reference、effort/current 和控制输入 topic。
- 后续单电机 demo、整机启动、启动后检查、常见问题章节编号顺延。

链接验证：
- `https://blog.csdn.net/chengt0312/article/details/132423009` -> 200
- `https://viewer.robotsfan.com/` -> 200
- `https://docs.foxglove.dev/docs/getting-started/frameworks/ros2` -> 200
- `https://docs.foxglove.dev/docs/visualization/connecting/live/ros-foxglove-bridge` -> 200
- `https://github.com/ros/solidworks_urdf_exporter` -> 200

飞书覆盖结果：
| 本地文件 | doc token | 覆盖结果 | update revision_id | fetch revision_id | warnings |
|---|---|---|---:|---:|---|
| `report/02_deploy_build_run.md` | `NahSd3r87o4pu3xIvagcqEGWnLb` | success | 37 | 37 | none |

Fetch 回读验证：
- 远端命中 `URDF/xacro 模型准备与可视化调试`、`SolidWorks URDF Exporter`、`blog.csdn.net/chengt0312/article/details/132423009`、`viewer.robotsfan.com`、`Foxglove`、`foxglove_bridge`、`## 7. 单 DJI 3508 PID 控制 demo`。

本地检查：
- `git diff --check` 通过。

## 增量同步 2026-06-10 - 01 章补充 controller_manager 插件关系

触发原因：用户要求在整体框架介绍中说明 controller 和 hardware interface 在 `controller_manager` 中的地位是插件。

本地变更：
- `01_overall_architecture.md` 在总体数据方向图后补充说明：`controller_manager` 是 ros2_control 中运行时装载、配置、激活和调度插件的核心节点。
- 明确 hardware interface 插件由 `<ros2_control>` 中的 `<hardware><plugin>` 声明，例如 `RM_hardware_interface/RM_CanDeviceHardwareInterface`。
- 明确 controller 插件由 controller YAML 中的 `type: <plugin_name>` 声明，例如 `rm_joint_trajectory_controller/JointTrajectoryController`、`RMMitController`、`RMChasisPowerController`。
- 说明新增硬件抽象或新增控制器时，应实现并导出符合 ros2_control/pluginlib 约定的插件，通常不需要修改 `controller_manager` 本身。

飞书覆盖结果：
| 本地文件 | doc token | 覆盖结果 | update revision_id | fetch revision_id | warnings |
|---|---|---|---:|---:|---|
| `report/01_overall_architecture.md` | `PtN8dWLoCoiRFVxhpeec5AF4nEf` | success | 25 | 25 | none |

Fetch 回读验证：
- 远端命中 `运行时装载、配置、激活和调度插件`、`hardware interface 插件`、`controller 插件`、`通常不需要修改` 和 `controller_manager`。

本地检查：
- `git diff --check` 通过。
- `rg -n -- "/home/pnx|/path/to|D:\\|C:\\" src report` 无命中。

## 增量同步 2026-06-10 - 移除非电机插件说明

触发原因：用户要求本开源报告聚焦电机控制，删除报告中 IMU 插件相关部分；RMSuperCap 同样不作为本次开源报告内容。

本地变更：
- `README.md` 的源码概览改为只列 `RM_CanDeviceHardwareInterface`、DJI/DM 电机和 SocketCAN 驱动封装。
- `01_overall_architecture.md` 的物理 CAN 末端设备改为 DJI/DM 电机等 CAN 设备。
- `02_deploy_build_run.md`、`08_control_launch_data_flow.md` 的 v3 底盘硬件说明移除超级电容描述。
- `06_existing_hardware_interface_usage.md` 删除 IMU 插件和超级电容插件两个小节，整机 v3 硬件表只保留电机设备，并重排后续章节编号。
- `10_rm_manager_referee_vtm.md` 删除自定义控制器 IMU 描述，小节标题改为自定义控制器状态。

飞书覆盖命令模式：
```powershell
lark-cli docs +update --as user --api-version v2 --doc <doc_token> --command overwrite --doc-format markdown --content @report/<file>.md --format json
```

覆盖结果：
| 本地文件 | doc token | 覆盖结果 | update revision_id | fetch revision_id | warnings | 禁用关键词命中 |
|---|---|---|---:|---:|---|---|
| `report/README.md` | `DsPFdsuV7ob6GYxCXk3cZRk9nKg` | success | 16 | 17 | none | none |
| `report/01_overall_architecture.md` | `PtN8dWLoCoiRFVxhpeec5AF4nEf` | success | 22 | 23 | none | none |
| `report/02_deploy_build_run.md` | `NahSd3r87o4pu3xIvagcqEGWnLb` | success | 32 | 33 | none | none |
| `report/06_existing_hardware_interface_usage.md` | `Lse3dLSoYocXb3xDXPgcgOMAnOg` | success | 15 | 15 | none | none |
| `report/08_control_launch_data_flow.md` | `EXpUd48qaobgZwxSKokcWhb0nHb` | success | 19 | 19 | none | none |
| `report/10_rm_manager_referee_vtm.md` | `DEUhd0jaXoJIk9xDknkcBF80nkd` | success | 11 | 14 | none | none |

Fetch 回读验证：
- 远端 README、01、02、06、08、10 均未命中 `IMU`、`imu`、`RMSuperCap`、`SuperCap`、`supercap`、`超级电容`、`RM_IMU`、`ICM42688`、`G431`、`power_sensor`。

本地检查：
- `rg -n "IMU|imu|RMSuperCap|SuperCap|supercap|超级电容|RM_IMU|ICM42688|G431" report` 无命中。
- `rg -n "power_sensor|cap_state|cap_voltage|input_power|cap_power|fly_extra|battery_consumption" report` 无命中。
- `git diff --check` 通过。

## 增量同步 2026-06-10 - 09 章拆分机械臂与底盘功率控制

触发原因：用户要求 `09 机械臂控制与底盘功率控制特点` 分成两个部分，分别讲机械臂控制和底盘功率控制，并说明机械臂控制动态精度不佳，可能原因是模型不准确以及控制算法还需要精进。

本地变更：
- `09_arm_and_chassis_power_features.md` 改为 `第一部分：机械臂控制` 与 `第二部分：底盘功率控制` 两个大段。
- 机械臂部分保留 `arm_control_group_controller`、`RMMitController`、`SAFE_RESTORE`、末端差动等控制链路说明。
- 新增 `当前动态精度与局限` 小节，明确当前机械臂动态精度仍然不佳，并列出动力学模型不准确、摩擦/背隙/柔性未充分建模、控制算法和实机调参仍需精进等原因。
- 底盘部分保留 `mcknum_controller -> chasis_pid_controller -> chasis_power_controller -> DJI C620 effort` 链路、功率模型、`ParamFitController` 和使用风险。

飞书覆盖结果：
| 本地文件 | doc token | 覆盖结果 | update revision_id | fetch revision_id | warnings |
|---|---|---|---:|---:|---|
| `report/09_arm_and_chassis_power_features.md` | `Gm0WdAsC3oMQo5xWqgcc2oijnHd` | success | 8 | 8 | none |

Fetch 回读验证：
- 远端命中 `第一部分：机械臂控制`、`第二部分：底盘功率控制`、`动态精度仍然不佳`、`动力学模型还不够准确`、`控制算法仍需要精进`。

本地检查：
- `git diff --check` 通过。

## 增量同步 2026-06-10 - 09 章底盘功率控制开源致谢

触发原因：用户要求在底盘功率控制部分鸣谢 RoboMaster 社区中两所学校的功率控制开源资料。

来源核对：
- `https://bbs.robomaster.com/article/54121?source=4` 页面标题为 `【RM2024-功率控制算法开源（含舵轮，轮腿，全自动调参）】香港科技大学ENTERPRIZE战队`。
- `https://bbs.robomaster.com/article/9438?source=4` 页面标题为 `【RM2023-电机功率模型与功率控制开源】西交利物浦大学`。

本地变更：
- `report/09_arm_and_chassis_power_features.md` 在 `ParamFitController` 之后新增 `### 2.4 开源致谢`。
- 鸣谢香港科技大学 ENTERPRIZE 战队和西交利物浦大学的公开分享，并提示读者可对照功率模型形式、限幅策略、参数辨识流程和超级电容/裁判系统约束处理方式。
- 原 `### 2.4 使用风险` 顺延为 `### 2.5 使用风险`。

飞书覆盖结果：

| 本地文件 | doc token | 覆盖结果 | update revision_id | fetch revision_id | warnings |
|---|---|---|---:|---:|---|
| `report/09_arm_and_chassis_power_features.md` | `Gm0WdAsC3oMQo5xWqgcc2oijnHd` | success | 16 | 16 | none |

Fetch 回读验证：
- 远端命中 `### 2.4 开源致谢`、`香港科技大学 ENTERPRIZE 战队`、`西交利物浦大学`、`bbs.robomaster.com/article/54121`、`bbs.robomaster.com/article/9438`。

本地检查：
- `rg -n "开源致谢|香港科技大学|西交利物浦|RM2024-功率控制|RM2023-电机功率|### 2\\.5" report/09_arm_and_chassis_power_features.md` 命中预期内容。
- `git diff --check` 通过。

## 增量同步 2026-06-10 - 新增 11 章未来展望与致谢

触发原因：用户要求增加第 11 章 `未来展望与致谢`，按提供内容整理排版并加入本地多文件报告结构。

本地变更：
- 新增 `report/11_future_outlook_and_acknowledgements.md`，包含 `未来展望` 与 `致谢` 两部分。
- `report/README.md` 的推荐阅读顺序新增第 11 项 `未来展望与致谢`。
- 审阅 subagent 建议将偏内部聊天语气的表达改为更适合公开报告的表述；本地已将 `个人感觉`、`小电脑`、`看到了一些苗头`、`拖后腿`、`折磨人的工作` 等表达收束为读者可见版本。

飞书新增节点：
- 根节点：`队务 > RM26 > 车组/技术组文档 > 工程 > RM26 工程机器人上位机开源报告`
- 根节点 token：`Qpa1w1uBCiIVlnkQEqCcXtaHnmd`
- 新增第 11 章 wiki node token：`IGaJwEs54irxTkkp9GIc0qajnDc`
- 新增第 11 章 doc token：`U8TMd18tzo0XCKxvMNdcwycyntg`

飞书覆盖结果：
| 本地文件 | doc token | 覆盖结果 | update revision_id | fetch revision_id | warnings |
|---|---|---|---:|---:|---|
| `report/README.md` | `DsPFdsuV7ob6GYxCXk3cZRk9nKg` | success | 20 | 22 | none |
| `report/11_future_outlook_and_acknowledgements.md` | `U8TMd18tzo0XCKxvMNdcwycyntg` | success | 8 | 8 | none |

Fetch 回读验证：
- README 远端命中 `11. 未来展望与致谢`。
- 第 11 章远端命中 `根据当前实机验证经验`、`车载 mini PC`、`取得了一些初步进展`、`未对赛场表现造成明显负面影响`、`反复而细致的工作`、`凤飞於南，无远弗届！`。
- 第 11 章远端未命中旧表述 `反复、细碎、重复且细致`。

同步备注：
- 飞书同步 subagent 先创建并同步第 11 章，随后主线程按审阅修订后的本地最终版对第 11 章执行一次覆盖同步。
- `lark-cli doctor` 可用；当前 CLI 提示可从 `1.0.50` 更新到 `1.0.51`。

本地检查：
- `rg -n "个人感觉|小电脑|看到了一些苗头|基本写出来|拖后腿|折磨人|反复、细碎、重复" report/11_future_outlook_and_acknowledgements.md` 无命中。
- `rg -n "根据当前实机验证经验|车载 mini PC|取得了一些初步进展|未对赛场表现造成明显负面影响|反复而细致|凤飞於南" report/11_future_outlook_and_acknowledgements.md` 命中预期内容。
- `git diff --check` 通过。

## 增量同步 2026-06-10 - 11 章机械臂系统辨识展望表述修订

触发原因：用户要求将机械臂系统辨识展望改为 `对于机械臂，希望可以实现良好的系统辨识，以缩小sim/real的gap。`

本地变更：
- `report/11_future_outlook_and_acknowledgements.md` 将机械臂后续方向表述改为：`对于机械臂，希望可以实现良好的系统辨识，以缩小sim/real的gap。`

飞书覆盖结果：
| 本地文件 | doc token | 覆盖结果 | update revision_id | fetch revision_id | warnings |
|---|---|---|---:|---:|---|
| `report/11_future_outlook_and_acknowledgements.md` | `U8TMd18tzo0XCKxvMNdcwycyntg` | success | 11 | 12 | none |

Fetch 回读验证：
- 远端命中 `对于机械臂，希望可以实现良好的系统辨识，以缩小sim/real的gap。`。
- 远端未命中带空格表述 `对于机械臂，希望可以实现良好的系统辨识，以缩小 sim/real 的 gap。`。
- 远端未命中旧表述 `后续希望可以认真做好系统辨识，重新核对质量、质心、惯量、传动、摩擦和负载模型`。
