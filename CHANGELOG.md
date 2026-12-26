# 更新日志

## v1.1.0 (2026-12-26)

兼容 **Maya 2022 ~ Maya 2027**（PySide2 / PySide6 通用）。本次小版本补齐 `IK ⇄ FK` 双向转换与多绑定适配（重点完善 Advanced Skeleton 5/6 与自定义绑定自动识别），同时优化 `MTrail` 多控制器采样与 VP2 渲染性能，修复曲线编辑器拖拽卡顿和视口拖拽松手漏刷问题。

### 相比 v1.0.0 新增功能

1. **双向 `IK ⇄ FK` 切换与稀疏关键帧烘焙**
   - 在原有 `IK → FK` 基础上新增 `FK → IK` 单帧对齐和批量稀疏烘焙（`fk_to_ik_solver.py`），同样保持仅 K 真实控制器、贝塞尔切线拟合、支持 `AnimLayer` 和一步 `Ctrl+Z` 撤销。
2. **多绑定适配与通用自动识别**
   - 新增 `rig_profiles.py` 与 `generic_rig_discovery.py`：在 `LZ_RIG_Grp` 之外，支持 `Advanced Skeleton 5/6`（含 Root 无命名空间及常见 FitSkeleton 改名回退）、`mGear`、`CN_Bip001`，并支持基于连接图（`blendColors` / `pairBlend` / `parentConstraint` / `orientConstraint`）的通用绑定自动识别。
   - 面板顶部实时显示当前识别到的绑定类型；未识别到时可输出简洁诊断信息（命名空间、开关候选属性、下游混合节点数）。
3. **面板快捷开关与单帧纯净 K 帧**
   - 面板新增各肢体实时开关数值微调框、一键 `IK` / `FK` 切换与“选开关”按钮，自动兼容 `0~1`、`0~10` 与枚举属性。
   - 单帧对齐和快捷切换默认仅在当前帧写入 1 个关键帧，不再生成前后多余帧；取消勾选可仅预览姿态不 K 帧。
4. **无 FK 拉伸属性时自动改用 FK 位移对齐拉伸**
   - 像 Advanced Skeleton 这样没有专用 FK `stretch` 属性的绑定，当 IK 发生拉伸时会自动求解 FK 控制器（如 `FKElbow / FKWrist / FKKnee / FKAnkle`）的 `translate` 对齐；未拉伸时不写位移曲线，并清理控制器上残留的旧位移。
5. **AS 原生对齐节点与脚滚/脚趾联动**
   - 绑定存在 `AlignIKToWrist / AlignIKToAnkle / AlignIKToToes` 时直接对齐原生辅助节点；其他绑定改为计算 `ik_ctrl` 到 `ikHandle` 的刚性偏移。
   - `FK → IK` 时自动归零 `IKLeg.roll / rock / swivel`、`Pole.lock` 以及 `RollHeel / RollToes / RollToesEnd`，同步匹配 `IKToes` 与 `stretchy` 拉伸开关（支持超伸自动开启）。
6. **`MTrail` 多目标渲染优化与曲线编辑器拖拽防卡（VP2 v2.4）**
   - 采样层改为缓存 OpenMaya `MPlug` + 单帧共享 `MDGContext(MTime)`，走完整真实 Maya DG 的同时省去重复节点查找与命令解析开销。
   - VP2 绘制层改为跨轨迹全局 GPU 合批，新增世界空间与静态相机二级屏幕缓存（相机未动时 0 ms 重建点阵），同屏帧号上限收敛为 96 个避免多控制器叠字掉帧。
   - 在曲线编辑器或摄影表按住鼠标拖关键帧/切线手柄期间暂停后台轮询与文字光栅化（线条、圆点与关键帧 `×` 保持常驻参考），松手立即强制刷新 3D 视口，不拦截 3D 视口拖拽与 AutoKey。

### 修复日志

- 修复右半身负缩放镜像（如 `scale=(-1,-1,-1)`、`scale=(1,1,-1)` 等 `det=-1`）与正缩放变形骨（`det=+1`）混算时手腕、肩、腿旋转翻转 `180°` 的问题。
- 修复 `FK → IK` 在原 IK 控制器停在远处够不到手腕，或腿部带脚滚角度时，测得偏移被污染导致控制器飞偏的问题。
- 修复极向量开启 `follow` 空间跟随（如 `PoleLeg.follow > 0`）时，先算极向量再移 IK 导致跑偏的问题；改为先移 IK 再在更新后的父空间求解极向量，同时将防翻转保护改为按肘/膝真实 3D 距离校验，避免被镜像骨轴扭转误翻 `180°`。
- 修复非零 `rotatePivot`、`scalePivot` 与 `offsetParentMatrix` 下的局部变换解算误差。
- 修复 `IK → FK` 收集源关键帧时漏掉 `RollHeel / RollToes / RollToesEnd / IKToes` 以及 `FKShoulder.Global` 空间开关帧的问题。
- 修复 `FK → IK` 批量烘焙里“清除原 FK 关键帧”选项未生效，以及报告中最大位置/旋转误差写死 `0.0` 的问题，改为真实 DG 逐帧核验。
- 修复通用自动识别遇到 `ElbowPart1/2`、`ForearmTwist` 等分段扭转骨、`fk_*_ctrl` 中间控制组或 `setRange.outValueX` 时断链的问题，并将中继节点追踪深度从 4 跳提升到 6 跳。
- 修复 `MTrail` 在 3D 视口实时拖动控制器后，因 90ms 实时轮询已提前更新当前帧位置而导致松手时相邻弧线区段被误判跳过的问题。

---

## v1.0.0 (2026-12-23)

首个打包版本，支持 **Maya 2022 ~ Maya 2027**（PySide2 / PySide6 通用）。

- **`IK2FK`（`maya_ik_to_fk_tool`）**：`LZ_RIG_Grp` 绑定 `IK → FK` 仅关键帧烘焙，保留原关键帧并拟合贝塞尔切线，支持右半身 `*_ctrlneg` 镜像、拉伸、脚趾补偿、`AnimLayer` 动画层和一步 `Ctrl+Z` 撤销；只 K FK 控制器本身，不 K 组和骨骼。
- **`MTrail`（`maya_motion_trail_tool`）**：3ds Max 风格 VP2 GPU 常驻运动轨迹，前绿后红、线条粗细可调、每帧空心圆点、关键帧 `×` 和黄色真实帧号、局部增量刷新不闪烁；视口穿透防误选、不抢曲线编辑器焦点，保存 `.ma` / `.mb` 零残留。
- 附带拖入视口自动升级安装脚本 `install_to_maya.py` 与一键卸载清理脚本 `uninstall_from_maya.py`。
