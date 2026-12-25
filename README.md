# MayaAnimTools

自用的 Maya 动画小工具合集，兼容 **Maya 2022 ~ Maya 2027**（PySide2 / PySide6 通用）。

最初是为了解决做角色动画时的两个烦心事：一是常规 IK/FK 转换插件动不动满帧烘焙、后续没法调曲线；二是 Maya 自带的 `motionTrail` 在 2022 视口里容易崩，而且一调曲线就跟着闪或消失。

---

## 包含工具

### 1. `IK2FK` — 双向 IK ⇄ FK 仅关键帧烘焙（`maya_ik_to_fk_tool`）

支持 **`LZ_RIG_Grp`**、**`Advanced Skeleton 5/6`**、**`mGear`**、**`CN_Bip001`**，以及基于连接图的**通用绑定自动识别**（含带命名空间的引用角色与 Root 无命名空间角色）：

- **双向转换，只 K 关键帧不满帧**：支持 `IK → FK` 与 `FK → IK` 两种模式；优先保留原关键帧，自动算贝塞尔切线手柄，只在误差超过容差的区间补最少的关键帧；源数据本身满帧时可选精简重拟合。
- **只动控制器本身**：只给真实 IK/FK 控制器和切换开关写入关键帧，不 K 任何组、不 K 骨骼、不在场景建临时约束或定位器。
- **快捷数值开关 & 单帧纯净 K 帧**：面板自动识别 `0~1`、`0~10` 或枚举型开关范围，支持直接输入/滚轮微调数值、一键切 IK/FK 或选中开关控制器；单帧对齐与快捷切换仅在当前帧写入 1 个 Key，不额外写前后帧。
- **镜像、拉伸与脚滚适配**：支持右半身负缩放镜像（如 `*_ctrlneg` 与 `scale=(-1,-1,-1)`）、`offsetParentMatrix` 与非零轴心；遇到没有 FK `stretch` 属性的绑定（如 Advanced Skeleton）时自动通过 FK 控制器位移对齐拉伸，未拉伸时不产生多余位移曲线；有 `AlignIKTo*` 原生节点时直接对齐，切 `FK → IK` 时自动复位脚滚/锁定属性并同步匹配 `IKToes` 与 `stretchy`。
- **速度与撤销**：四肢合并单遍采样，只临时关纯表皮模型的蒙皮（不动驱动脊柱/锁骨的曲线蒙皮），支持 `AnimLayer` 动画层，全流程一步 `Ctrl+Z` 退回。
- 支持整段滑块、时间轴高亮选区或手动填起止帧，区段首尾自动用 Step 保护前后动画。

### 2. `MTrail` — 3ds Max 风格常驻运动轨迹（`maya_motion_trail_tool`）

基于 Viewport 2.0 `MPxDrawOverride` 直接绘制（`fluid_motion_trail_vp2_plugin.py`，打开面板自动加载，不需要单独装插件）：

- **样式参考 3ds Max**：当前帧前绿后红（可改色、可调线条粗细 `1.0 ~ 6.0 px`），每帧空心圆点看 Spacing，关键帧白色 `×` 加黄色真实帧号（可开关），支持 X-Ray 穿透最前和边缘渐隐。
- **常驻不闪 + 局部刷新**：改曲线、移删帧、调切线手柄或视口拖拽时，只重算受影响的相邻关键帧区段，轨迹原地跟着变、不闪烁也不消失；关掉面板轨迹继续留在视口，重新打开自动接管。
- **不干扰干活、不脏文件**：视口穿透防误选；开着“自动跟随选择”时，在曲线编辑器里选曲线/调关键帧不会被抢焦点；保存 `.ma` / `.mb` 时自动分离节点再恢复，工程文件里不留插件 `requires` 和垃圾节点，也不污染 Undo 栈。
- 支持非零 `rotatePivot` / 冻结变换控制器、蒙皮网格中心、动画顶点、多目标与相机空间。

---

## 更新记录

详见 [CHANGELOG.md](CHANGELOG.md)。

---

## 安装与卸载

### 安装（升级旧版也用这一步）
1. 下载或解压本仓库（或从 Releases 下载 `LZ_Maya_AnimTools_Maya2022-2027.zip`）。
2. 打开 Maya 2022 ~ 2027，把根目录下的 `install_to_maya.py` 直接拖进 3D 视口。
3. 脚本会自动清掉旧版本，把两个工具装进用户脚本目录，并在当前工具架加上 `IK2FK` 和 `MTrail` 两个按钮。

### 卸载
- 把 `uninstall_from_maya.py` 拖进 Maya 3D 视口，弹窗选“仅卸载当前 Maya 版本”或“卸载全部 Maya 版本 (2022-2027)”，会一起清掉窗口、后台回调、VP2 插件、工具架按钮和脚本目录，不会动其他第三方插件。
- 也可以不开 Maya，直接运行 `python uninstall_from_maya.py` 清理磁盘目录。

### 免安装直接跑（开发调试用）
在 Maya Script Editor（Python）中执行：

```python
# 打开运动轨迹
exec(open(r"<你的路径>/maya_motion_trail_tool/launch_motion_trail.py", encoding="utf-8").read())

# 打开 IK ⇄ FK
exec(open(r"<你的路径>/maya_ik_to_fk_tool/launch_in_maya.py", encoding="utf-8").read())
```

---

## 目录说明

```text
MayaAnimTools/
├── install_to_maya.py              # 拖入视口安装（自动清旧版）
├── uninstall_from_maya.py          # 拖入视口 / 命令行卸载清理
├── CHANGELOG.md                    # 版本更新与修复日志
├── maya_ik_to_fk_tool/             # 双向 IK ⇄ FK 稀疏关键帧烘焙
│   ├── ik_fk_math.py               # 贝塞尔切线拟合与稀疏抽帧算法
│   ├── lz_rig_adapter.py           # 镜像矩阵求解、批量采样与写入
│   ├── fk_to_ik_solver.py          # FK → IK 对齐、极向量防翻转与批量烘焙
│   ├── rig_profiles.py             # 多绑定规范适配（AS / mGear / CN_Bip001）
│   ├── generic_rig_discovery.py    # 通用绑定连接图自动识别与诊断
│   ├── ik_fk_ui.py                 # PySide2 / PySide6 界面
│   └── launch_in_maya.py           # 本地调试入口
└── maya_motion_trail_tool/         # 3ds Max 风格 VP2 常驻轨迹
    ├── fluid_motion_trail_vp2_plugin.py  # VP2 GPU 绘制节点
    ├── motion_trail_core.py              # 常驻运行时与局部增量刷新
    ├── motion_trail_ui.py                # PySide2 / PySide6 界面
    └── launch_motion_trail.py            # 本地调试入口
```
