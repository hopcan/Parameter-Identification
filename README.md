# reBot 机械臂静态与动力学参数辨识工程（DM / RS）

## B601 模型版本和离线复核

静态和动态阶段均按 [Seeed reBot-DevArm 1919ee6](https://github.com/Seeed-Projects/reBot-DevArm/tree/1919ee616ff7fbdb773c52b456fd2060cbef45d7/reBot_Arm_description) 的关节坐标、轴向、限位和惯量生成。保留本项目的固定夹爪网格及 `end_link` 名称。两指在零行程锁定，掌座和两指的合成惯量只计入一次。两款模型的无质量随动齿轮不占独立自由度。RS 的 J2、J3 下限均为 0 rad，J4 下限为 −1.57 rad，J6 范围为 ±3.14 rad。采集时仍取模型、硬件配置和采样范围的交集。

已有官方仓库的本地副本时，可在本仓库根目录做只读复核。需要 NumPy、Pinocchio 和 MuJoCo。

```bash
python tools/sync_b601_models.py ../reBot-DevArm --check
```

去掉 `--check` 会重建两个阶段的四组固定夹爪 URDF 和 MJCF。工具会核对上游文件摘要，并比较关节范围、末端位姿、重力矩和质量矩阵。它不修改采集记录或辨识文件。

仓库内的实机示例参数和两个 `*_identified.urdf` 由随仓库提供的历史记录离线重新拟合。更新模型后，建议使用本机记录重新运行静态辨识、动态辨识和 URDF 导出。旧抓取点和采集轨迹需要在新坐标系下复核。导出的 URDF 包含等效惯量和关节摩擦；独立重力回归系数和常量偏置保留在 NPZ 中。

本仓库整合了 **ReBot B601-DM (`dm`)** 与 **ReBot B601-RS (`rs`)** 两款 6 轴机械臂的**静态重力参数辨识**与**两阶段动力学参数辨识与轨迹控制**流水线，覆盖：
1. **阶段一（静态辨识）**：MuJoCo 采样 → 安全过滤/路径规划 → 仿真回放 → 实机双向采集 → 静态重力辨识（**实机结果自动同步至动力学仓库**）→ 重力补偿验证
2. **阶段二（动力学辨识与控制）**：激励轨迹生成 → 实机轨迹采集 → 两阶段无 CAD 物理可行性 SDP 动力学辨识 → 重力补偿测试 → 100 Hz 测地线 / MoveL 直线控制 → 物理可实现 URDF 导出

---

## 目录结构

```text
Parameter Identification/
├── Static-Parameter-Identification/        # 阶段 1：静态重力参数辨识
│   ├── config/                             # DM / RS 电机限位与重力模式配置
│   ├── reBot-B601_DM_fixend/               # DM URDF / MJCF / Mesh
│   ├── reBot-B601-RS_fixend/               # RS URDF / MJCF / Mesh
│   ├── results/                            # 静态仿真/实机数据与辨识结果 (id_dm / id_rs)
│   ├── src/                                # 静态采样、导出、回放、采集、辨识与重力补偿脚本
│   └── README.md                           # 静态辨识子项目文档
│
├── Dynamic-Parameter-Identification/       # 阶段 2：动力学参数辨识与控制
│   ├── config/                             # DM / RS 采集、重力补偿与轨迹控制配置
│   ├── reBot-B601_DM_fixend/               # DM URDF / MJCF / Mesh
│   ├── reBot-B601-RS_fixend/               # RS URDF / MJCF / Mesh
│   ├── result/
│   │   ├── static_id/                      # 静力学实机辨识结果（阶段 1 实机模式自动同步至此）
│   │   ├── generate_traj/                  # 激励轨迹 (.csv / .npz)
│   │   ├── sim_<model>/                    # MuJoCo 仿真基准数据
│   │   ├── hardware_<model>/               # 实机轨迹采集记录
│   │   └── ident_<model>_<mode>/           # 动力学辨识参数、报告与拟合图
│   ├── src/                                # 激励轨迹、实机采集、SDP 辨识、测地线控制与 URDF 导出
│   └── README.md                           # 动力学辨识子项目文档
│
├── .gitignore
└── README.md                               # 本文件（联合总览、DM/RS 示例与参数速查）
```

> **实机结果自动同步机制**：在 `Static-Parameter-Identification` 中运行实机静态辨识（`src/identify_static.py`，未加 `--sim`）时，输出的 `<model>_static_<method>.npz` 和 `<model>_static_<method>.png` 会同时写入：
> - `Static-Parameter-Identification/results/id_<model>/real/`
> - `Dynamic-Parameter-Identification/result/static_id/id_<model>/real/`
>
> 动力学阶段 `--mode real` 会直接读取该目录，无需手动复制。

---

## 环境依赖与硬件通信

- **Python**：`>= 3.10`（推荐 Conda / Miniforge）
- **核心依赖**：`numpy`、`scipy`、`pinocchio`、`mujoco`、`pyyaml`、`matplotlib`、`motorbridge`（纯仿真/离线辨识可不装 `motorbridge`）

```powershell
conda create -n rebot_id python=3.10 -y
conda activate rebot_id
conda install -c conda-forge pinocchio -y
pip install scipy mujoco pyyaml matplotlib motorbridge
```

| 型号 | 通信方式 (`--transport`) | 默认通道 (`--channel`) | 默认串口波特率 (`--baudrate`) | J2 / J3 工作方向 |
|---|---|---|---|---|
| **DM** (`--model dm`) | `serial`（默认） / `pcan` | `serial` -> `COM16`（Ubuntu 下为 `/dev/ttyACM*`）；`pcan` -> `can0` | `921600` | 负值 `[-3.8, 0]` |
| **RS** (`--model rs`) | `pcan`（仅支持 `pcan`） | `can0` | — | 正值 `[0, 3.14]` |

> **Ubuntu 串口说明**：在 Ubuntu 下使用 DM 串口模式时，设备名通常为 `/dev/ttyACM*`（如 `/dev/ttyACM0`），请显式传入 `--channel /dev/ttyACM0`（替代 Windows 默认的 `COM16`），并确认已授予串口读写权限（如将用户加入 `dialout` 组）。

---

## 阶段一：静态重力参数辨识（`Static-Parameter-Identification`）

> 以下命令均在**仓库根目录**（两个子项目的同级目录）下运行。

### 1.1 生成静态位形与仿真数据（`Static-Parameter-Identification/src/robot_arm_joint_generator.py`）

#### DM 示例
```powershell
python Static-Parameter-Identification/src/robot_arm_joint_generator.py --model dm --poses 100 --headless
```

#### RS 示例
```powershell
python Static-Parameter-Identification/src/robot_arm_joint_generator.py --model rs --poses 100 --headless
```

**重要可改参数与默认值**：
- `--poses`：目标安全位形数
- `--qmin` / `--qmax`：6 关节采样下限 / 上限（逗号分隔；默认 1 号关节为 `[-1.4, 1.4]`，其余关节随模型与电机限位）
- `--hw-config`：电机限位配置 yaml（默认随 `--model` 自动加载 `config/rebotDM.yaml` 或 `config/rebotRS.yaml`，可用 `--no-hw-config` 关闭）
- `--joint-margin`：关节限位内缩余量（默认 `0.06 rad`）
- `--min-z` / `--max-z`：末端高度范围（默认 `0.12 m` / `0.65 m`，`<=0` 不限）
- `--max-reach`：最大水平伸出半径（默认 `0.55 m`，`<=0` 不限）
- `--collision-dist`：自碰撞最小允许距离（默认 `0.01 m`）
- `--headless`：无头模式运行（不弹出 MuJoCo 窗口）

---

### 1.2 导出实机安全计划（`Static-Parameter-Identification/src/export_hardware_joints.py`）

#### DM 示例
```powershell
python Static-Parameter-Identification/src/export_hardware_joints.py --model dm
```

#### RS 示例
```powershell
python Static-Parameter-Identification/src/export_hardware_joints.py --model rs
```

**重要可改参数与默认值**：
- `--model`：`dm` 或 `rs`（本脚本默认 `rs`）
- `--joint-margin`：关节安全余量（默认 `0.05 rad`）
- `--collision-dist`：自碰撞剔除阈值（默认 `0.02 m`，可按需调大如 `0.025`）
- `--min-z` / `--max-z` / `--max-reach`：笛卡尔包络限制（默认 `None`，使用模块内置默认值）
- `--vmax` / `--amax`：轨迹规划峰值速度 / 加速度（默认 `0.5 rad/s` / `1.0 rad/s²`）
- `--hold`：单点驻留时长（默认 `2.0 s`）
- `--sample-dt`：稠密轨迹采样步长（默认 `0.01 s`）
- `--max-waypoints`：最大导出的路径点数（默认 `None` 全量）

---

### 1.3 仿真回放检查（`Static-Parameter-Identification/src/play_hw_static_plan.py`）

#### DM 示例
```powershell
python Static-Parameter-Identification/src/play_hw_static_plan.py --model dm --speed 8
```

#### RS 示例
```powershell
python Static-Parameter-Identification/src/play_hw_static_plan.py --model rs --speed 8
```

两份 `*_hw_static_plan.csv` 均保留原有顺序和 ±0.10 rad 双向预偏移。下表列出为改善净空而调整的采样目标。`order` 从 0 开始计数。

| 机型 | order | source_index | 调整的关节 | 原值 → 新值（rad） | 需复核的位置 |
| --- | --- | --- | --- | --- | --- |
| RS | 32 | 44 | J3 | 0.13375464 → 0.19375464 | 负向预偏移时，腕部外壳靠近电机外壳 |
| RS | 81 | 38 | J3 | 0.32265655 → 0.38265655 | 负向预偏移时，腕部外壳靠近螺钉 |
| DM | 93 | 69 | J5 | 0.81685771 → 0.97685771 | 从 92 到 93 的正向预偏移位途中，夹爪底座靠近 link1 |

采集器按 0.06 rad 的关节限位余量裁剪预偏移。RS 回放默认使用该值，DM 回放时可传 `--margin 0.06` 来复现采集器的预偏移位。DM 采集器分别下发各轴目标，实际转场可能与回放插值不同。

重新导出计划会覆盖这些调整。原始仿真数据、历史轨迹和实测记录保持不变。切换计划后请重新核对双向接近、转场和回零的净空，并分开保存不同计划的采集数据。

**重要可改参数与默认值**：
- `--model`：`dm`（默认）或 `rs`
- `--speed`：播放倍速（默认 `4.0`）
- `--hold`：位形停留时间（默认 `1.0 s`）
- `--vmax` / `--amax`：回放插值速度 / 加速度（默认 `0.5 rad/s` / `1.0 rad/s²`）
- `--delta`：双向预偏移角度（默认 `0.10 rad`）
- `--margin`：预偏移位形距关节限位的余量（RS 默认 `0.06 rad`，DM 默认 `0.04 rad`）
- `--collision-tol`：碰撞检测容差（默认 `0.005 m`）
- `--check-only`：仅做离线碰撞检查，不打开可视化

---

### 1.4 实机双向采集（`Static-Parameter-Identification/src/rebot_arm_collect_data.py`）

#### DM 示例
```powershell
# 串口（Windows 默认 COM16，Ubuntu 下传 --channel /dev/ttyACM0）
python Static-Parameter-Identification/src/rebot_arm_collect_data.py --model dm --transport serial --channel COM16

# PCAN（默认 can0）
python Static-Parameter-Identification/src/rebot_arm_collect_data.py --model dm --transport pcan --channel can0
```

#### RS 示例
```powershell
# RS 仅支持 PCAN（默认 can0），自动启用平滑中间插值
python Static-Parameter-Identification/src/rebot_arm_collect_data.py --model rs --channel can0
```

**重要可改参数与默认值**：
- `--model`：`dm`（默认）或 `rs`
- `--transport`：`serial` 或 `pcan`（默认随型号：`dm -> serial`，`rs -> pcan`）
- `--channel`：通信通道（默认 `serial -> COM16`，`pcan -> can0`）
- `--baudrate`：串口波特率（默认 `921600`）
- `--max-poses`：均匀抽取的最多采集位姿数（默认 `100`，`0` 为全量）
- `--vmax`：RS 中间插值峰值速度（默认 `0.4 rad/s`）
- `--plan` / `--out`：自定义输入计划 CSV / 输出数据 CSV（默认 `results/hardware_<model>/<model>_joint_angles.csv`）

---

### 1.5 静态参数辨识与自动同步（`Static-Parameter-Identification/src/identify_static.py`）

#### DM 示例
```powershell
# 实机辨识（默认读取 results/hardware_dm/dm_joint_angles.csv，并自动同步至动力学仓库）
python Static-Parameter-Identification/src/identify_static.py --model dm

# 仿真数据验证（不触发向动力学实机目录同步）
python Static-Parameter-Identification/src/identify_static.py --model dm --sim
```

#### RS 示例
```powershell
# 实机辨识（默认读取 results/hardware_rs/rs_joint_angles.csv，并自动同步至动力学仓库）
python Static-Parameter-Identification/src/identify_static.py --model rs

# 仿真数据验证
python Static-Parameter-Identification/src/identify_static.py --model rs --sim
```

**重要可改参数与默认值**：
- `--model`：`dm`（默认）或 `rs`
- `--sim`：使用仿真数据 `results/sim_<model>/<model>_static_records.npz`（默认关闭，读取实机 CSV）
- `--method`：辨识求解器，`robust_wls`（默认）、`ols`、`huber`
- `--k-coulomb`：库仑摩擦平滑因子（默认 `300.0`）
- `--joint-weights`：6 关节额外权重（默认 `"1,1,1,1,1,1"`，如放大 J4 可设 `"1,1,1,3,1,1"`）
- `--no-offset` / `--no-scale`：关闭常值力矩偏置 / 关闭每关节行归一化（默认均开启）
- `--data-path` / `--results-dir` / `--urdf`：自定义输入数据、输出目录或 URDF

---

### 1.6 静态重力补偿验证（可选，`Static-Parameter-Identification/src/rebot_arm_id_gravity_compensation.py`）

#### DM 示例
```powershell
python Static-Parameter-Identification/src/rebot_arm_id_gravity_compensation.py --model dm --transport serial --channel COM16
```

#### RS 示例
```powershell
python Static-Parameter-Identification/src/rebot_arm_id_gravity_compensation.py --model rs --channel can0
```

**重要可改参数与默认值**：
- `--model`：`dm`（默认）或 `rs`
- `--transport` / `--channel` / `--baudrate`：同实机采集脚本
- `--method`：加载哪种方法的结果，`robust_wls`（默认）、`ols`、`huber`
- `--sim`：改读 `results/id_<model>/sim/`（默认读取 `real/`）
- `--npz` / `--config` / `--urdf`：显式指定辨识 `.npz`、重力配置文件或 URDF
- `--no-bias`：不叠加辨识出的常值偏置（默认叠加）

---

## 阶段二：动力学参数辨识与轨迹控制（`Dynamic-Parameter-Identification`）

> 以下命令同样在**仓库根目录**（两个子项目的同级目录）下运行。

### 2.1 生成激励轨迹与仿真数据（`Dynamic-Parameter-Identification/src/dynamic_joint_generator.py`）

#### DM 示例
```powershell
python Dynamic-Parameter-Identification/src/dynamic_joint_generator.py --model dm --headless
```

#### RS 示例
```powershell
python Dynamic-Parameter-Identification/src/dynamic_joint_generator.py --model rs --headless
```

**重要可改参数与默认值**：
- `--model`：`dm` 或 `rs`
- `--headless`：无头模式生成（不弹出 MuJoCo 可视化窗口）
- DM 轨迹默认写入 `result/generate_traj/`，RS 新生成的候选轨迹写入 `result/rs_candidates/`。仿真数据仍写入 `result/sim_<model>/`，对应本次生成的轨迹。

---

### 2.2 实机动力学轨迹采集（`Dynamic-Parameter-Identification/src/collect_hardware_dynamic.py`）

**RS 默认采集计划**使用 `result/generate_traj/` 下的五段训练轨迹和独立验证轨迹，无需先执行 2.1。原第 4 段有夹爪座接触连杆的风险，已移除该段及两侧过渡。新生成的候选轨迹须单独复核并通过 `--traj` 指定。[路径变更和离线复核](Dynamic-Parameter-Identification/README.md#rs-默认采集计划)。

#### DM 示例
```powershell
# 1. 离线检查轨迹连续性
python Dynamic-Parameter-Identification/src/collect_hardware_dynamic.py --model dm --split train --dry-run

# 2. 串口正式采集训练集与验证集（初次上机建议先 --speed 0.5 试跑；Ubuntu 下传 --channel /dev/ttyACM0）
python Dynamic-Parameter-Identification/src/collect_hardware_dynamic.py --model dm --split train --transport serial --channel COM16 --speed 1.0
python Dynamic-Parameter-Identification/src/collect_hardware_dynamic.py --model dm --split val --transport serial --channel COM16 --speed 1.0
```

#### RS 示例
```powershell
# 1. 离线检查轨迹连续性
python Dynamic-Parameter-Identification/src/collect_hardware_dynamic.py --model rs --split train --dry-run

# 2. PCAN 正式采集训练集与验证集（初次上机建议先 --speed 0.5 试跑）
python Dynamic-Parameter-Identification/src/collect_hardware_dynamic.py --model rs --split train --channel can0 --speed 1.0
python Dynamic-Parameter-Identification/src/collect_hardware_dynamic.py --model rs --split val --channel can0 --speed 1.0
```

**重要可改参数与默认值**：
- `--model`：`dm`（默认）或 `rs`
- `--split`：`train`（默认）或 `val`
- `--transport` / `--channel` / `--baudrate`：`dm` 默认 `serial` / `COM16` / `921600`；`rs` 默认 `pcan` / `can0`
- `--speed`：轨迹执行倍速（默认 `1.0`；试跑建议 `0.5`）
- `--send-vel-ff`：RS MIT 模式下同时发送期望速度前馈（默认关闭，仅发位置）
- `--no-return-home`：采集结束后不自动回零位
- `--dry-run`：仅离线检查轨迹与插值，不连真机

---

### 2.3 两阶段物理可行性动力学辨识（`Dynamic-Parameter-Identification/src/identify_dynamics.py`）

> 实机模式（`--mode real`）会自动读取阶段一同步过来的 `result/static_id/id_<model>/real/<model>_static_robust_wls.npz`。

#### DM 示例
```powershell
# 仿真基准验证
python -u Dynamic-Parameter-Identification/src/identify_dynamics.py --model dm --mode sim --no-plot

# 实机两阶段 SDP 辨识
python -u Dynamic-Parameter-Identification/src/identify_dynamics.py --model dm --mode real --vel-mode diff --trim-edges 80 --filter-cutoff 2.5
```

#### RS 示例
```powershell
# 仿真基准验证
python -u Dynamic-Parameter-Identification/src/identify_dynamics.py --model rs --mode sim --no-plot

# 实机两阶段 SDP 辨识
python -u Dynamic-Parameter-Identification/src/identify_dynamics.py --model rs --mode real --vel-mode diff --trim-edges 100 --filter-cutoff 2.5
```

**重要可改参数与默认值**：
- `--model`：`rs`（默认）或 `dm`
- `--mode`：`sim`（默认）或 `real`
- `--static-params`：手动指定静力学 `.npz` 路径（`real` 模式默认自动加载 `result/static_id/id_<model>/real/<model>_static_robust_wls.npz`）
- `--method`：最小二乘方式，`wls`（默认）或 `ols`
- `--vel-mode`：速度/加速度计算方式，`diff`（`real` 默认中心差分）、`raw`（`sim` 默认）、`fourier`（傅里叶解析求导）
- `--filter-cutoff` / `--filter-order`：零相位巴特沃斯低通截止频率（`sim` 默认 `0` 关闭，`real` 默认 `5.0 Hz`）与阶数（默认 `4`）
- `--trim-edges`：滤波/微分后首尾裁切帧数（`sim` 默认 `0`，`real` 默认 `15`）
- `--coulomb-v0`：库仑摩擦平滑阈值 `tanh(qd / v0)`（默认 `0.05 rad/s`）
- `--ensure-spd` / `--no-ensure-spd`：是否强制伪惯量正定保证 $M_{\text{id}}(q) \succ 0$（`real` 默认开启，`sim` 默认关闭）
- `--include-friction` / `--no-friction` / `--allow-neg-friction`：控制粘性/库仑摩擦辨识与非负约束（`real` 默认开启非负摩擦辨识）
- `--include-bias`：额外辨识关节常值力矩偏置（默认关闭）
- `--check-only` / `--no-plot` / `--output-dir`：仅诊断、跳过绘图、自定义输出目录（默认 `result/ident_<model>_<mode>`）

---

### 2.4 实机重力补偿 / 零力拖动测试（`Dynamic-Parameter-Identification/src/gravity_compensation_test.py`）

> 使用前确认 `Dynamic-Parameter-Identification/config/rebotDM_gravity.yaml` / `rebotRS_gravity.yaml` 为 `MIT` 模式且 `kp: 0.0, kd: 0.0`。

#### DM 示例
```powershell
# 离线核对力矩
python Dynamic-Parameter-Identification/src/gravity_compensation_test.py --model dm --dry-run

# 实机重力悬停（串口 COM16；Ubuntu 下传 --channel /dev/ttyACM0）
python Dynamic-Parameter-Identification/src/gravity_compensation_test.py --model dm --transport serial --channel COM16

# 叠加 30% 库仑摩擦补偿（DM 摩擦较大，建议从 0.3 起调）
python Dynamic-Parameter-Identification/src/gravity_compensation_test.py --model dm --transport serial --channel COM16 --fc-scale 0.3
```

#### RS 示例
```powershell
# 离线核对力矩
python Dynamic-Parameter-Identification/src/gravity_compensation_test.py --model rs --dry-run

# 实机重力悬停（PCAN can0）
python Dynamic-Parameter-Identification/src/gravity_compensation_test.py --model rs --channel can0
```

**重要可改参数与默认值**：
- `--model` / `--transport` / `--channel` / `--baudrate`：同上
- `--scale`：重力补偿缩放系数（默认 `1.0`；若略上飘可调 `0.92~0.98`）
- `--fc-scale`：库仑摩擦补偿比例（默认 `0.0` 关闭；DM 可尝试 `0.3~0.5`）
- `--fc-v0`：库仑摩擦平滑速度阈值（默认 `0.10 rad/s`）
- `--soft-kd`：软件阻尼系数（默认 `0.0 Nm·s/rad`）
- `--ramp-time`：启动力矩软斜坡拉升时长（默认 `1.0 s`）
- `--no-bias`：强制不叠加偏置（默认自动与 `.npz` 一致）
- `--dry-run`：离线测试，不连真机

---

### 2.5 100 Hz 交互式测地线与直线轨迹控制（`Dynamic-Parameter-Identification/src/interactive_geodesic_control.py`）

> 运行前确认 `Dynamic-Parameter-Identification/config/rebotDM_traj.yaml` / `rebotRS_traj.yaml` 中 `MIT` 增益 `kp / kd` 为非零闭环值。

#### DM 示例
```powershell
# 实机控制（串口 COM16；Ubuntu 下传 --channel /dev/ttyACM0）
python Dynamic-Parameter-Identification/src/interactive_geodesic_control.py --model dm --transport serial --channel COM16

# 离线 MuJoCo 3D 预览
python Dynamic-Parameter-Identification/src/interactive_geodesic_control.py --model dm --dry-run
```

#### RS 示例
```powershell
# 实机控制（PCAN can0）
python Dynamic-Parameter-Identification/src/interactive_geodesic_control.py --model rs --channel can0

# 离线 MuJoCo 3D 预览
python Dynamic-Parameter-Identification/src/interactive_geodesic_control.py --model rs --dry-run
```

**重要可改参数与默认值**：
- `--model`：`dm`（默认）或 `rs`
- `--transport` / `--channel` / `--baudrate`：通信方式与通道
- `--duration`：默认单段运动时长（默认 `3.0 s`）
- `--dt`：轨迹下发步长（默认 `0.01 s`，即 `100 Hz`）
- `--knots`：测地线内部节点数（默认 `10`）
- `--no-ff`：启动时关闭动力学前馈（纯 PD，默认开启前馈）
- `--dry-run` / `--no-viewer`：离线 MuJoCo 预览 / 关闭 3D 窗口

交互终端常用指令：`q1,...,q6 [t]`（关节测地线）、`xyz x,y,z [t]`（位置测地线）、`pose x,y,z,r,p,y [t]`（6D 位姿测地线）、`movel x,y,z [t]` 或 `movel x,y,z,r,p,y [t]`（直线轨迹）、`home`、`pos`、`ff on/off`、`q`。

---

### 2.6 导出物理可实现的 URDF（`Dynamic-Parameter-Identification/src/export_identified_urdf.py`）

#### DM 示例
```powershell
# 默认读取 Dynamic-Parameter-Identification/result/ident_dm_real/dm_real_identified_params.npz
python Dynamic-Parameter-Identification/src/export_identified_urdf.py --model dm
```

#### RS 示例
```powershell
# 默认读取 Dynamic-Parameter-Identification/result/ident_rs_real/rs_real_identified_params.npz
python Dynamic-Parameter-Identification/src/export_identified_urdf.py --model rs
```

**重要可改参数与默认值**：
- `--model`：`dm` 或 `rs`
- `--params` / `--out`：自定义输入辨识 `.npz` 路径与输出 `.urdf` 路径
- `--no-friction-tag`：保留原关节 `<dynamics>` 标签，不回写摩擦参数

默认导出路径：
- DM：`reBot-B601_DM_fixend/urdf/reBot-DevArm_identified.urdf`
- RS：`reBot-B601-RS_fixend/urdf/ReBot_Arm_RS_identified.urdf`

---

## 注意事项

1. **DM 与 RS 关节符号不可混用**：RS 的 `J2 / J3` 为正 `[0, 3.14]`，DM 的 `J2 / J3` 为负 `[-3.8, 0]`。
2. **配置文件不可混用**：重力补偿模式使用 `*_gravity.yaml`（`kp=0, kd=0`），轨迹跟踪控制使用 `*_traj.yaml`（非零 `kp / kd`）。
3. **详细排障与算法说明**：请分别查阅 [Static-Parameter-Identification/README.md](Static-Parameter-Identification/README.md) 与 [Dynamic-Parameter-Identification/README.md](Dynamic-Parameter-Identification/README.md)。
