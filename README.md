# Dobot CR5A 单臂仿真与遥操作

本项目使用 X-Trainer 单主手遥操作 Isaac Sim 中的 Dobot CR5A + AG95，完成数据采集、训练与闭环推理。

![Dobot CR5A 单臂仿真初始姿态](assets/docs/initial_position.png)

## 项目结构

```text
CR5_Sim/
├── assets/             # CR5A、AG95、外观层和六套场景资产
├── simulation/         # Isaac Lab 任务、遥操作与推理代码
├── Dobot_Init/         # X-Trainer 主手驱动与配置
├── Data_Collections/   # 串口发现、标定和按键检查
├── scripts/            # 资产检查与 HDF5 转换工具
├── lerobot-main/       # 本项目验证使用的 LeRobot 版本
├── constants.py        # 启动配置
└── activate_sim.sh     # 仿真与数据采集入口
```

本项目基于 [embodied-dobot/x-trainer](https://github.com/embodied-dobot/x-trainer)、Isaac Lab、LeIsaac 和 LeRobot 开发。

## 任务列表
在 `constants.py` 中修改 `task`，重新启动仿真即可切换。

| task | 任务目标 |
| --- | --- |
| `pick_orange` | 将三颗橘子放入盘中 |
| `grasp_tube` | 把三支试管插入试管架 |
| `sort_package` | 将中国包裹放入国内箱，英美包裹放入国外箱 |
| `sort_parts` | 按良品和不良品分拣六个 Nova 外壳 |
| `assemble_nut` | 在三根立柱上各套一颗螺母 |
| `tea_set` | 将四只小茶杯直立摆放在茶盘上 |

`only_robot` 用于单独检查机械臂。

**机器人**：Dobot CR5A + DH-Robotics AG95

**观测**：7 维关节状态，以及 `wrist`、`front` 两路 640 × 480 RGB 图像。

**动作**：6 个 CR5A 关节目标和 1 个 AG95 主动关节目标，共 7 维。

**控制频率**：30 Hz

## 任务场景图

| **橘子装盘** `pick_orange` | **试管插架** `grasp_tube` |
| :---: | :---: |
| ![橘子装盘](assets/docs/pick_orange.png) | ![试管插架](assets/docs/grasp_tube.png) |

| **国内外包裹分拣** `sort_package` | **工业零件良品与不良品分拣** `sort_parts` |
| :---: | :---: |
| ![国内外包裹分拣](assets/docs/sort_package.png) | ![工业零件良品与不良品分拣](assets/docs/sort_parts.png) |

| **螺母装配** `assemble_nut` | **茶杯摆放** `tea_set` |
| :---: | :---: |
| ![螺母装配](assets/docs/assemble_nut.png) | ![茶杯摆放](assets/docs/tea_set.png) |

## 环境安装

仿真环境需要 Linux、NVIDIA 驱动、Isaac Sim 5.0 和与之匹配的 Isaac Lab。

```bash
python -m pip install --no-deps -e simulation/source
```

训练、转换和策略服务使用独立的 LeRobot 环境：

```bash
python -m pip install -e ./lerobot-main
python -m pip install h5py
```


启动前检查核心资产：

```bash
python scripts/check_assets.py
```

预期输出 `CR5A asset check: PASS`。

## 下载数据集和模型（pick_orange任务）

```bash
hf download Dobot-Official/CR5A-Pick_Orange \
  --repo-type dataset \
  --local-dir lerobot_datasets/cr5a_pick_orange_v1

hf download Dobot-Official/CR5A-act-Pick_Orange \
  --local-dir pretrained_model
```

- 数据集：[Dobot-Official/CR5A-Pick_Orange](https://huggingface.co/datasets/Dobot-Official/CR5A-Pick_Orange)
- ACT 模型：[Dobot-Official/CR5A-act-Pick_Orange](https://huggingface.co/Dobot-Official/CR5A-act-Pick_Orange)

## 启动遥操作与采集

在仿真环境中进入仓库根目录，编辑 `constants.py`，先选择一种遥操作方式，再按对应流程启动。

```python
task = "pick_orange"
teleop_mode = "keyboard"   # 使用实体主手时改为 "cr5a_master"
save_mode = True           # 只练习、不保存数据时改为 False
enable_cameras = True
dataset_layout = "per_episode"
```

### 键盘遥操

1. 设置 `teleop_mode = "keyboard"`，在仓库根目录运行 `source ./activate_sim.sh`。
2. 等终端显示 `Entering teleoperation loop`，点击 Isaac Sim 视口使其获得键盘焦点，再按键盘 `B` 开始控制。
3. 按下表调整关节和夹爪。按住按键持续运动，松开停止。反向时先按住 `Z`，再按对应控制键。
4. 完成一次操作后，按键盘 `N` 或 `R` 结束本轮。重置后再按 `B` 开始下一轮。

| 控制对象 | 正向 | 反向 |
| --- | --- | --- |
| J1、J2、J3 | `U`、`I`、`O` | `Z + U`、`Z + I`、`Z + O` |
| J4、J5、J6 | `J`、`K`、`L` | `Z + J`、`Z + K`、`Z + L` |
| AG95 夹爪 | `H` 闭合 | `Z + H` 张开 |

例如，按住 `U` 让 J1 正向转动，松开后按住 `Z + U` 让 J1 反向转动。

### X-Trainer 实体主手遥操

#### 首次接入主手

接好主手，在仓库根目录按 1 → 2 → 3 的顺序完成检查。串口和标定结果保存在 `Dobot_Init/master_teleop/config/master_runtime.yaml`。

**1. 检测串口**

```bash
python Data_Collections/master_teleop/collection/1_find_port.py
```

确认脚本识别到主手的串口、波特率和设备配置，并打印 `saved:`。

**2. 检查零位，按需标定**

```bash
python Data_Collections/master_teleop/collection/2_get_offset.py
```

默认仅检查，不改写偏置。对照脚本打印的目标关节角和当前读数，查看 `relative to target`。如果已有标定正确，直接进入第 3 步。

需要写入新偏置时，先将主手摆到配置的目标零位，完全张开夹爪并保持不动。运行下面的命令，核对姿态后按提示输入 `CALIBRATE` 确认写入。

```bash
python Data_Collections/master_teleop/collection/2_get_offset.py --calibrate --confirm
```

**3. 检查按键、锁定状态和关节角**

```bash
python Data_Collections/master_teleop/collection/3_just_buttonA.py
```

短按主手 `A` 解锁，逐个活动关节，观察 `current_deg` 和 `error_deg`。短按主手 `B` 检查终端是否收到按键事件。将主手移回目标姿态，看到 `status=HOME` 后短按 `A` 锁定，再按 `Ctrl+C` 退出检查脚本，释放串口。

#### 启动仿真

1. 设置 `teleop_mode = "cr5a_master"`，运行 `source ./activate_sim.sh`。
2. 等终端显示 `Entering teleoperation loop`，点击 Isaac Sim 视口。保持主手静止，按**键盘 B**，以主手和仿真机械臂的当前姿态建立相对参考。终端会打印 `clutch reference`。
3. 如果主手处于锁定状态，短按并松开**主手 A**。终端显示 `UNLOCKED` 后，移动主手控制机械臂，扣动扳机闭合夹爪，松开扳机张开夹爪。
4. 需要暂停跟随时，再短按主手 `A`，确认终端显示 `LOCKED`。录制开关由 `save_mode` 控制，无需按主手上的 `B`。
5. 按键盘 `N` 或 `R` 结束本轮。重置后先按键盘 `B` 重新建立参考。主手保留上一轮的锁定状态，已解锁时无需再按 `A`。

### 标记结果与保存数据

两种模式都使用**键盘**标记本轮结果。遥操时由操作者判断任务是否完成。

| 按键 | 操作 |
| --- | --- |
| `N` | 标记成功，结束本轮并重置 |
| `R` | 标记失败，结束本轮并重置 |

当 `save_mode = True` 且 `dataset_layout = "per_episode"` 时，成功和失败的演示都会保存。每轮生成一个以任务名和递增编号命名的 HDF5 文件。退出前先按 `N` 或 `R`，等终端显示 `Saved episode HDF5` 后再关闭仿真。

默认保存目录由 `constants.py` 中的 `dataset_file` 决定。六个任务统一使用 `datasets/<task>/`，例如抓橘子保存到 `datasets/pick_orange/`，夹试管保存到 `datasets/grasp_tube/`，茶具任务的首个文件为 `datasets/tea_set/LeIsaac-CR5A-TeaSet-v0_000000.hdf5`。

## 转换为 LeRobot 数据集

```bash
python scripts/convert_cr5_hdf5_to_lerobot.py \
  --input datasets/pick_orange \
  --output lerobot_datasets/cr5a_pick_orange_v1 \
  --repo-id local/cr5a_pick_orange \
  --strict
```

转换脚本默认只保留 `success=True` 的 episode，并检查状态、动作及两路 RGB 的帧数是否一致。

## 训练 ACT

```bash
lerobot-train \
  --dataset.repo_id=local/cr5a_pick_orange \
  --dataset.root=lerobot_datasets/cr5a_pick_orange_v1 \
  --dataset.eval_split=0.1 \
  --dataset.return_uint8=true \
  --policy.type=act \
  --policy.device=cuda \
  --policy.push_to_hub=false \
  --output_dir=outputs/train/cr5a_pick_orange_act_v1 \
  --job_name=cr5a_pick_orange_act_v1 \
  --steps=50000 \
  --batch_size=16 \
  --num_workers=8 \
  --log_freq=100 \
  --eval_steps=2000 \
  --max_eval_samples=512 \
  --save_freq=10000 \
  --wandb.enable=false
```

## 启动策略推理

使用两个终端。先启动 LeRobot 策略服务：

```bash
python -m lerobot.async_inference.policy_server \
  --host=127.0.0.1 \
  --port=5555 \
  --fps=30
```

服务端开始监听后，在第二个终端启动 Isaac Sim：

```bash
python simulation/scripts/evaluation/policy_inference.py \
  --task=LeIsaac-CR5A-PickOrange-v0 \
  --eval_rounds=10 \
  --step_hz=30 \
  --policy_host=127.0.0.1 \
  --policy_port=5555 \
  --policy_action_horizon=10 \
  --policy_device=cuda \
  --device=cpu \
  --enable_cameras \
  --policy_checkpoint_path=pretrained_model
```

推理过程中可按 `R` 手动重置当前 episode。
