# G1 机器人接入 PhyAgentOS 完整指南

> 本文档面向**零经验用户**，从零开始一步步完成 Unitree G1 人形机器人与 PhyAgentOS 的接入。
> 本方案仅支持 **MuJoCo 仿真环境**，不涉及真机控制。
> 预计耗时：30 分钟（取决于 Docker 配置）。

---

## 目录

1. [整体架构概览](#1-整体架构概览)
2. [准备工作](#2-准备工作)
3. [Docker 环境配置](#3-docker-环境配置)
4. [安装 G1 模块](#4-安装-g1-模块)
5. [配置 PhyAgentOS Target](#5-配置-phyagentos-target)
6. [启动 TargetWS 服务](#6-启动-targetws-服务)
7. [启动运行时并测试](#7-启动运行时并测试)
    - [7.1 Dry-Run 模式](#71-dry-run-模式)
    - [7.2 配置 LLM Provider](#72-配置-llm-provider)
    - [7.3 启动 PhyAgentOS 运行时](#73-启动-phyagentos-运行时)
    - [7.4 执行测试步骤](#74-执行测试步骤)
8. [常用命令速查](#8-常用命令速查)
9. [数据契约](#9-数据契约)
10. [常见问题排查](#10-常见问题排查)
11. [安全须知](#11-安全须知)

---

## 1. 整体架构概览

本文档描述如何将 Unitree G1 人形机器人 MuJoCo 仿真环境集成到 PhyAgentOS 认知-物理解耦运行时中。通过 TargetWS RPC 协议，G1 仿真被封装为远程目标，与 Agent/Policy 层完全解耦。

数据流：

```
PhyAgentOS Agent (PolicySkillRuntime)
  |
  | targetws://127.0.0.1:9003 (WebSocket + msgpack)
  v
G1RemoteTargetProxy (TargetWSClient)
  |
  v
G1TargetWSRuntime (server.py)
  + DDS Reader (_G1DDS)
      Sub: rt/lowstate <- unitree_mujoco.py
      Sub: rt/sportmodestate
      Pub: rt/lowcmd -> G1 关节控制指令
  |
  v
DDS Bus (ROS2 DDS, 容器内回环)
  |
  v
MuJoCo Physics Engine (unitree_mujoco.py)
  + MuJoCo Solver (mj_step)
  + DDS Bridge (unitree_sdk2py_bridge)
```

核心设计思想：

- **DDS 共享总线**：G1 TargetWS Server **不启动** MuJoCo 进程，而是加入 `unitree_mujoco.py` 已创建的 DDS 总线，通过 `rt/lowstate` 读取关节状态，通过 `rt/lowcmd` 发送控制指令
- **服务代理**：通过 TargetWS 协议（WebSocket）将 G1 仿真模拟态暴露为标准化接口
- **解耦架构**：PhyAgentOS Agent 不关心底层是仿真还是真机，统一通过 DDS + TargetWS 通信

## 2. 准备工作

### 2.1 软件要求

| 项目 | 要求 | 备注 |
|------|------|------|
| Docker | 20.10+ | 用于运行 G1 MuJoCo 仿真环境 |
| Docker Compose | v2+ | 用于编排容器 |
| Python | 3.8+ | TargetWS Server 运行环境 |
| Git | 已安装 | 克隆 unitree_sdk2_python |
| PhyAgentOS | 已安装 | 运行 G1 TargetProxy |

### 2.2 G1 MuJoCo 仿真环境

确保你已经有了 G1 的 MuJoCo 仿真代码（`unitree_mujoco.py`）。如果还没有，你需要：

1. G1 MuJoCo 模型 XML 文件
2. `simulate/unitree_mujoco.py` 仿真入口脚本
3. DDS 桥接层（unitree_sdk2py_bridge），负责 MuJoCo 状态映射到 DDS

> 这些文件通常需要你自己从 Unitree 官方 SDK 或 MuJoCo 社区获取。本文档假设这些文件已就位。

### 2.3 网络配置

G1 仿真环境运行在 Docker 容器内部。默认使用 DDS 回环接口（`lo`），容器内各进程可直接通信。

如果你计划从 Docker 容器外部连接 TargetWS（例如从宿主机运行 PhyAgentOS），需要确保端口映射：

```yaml
# docker-compose.yml
ports:
  - 9003:9003
```

## 3. Docker 环境配置

### 3.1 启动 MuJoCo 仿真容器

```bash
# 进入 G1 项目目录
cd /path/to/g1/docker

# 构建并启动容器（后台运行）
docker-compose up --build -d
```

> **注意**：本文档不涵盖 G1 MuJoCo 仿真环境的构建过程。你需要确保容器内有 MuJoCo 安装、unitree_mujoco.py 仿真脚本、DDS 桥接。

### 3.2 验证仿真容器运行

```bash
# 检查容器状态
docker ps | grep unitree_g1

# 进入容器
docker exec -it unitree_mujoco_sim bash

# 在容器内测仿真
cd /root && python3 simulate/unitree_mujoco.py &
sleep 5

---

## 4. 安装 G1 模块

将 G1 模块从本地目录复制到 PhyAgentOS 项目中。

### 4.1 复制文件

**Windows PowerShell 示例**：

```powershell
# 从 paos_g1_integration 复制到 PhyAgentOS
Copy-Item -Force -Recurse `
    "E:\PaaS文档\具身智能\g1\paos_g1_integration\runtime\*" `
    "E:\PaaS文档\具身智能\paos\PhyAgentOS\PhyAgentOS\runtime\"
```

**Linux 示例**：

```bash
cp -r paos_g1_integration/runtime/* PhyAgentOS/PhyAgentOS/runtime/
```

### 4.2 验证文件

```bash
# 确认文件已复制
ls PhyAgentOS/PhyAgentOS/runtime/targets/remote/g1/__init__.py
ls PhyAgentOS/PhyAgentOS/runtime/targets/remote/g1/server.py
ls PhyAgentOS/PhyAgentOS/runtime/targets/remote/g1/proxy.py
ls PhyAgentOS/PhyAgentOS/runtime/adapters/g1/__init__.py
ls PhyAgentOS/PhyAgentOS/runtime/adapters/g1/target_adapter.py
```

### 4.3 注册 Target

编辑 `PhyAgentOS/runtime/targets/factory.py`，追加以下内容：

```python
# 第 17 行（scout import 之后），添加：
from PhyAgentOS.runtime.targets.remote.g1.proxy import G1RemoteTargetProxy

# 第 100 行左右（build_scout 函数之后），添加：
def build_g1_remote_target_proxy(target: TargetSpec, client: TargetWSClient) -> G1RemoteTargetProxy:
    return G1RemoteTargetProxy(client, config=target.config)

# 第 111 行左右（register_remote_target_runtime 调用之后），添加：
register_remote_target_runtime("G1RemoteTargetProxy", build_g1_remote_target_proxy)
```

### 4.4 注册 Adapter

编辑 `PhyAgentOS/runtime/adapters/factory.py`，追加以下内容：

```python
# scout import 之后，添加：
from PhyAgentOS.runtime.adapters.g1.target_adapter import G1TargetAdapter

# 文件最后一行之前，添加：
register_target_adapter("target_adapter://g1_adapter", G1TargetAdapter)
```

### 4.5 验证模块

```bash
cd PhyAgentOS
python -c "
from PhyAgentOS.runtime.targets.remote.g1.proxy import G1RemoteTargetProxy
from PhyAgentOS.runtime.adapters.g1.target_adapter import G1TargetAdapter
print('G1 模块加载成功')
"
```

---

## 5. 配置 PhyAgentOS Target

### 5.1 编辑 TARGETS.md

打开 `PhyAgentOS/templates/TARGETS.md`，添加 G1 target 定义：

```yaml
- id: g1_simulation
  target_class: remote
  target_kind: simulation
  enabled: true
  workspace: ~/.PhyAgentOS/workspace
  supported_skillruntimes:
    - PolicySkillRuntime
  runtime:
    target_runtime: G1RemoteTargetProxy
    target_endpoint: targetws://127.0.0.1:9003
    target_adapter: target_adapter://g1_adapter
    runtime_contract_ref: configs/runtime/g1_contract.yaml
  config:
    control_mode: position
    max_steps: 300
    max_chunk_size: 50
    domain_id: 1
    interface: lo
    num_steps_wait: 10
```

### 5.2 配置说明

| 字段 | 默认值 | 说明 |
|------|--------|------|
| `target_endpoint` | `targetws://127.0.0.1:9003` | TargetWS 服务的地址和端口 |
| `control_mode` | `position` | 控制模式：position（位置控制）、velocity（速度控制）、torque（力矩控制） |
| `max_steps` | `300` | 每个 episode 的最大步数 |
| `max_chunk_size` | `50` | 单个 action chunk 的最大时间步长度 |
| `domain_id` | `1` | DDS Domain ID，必须与 `unitree_mujoco.py` 一致 |
| `interface` | `lo` | DDS 网络接口，同 Docker 容器用 `lo` |
| `num_steps_wait` | `10` | Reset 后等待 DDS 稳定帧数 |

### 5.3 配置 SkillRuntime

确保 `PhyAgentOS/templates/SKILLRUNTIME.md` 中包含 PolicySkillRuntime：

```yaml
- id: g1_policy_loop
  runtime: PolicySkillRuntime
  runtime_kind: policy
  loop_mode: rollout_episode_v1
  agent_exposure: constrained_target_tools
  supported_target_kinds:
    - simulation
```

---

## 6. 启动 TargetWS 服务

### 6.1 Dry-Run 模式（推荐首次测试）

**Dry-Run 模式**不依赖 DDS，仅测试 PhyAgentOS 与 TargetWS 之间的通信管道是否正常。

```bash
# 在 Docker 容器内启动（或在宿主机安装依赖后远程连接）
docker exec -it unitree_mujoco_sim bash
python3 -m PhyAgentOS.runtime.targets.remote.g1.server --port 9003
```

如果 DDS 不可用（例如 `unitree_mujoco.py` 未运行），Server 会自动降级（不会抛出异常），所有 DDS 操作将被跳过，观测数据返回零值（默认值），但仍可与 PhyAgentOS 正常通信。

**预期输出**：

```
[g1-target] listening 0.0.0.0:9003
```

**测试方法**：打开另一个终端，运行：

```python
python -c "
import asyncio
import websockets, msgpack

async def test():
    async with websockets.connect('ws://127.0.0.1:9003') as ws:
        payload = msgpack.packb({
            'version': 'phyagentos.runtime_rpc.v1',
            'type': 'target.describe',
            'session_id': 'test',
            'payload': {}
        })
        await ws.send(payload)
        resp = await ws.recv()
        data = msgpack.unpackb(resp, raw=False)
        print('G1 Runtime:', data['payload']['runtime'])
        print('Robot:', data['payload']['robot'])
        print('DOF:', data['payload']['dof'])

asyncio.run(test())
"
```

**预期输出**：

```
G1 Runtime: G1TargetWSRuntime
Robot: g1_29dof
DOF: 29
```

### 6.2 正常模式（连接 DDS）

确认 Dry-Run 正常后，**先启动 MuJoCo 仿真**，再启动 TargetWS：

```bash
# Terminal 1: 启动 MuJoCo 仿真
docker exec -it unitree_mujoco_sim bash
cd /root && python3 simulate/unitree_mujoco.py

# Terminal 2: 启动 TargetWS Server
docker exec -it unitree_mujoco_sim bash
python3 -m PhyAgentOS.runtime.targets.remote.g1.server --port 9003
```

**预期输出**：

```
[g1-target] DDS ready (domain=1, iface=lo)
[g1-target] listening 0.0.0.0:9003
[g1-target] ws connected
```

> **重要**：这个服务**必须始终保持运行**，PhyAgentOS 会通过它控制 G1 仿真。

---

## 7. 启动运行时并测试

### 7.1 Dry-Run 模式

Dry-Run 模式下，Server 返回零值观测，但所有 RPC 接口正常工作。适合测试 PhyAgentOS 与 G1 集成代码的通信管道。

**特点**：

- 不需要启动 MuJoCo 仿真
- 观测数据为零值（关节角度=0，IMU 四元数=[1,0,0,0] 等）
- 动作指令会被忽略（无实际 DDS 发送）
- 但 `describe`、`reset`、`observe`、`action_chunk` 等接口均正常返回

**适用场景**：

- 验证 G1 模块能否正确加载
- 测试 PhyAgentOS 与 G1 的通信协议
- 开发阶段的 Agent 策略验证

### 7.2 配置 LLM Provider

如果你希望通过**自然语言**与 G1 交互，需要配置 LLM 模型。

```bash
# 使用 OpenAI 模型
export OPENAI_API_KEY="your-api-key"
export OPENAI_MODEL="gpt-4o"

# 使用通义千问
export DASHSCOPE_API_KEY="your-dashscope-key"

# 或使用其他 LiteLLM 支持的模型
```

### 7.3 启动 PhyAgentOS 运行时

在**第一个终端**中，确认 TargetWS 服务正在运行：

```bash
# 检查服务是否在监听
nc -zv localhost 9003
```

在 PhyAgentOS 主环境中，启动运行时并连接 G1 Target：

```bash
cd PhyAgentOS

# 启动 PhyAgentOS 运行时
python -c "
from PhyAgentOS.runtime import Runtime
rt = Runtime()
rt.load_targets()
rt.load_skillruntimes()

session = rt.create_session(
    target_id='g1_simulation',
    skillruntime_id='g1_policy_loop',
    execution={
        'steps': [
            {'command': 'reset'}
        ]
    }
)
session.run()
"
```

### 7.4 执行测试步骤

#### 测试 1：确认连接

```yaml
execution:
  steps:
    - command: describe
```

**预期结果**：

返回 G1 基本信息：

```yaml
robot: g1_29dof
dof: 29
action_contract:
  shape: [T, 29]
  dtype: float32
```

#### 测试 2：重置仿真

```yaml
execution:
  steps:
    - command: reset
```

**预期结果**：

- G1 Reset 后回到初始姿态
- 返回初始观测数据（关节位置、速度、IMU）
- 如果 DDS 已连接，会先发送 0 力矩，等待 10 帧后再 reset

#### 测试 3：发送动作

```yaml
execution:
  steps:
    - command: action_chunk
      params:
        actions:
          - [0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
             0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
             0.0, 0.0, 0.0,
             0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
             0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
```

**预期结果**：

- 如果 DDS 已连接，G1 仿真会尝试移动到对应关节角度
- 返回执行状态和观测
- 累积奖励 = -sum(joint_pos^2)

#### 测试 4：自然语言控制 G1

当 G1 仿真和 TargetWS 正常连接后，自然语言控制的链路如下：

```
你说: "让 G1 站起来挥挥手"
  |
  v
paos agent 接收你的输入
  |
  v
Agent 的 LLM 理解意图
LLM 参考 EMBODIED.md + TARGETS.md
  |
  v
LLM 输出动作策略 -> 通过 PhyAgentOS runtime -> G1 Target
  |
  v
G1TargetWSRuntime 通过 DDS 下发控制指令 -> MuJoCo 仿真
  |
  v
观测数据通过 DDS 返回 -> G1TargetWSRuntime 构建观测
  |
  v
观测反馈给 Agent -> LLM 生成下一步动作
```

**使用方式**：

```bash
cd PhyAgentOS
paos agent -m "让 G1 执行一个抬手动作"
```

**Agent 推理流程**：

```
你说: "让 G1 挥手"

Agent 推理:
1. "挥手"需要：抬起手臂、左右摆动、放下手臂
2. 对应到 29 维动作空间：右臂关节 21-28（SHOULDER_PITCH 到 WRIST_YAW）
3. 生成动作序列（每帧 29 维向量）

执行步骤:
- action_chunk [T=50, 29] -> 抬起右臂
- action_chunk [T=50, 29] -> 左右摆动
- action_chunk [T=50, 29] -> 放下右臂
```

---

## 8. 常用命令速查

### TargetWS Server 管理

```bash
# 查看服务状态
docker ps | grep unitree_g1

# 在容器内启动 server
docker exec -it unitree_mujoco_sim bash
python3 -m PhyAgentOS.runtime.targets.remote.g1.server --port 9003

# 在容器内启动 server 并指定参数
python3 -m PhyAgentOS.runtime.targets.remote.g1.server \
  --host 0.0.0.0 \
  --port 9003 \
  --max-steps 500 \
  --num-steps-wait 15 \
  --control-mode position \
  --domain-id 1

# Dry-Run 模式（不依赖 DDS）
python3 -m PhyAgentOS.runtime.targets.remote.g1.server --port 9003 --dry-run

# 详细日志模式
python3 -m PhyAgentOS.runtime.targets.remote.g1.server --port 9003 --verbose
```

### 网络诊断

```bash
# 测试 TargetWS 服务是否监听
nc -zv localhost 9003

# 查看所有网络接口
ip addr show

# 查看 DDS 通道（在容器内）
ros2 topic list
```

### G1 29 个自由度关节索引

| 编号 | 左侧腿    | 编号 | 右侧腿    | 编号 | 躯干     | 编号 | 左侧臂     | 编号 | 右侧臂     |
| :--- | :-------- | :--- | :-------- | :--- | :------- | :--- | :--------- | :--- | :--------- |
| 0    | L_HIP_PITCH    | 6    | R_HIP_PITCH | 12   | WAIST_YAW  | 15   | L_SHOULDER_PITCH | 21   | R_SHOULDER_PITCH |
| 1    | L_HIP_ROLL     | 7    | R_HIP_ROLL  | 13   | WAIST_ROLL | 16   | L_SHOULDER_ROLL  | 22   | R_SHOULDER_ROLL  |
| 2    | L_HIP_YAW      | 8    | R_HIP_YAW   | 14   | WAIST_PITCH| 17   | L_SHOULDER_YAW   | 23   | R_SHOULDER_YAW   |
| 3    | L_KNEE         | 9    | R_KNEE      |      |            | 18   | L_ELBOW          | 24   | R_ELBOW          |
| 4    | L_ANKLE_PITCH  | 10   | R_ANKLE_PITCH|     |            | 19   | L_WRIST_ROLL     | 25   | R_WRIST_ROLL     |
| 5    | L_ANKLE_ROLL   | 11   | R_ANKLE_ROLL|      |            | 20   | L_WRIST_PITCH    | 26   | R_WRIST_PITCH    |
|      |              |      |             |      |            | 27   | L_WRIST_YAW      | 28   | R_WRIST_YAW      |

---

## 9. 数据契约

### 9.1 观测数据结构

G1 仿真每步返回以下观测字段（通过 DDS 从 MuJoCo 获取）：

| 字段 | 形状 | 类型 | 说明 |
|------|------|------|------|
| `joint_pos` | [29] | float32 | 关节角度（弧度） |
| `joint_vel` | [29] | float32 | 关节角速度（rad/s） |
| `joint_torque` | [29] | float32 | 电机估计力矩（N·m） |
| `imu_quat` | [4] | float32 | IMU 四元数 [w, x, y, z] |
| `imu_acc` | [3] | float32 | 加速度计（m/s²） |
| `imu_gyro` | [3] | float32 | 陀螺仪（rad/s） |
| `base_pos` | [3] | float32 | 底座三维位置（m） |
| `base_vel` | [3] | float32 | 底座三维速度（m/s） |
| `camera_rgb` | [240, 320, 3] | uint8 | RGB 摄像头图像（HWC 格式） |
| `camera_depth` | [240, 320] | uint8 | 深度图（H 格式） |

> **注意**：`camera_rgb` 和 `camera_depth` 目前返回零值数组。

### 9.2 动作数据格式

动作由 PhyAgentOS Agent 生成，通过 TargetWS RPC 发送到 G1 Server：

| 字段 | 类型 | 说明 |
|------|------|------|
| `actions` | [T, 29] float32 | 目标关节角度（每帧 29 维向量） |
| `chunk_id` | string | 动作块 ID（用于日志追踪） |

**控制模式**：

| 模式 | DDS mode | 含义 | 使用场景 |
|------|----------|------|----------|
| `position` | 0 | 发送目标关节角度 | 常规运动控制 |
| `velocity` | 1 | 发送目标关节速度 | 速度跟随 |
| `torque` | -1 | 发送目标力矩 | 高级力控 |

**PD 控制参数**（仅 position 模式）：

- kp = 50.0（位置增益）
- kd = 5.0（速度增益）
- tau = 0.0（无前馈力矩）

---

## 10. 常见问题排查

### Q1: DDS 连接失败

**症状**：`[g1-target] DDS init failed` 或 `[g1-target] DDS skipped: ...`

**原因**：

1. `unitree_mujoco.py` 未先启动
2. Domain ID 不匹配

**解决**：

```bash
# 确认 unitree_mujoco.py 已启动
docker exec unitree_mujoco_sim ps aux | grep mujoco

# 检查 Domain ID
# server.py --domain-id 参数 必须与 unitree_mujoco.py 一致
```

### Q2: DDS 无数据

**症状**：`[g1-target] DDS skipped: no data received`

**原因**：容器内 DDS 通道未建立

**解决**：

```bash
# 进入容器确认 DDS 通道
docker exec -it unitree_mujoco_sim bash
ros2 topic list | grep low
```

### Q3: 动作无响应

**症状**：发送动作后 G1 仿真不动

**原因**：

1. DDS 总线未连接
2. control_mode 与仿真环境不匹配

**解决**：

```bash
# 检查 DDS 连接状态
docker logs unitree_mujoco_sim 2>&1 | grep -i "g1\|dds\|lowcmd"

# 确认 control_mode 与仿真一致
docker exec unitree_mujoco_sim python3 -m PhyAgentOS.runtime.targets.remote.g1.server --port 9003 --control-mode position
```

### Q4: 动作形状报错

**症状**：`g1: expected [T,29], got ...`

**原因**：Policy 输出动作维度不是 [T, 29]

**解决**：确保 policy 输出 29 维关节位置向量

### Q5: TargetWS 连接超时

**症状**：`ConnectionRefusedError` 或 `Connection timed out`

**原因**：Server 未启动或端口被占用

**解决**：

```bash
# 检查端口
nc -zv localhost 9003

# 检查端口占用
ss -ulnp | grep 9003

# 如果被占用，找到进程并停止
lsof -i :9003
kill -9 <PID>

# 重新启动
docker exec -it unitree_mujoco_sim bash
python3 -m PhyAgentOS.runtime.targets.remote.g1.server --port 9003
```

### Q6: PhyAgentOS 运行时连接失败

**排查步骤**：

```bash
# 1. 确认 TargetWS 服务正在运行
nc -zv localhost 9003

# 2. 确认端口可访问
docker exec unitree_mujoco_sim nc -zv localhost 9003

# 3. 检查 TARGETS.md 配置
# enabled 是否为 true？
# target_endpoint 是否正确？

# 4. 检查 SkillRuntime 定义
# g1_policy_loop 是否存在？

# 5. 查看 PhyAgentOS 日志
tail -f /var/log/phyagentos/runtime.log
```

---

## 11. 安全须知

### 仿真环境注意事项

1. **测试环境**：在沙盒化 Docker 容器中运行，避免仿真问题影响宿主机
2. **仿真步长**：默认 DDS 回调频率为 100 Hz，建议控制循环 >= 0.01s
3. **关节限制**：虽然仿真环境无物理限制，建议遵循真实 G1 关节限位

### 安全参数

```
joint_pos 范围: [-3.14, 3.14]  弧度
joint_vel 范围: [-10.0, 10.0]  rad/s
max_steps: 300（每 episode）
max_chunk_size: 50（单 chunk）
```

所有参数超出合理范围会在 Proxy 层被自动校验并抛出 `TargetProtocolError`。

---

## Appendix A: 文件清单

以下是本方案涉及的所有关键文件：

| 文件 | 作用 |
|------|------|
| `PhyAgentOS/runtime/targets/remote/g1/server.py` | TargetWS 服务端（核心控制，~650 行） |
| `PhyAgentOS/runtime/targets/remote/g1/proxy.py` | 远程代理（含动作形状验证） |
| `PhyAgentOS/runtime/targets/remote/g1/__init__.py` | 模块入口 + 导出 |
| `PhyAgentOS/runtime/adapters/g1/target_adapter.py` | 运行时适配器（观测/动作转换） |
| `PhyAgentOS/runtime/adapters/g1/__init__.py` | 模块入口 |
| `PhyAgentOS/runtime/targets/factory.py` | Target 工厂（需手动注册 G1RemoteTargetProxy） |
| `PhyAgentOS/runtime/adapters/factory.py` | Adapter 工厂（需手动注册 G1TargetAdapter） |
| `PhyAgentOS/templates/TARGETS.md` | Target 注册定义 |
| `PhyAgentOS/templates/SKILLRUNTIME.md` | SkillRuntime 定义 |

## Appendix B: 数据契约详解

### 观测数据 JSON 示例

`targetws` 协议使用 msgpack 序列化，以下是 JSON 格式表示：

```json
{
  "version": "phyagentos.runtime_rpc.v1",
  "type": "target.observation",
  "session_id": "abc123",
  "target_id": "g1_sim_1",
  "seq": 1,
  "timestamp_ns": 1722086400000000000,
  "payload": {
    "observation_id": "g1_obs_0",
    "joint_pos": {"__ndarray__": true, "data": "...", "dtype": "<f4", "shape": [29]},
    "joint_vel": {"__ndarray__": true, "data": "...", "dtype": "<f4", "shape": [29]},
    "joint_torque": {"__ndarray__": true, "data": "...", "dtype": "<f4", "shape": [29]},
    "imu_quat": {"__ndarray__": true, "data": "...", "dtype": "<f4", "shape": [4]},
    "imu_acc": {"__ndarray__": true, "data": "...", "dtype": "<f4", "shape": [3]},
    "imu_gyro": {"__ndarray__": true, "data": "...", "dtype": "<f4", "shape": [3]},
    "base_pos": {"__ndarray__": true, "data": "...", "dtype": "<f4", "shape": [3]},
    "base_vel": {"__ndarray__": true, "data": "...", "dtype": "<f4", "shape": [3]},
    "camera_rgb": {"__ndarray__": true, "data": "...", "dtype": "|u1", "shape": [240, 320, 3]},
    "camera_depth": {"__ndarray__": true, "data": "...", "dtype": "|u1", "shape": [240, 320]},
    "g1": {
      "robot": "g1_29dof",
      "dof": 29,
      "step_index": 0,
      "control_mode": "position",
      "success": false
    }
  }
}
```

### RPC 消息类型

| RPC 类型 | 说明 | 返回类型 |
|----------|------|----------|
| `target.describe` | 获取 G1 运行时信息 | `target.describe` |
| `target.configure_session` | 配置会话 | `target.configure_session` |
| `target.start_session` | 启动会话 | `target.start_session` |
| `target.reset` | 重置仿真 | `target.observation` |
| `target.observe` | 获取观测 | `target.observation` |
| `target.action_chunk` | 发送动作块 | `target.action_chunk` |
| `target.execution_status` | 获取执行状态 | `target.execution_status` |
| `target.cancel` | 取消执行 | `target.cancel` |
| `target.close` | 关闭会话 | `target.close` |

## Appendix C: 术语表

| 术语 | 说明 |
|------|------|
| **TargetWS** | PhyAgentOS 的 Target WebSocket 协议，标准化的机器人控制接口 |
| **Target** | 代表一个物理或仿真机器人的抽象实体 |
| **SkillRuntime** | 定义机器人如何执行技能/命令的运行时环境 |
| **Target Adapter** | 将机器人特定数据转换为 PhyAgentOS 标准格式的适配器 |
| **DDS (Data Distribution Service)** | 开源的 DDS 中间件，用于机器人进程间通信 |
| **MuJoCo** | 高保真多体动力学物理引擎 |
| **Dry-Run** | 模拟模式，不连接 DDS/仿真，用于测试通信管道 |
| **Constrained Tools** | 受限制的工具集，仅暴露安全的子集给 Agent |
| **Action Chunk** | 时间步长的动作序列，格式为 [T, 29] 的浮点数组 |
| **PD Control** | 比例-微分控制，G1 position 模式使用 kp=50, kd=5 |

## Appendix D: 故障排查流程图

```
G1 无法连接
    |
    +-- 1. unitree_mujoco.py 是否已启动？
    |   +-- 否 -> 启动 MuJoCo 仿真
    |   +-- 是 -> 继续
    |                   |
    +-- 2. DDS 初始化是否成功？
    |   +-- 否 -> 检查 domain_id 是否一致
    |   +-- 是 -> 继续
    |                   |
    +-- 3. TargetWS 服务是否运行？
    |   +-- 否 -> 启动 server.py
    |   +-- 是 -> 继续
    |                   |
    +-- 4. nc -zv localhost 9003 是否通？
    |   +-- 否 -> 检查端口占用、防火墙
    |   +-- 是 -> 继续
    |                   |
    +-- 5. TARGETS.md enabled 是否为 true？
    |   +-- 否 -> 改为 true
    |   +-- 是 -> 继续
    |                   |
    +-- 6. Action 是否被正确接收？
        +-- 否 -> 检查动作形状 [T, 29]
        +-- 是 -> 查看 G1 日志排查
```

---

**文档版本**: v1.0
**最后更新**: 2026-07-27
```
