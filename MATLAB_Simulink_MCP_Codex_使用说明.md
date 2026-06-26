# Codex 使用 MATLAB / Simulink MCP 工具链说明

本文记录在 Codex 中使用 MATLAB MCP Server 与 Simulink Agentic Toolkit 的日常步骤、更新方法和常见问题处理。当前工程已验证：Codex 可以通过 MCP 连接 MATLAB，读取 Simulink 模型、执行 `model_check`，并运行扰动力矩仿真脚本。

## 1. 当前推荐配置

Codex 的 MATLAB MCP 配置文件位于：

```text
C:\Users\peng\.codex\config.toml
```

推荐配置如下：

```toml
[mcp_servers.matlab]
command = "C:/Users/peng/.matlab/agentic-toolkits/bin/matlab-mcp-server.exe"
args = ["--matlab-session-mode=existing", "--extension-file=C:/Users/peng/.matlab/agentic-toolkits/simulink/tools/tools.json"]
tool_timeout_sec = 600
env_vars = ["WINDIR"]
```

说明：

- `matlab-mcp-server.exe` 是新版 MATLAB MCP Server。
- `--matlab-session-mode=existing` 表示 Codex 只连接已经打开并共享的 MATLAB 会话。
- `--extension-file=...tools.json` 用于启用 Simulink Agentic Toolkit 的 `model_overview`、`model_check`、`model_read` 等工具。
- `env_vars = ["WINDIR"]` 是 Windows 下给 Codex MCP 子进程使用 Simulink 时建议保留的环境变量。

## 2. 每次使用前的步骤

### 第一步：打开 MATLAB

先手动打开 MATLAB 桌面端。

### 第二步：初始化 Simulink Agentic Toolkit

在 MATLAB 命令行执行：

```matlab
addpath("C:\Users\peng\.matlab\agentic-toolkits\simulink")
satk_initialize
```

看到类似下面结果即可：

```text
Simulink Agentic Toolkit - Installation Check
Result: PASS
```

`satk_initialize` 会完成三件事：

- 将 Simulink Agentic Toolkit 工具加入 MATLAB path；
- 调用 `shareMATLABSession()`，让 Codex MCP 可以附着当前 MATLAB；
- 检查 MATLAB MCP Server、Simulink 工具和 connector 状态。

### 第三步：在 Codex 中使用 MCP 工具

之后可以直接让 Codex 使用 MATLAB/Simulink MCP 工具，例如：

```text
请只使用 MATLAB MCP / Simulink Agentic Toolkit，读取 attitude_determination_sim.slx 的结构并运行 model_check。
```

常用工具含义：

| 工具                     | 用途                            |
| ---------------------- | ----------------------------- |
| `evaluate_matlab_code` | 在已共享 MATLAB 会话中执行一段 MATLAB 命令 |
| `run_matlab_file`      | 执行一个 `.m` 脚本                  |
| `model_overview`       | 查看 Simulink 模型层级结构            |
| `model_read`           | 读取模型块、连线和表达式                  |
| `model_check`          | 检查未连接端口、悬空线和 Stateflow lint   |
| `model_query_params`   | 查询模型或模块参数                     |
| `model_edit`           | 修改 Simulink 模型结构或参数           |

## 3. 本工程的验证命令

当前扰动力矩仿真工程可用下面流程验证。

### 读取模型结构

让 Codex 调用：

```text
model_overview
model = D:\HOMEWORK2026\MultitudeOfSatellite\multitude\models\attitude_determination_sim.slx
scope = root
detail = tree
```

预期能看到：

```text
attitude_determination_sim
  Attitude_Dynamics_Truth
  Disturbance_Torque_Eval
  Error_State_KF
  Euler_Output
  Gyro_Sensor
  Orbit_Truth
  Sensor_TRIAD
```

### 检查模型结构

让 Codex 调用：

```text
model_check
model = D:\HOMEWORK2026\MultitudeOfSatellite\multitude\models\attitude_determination_sim.slx
scope = root
checks = ["all"]
```

预期结果：

```text
status: healthy
checks_run:
  - unconnected_ports
  - unconnected_lines
  - stateflow_lint
```

### 运行扰动力矩仿真

让 Codex 调用：

```text
run_matlab_file
script_path = D:\HOMEWORK2026\MultitudeOfSatellite\multitude\scripts\run_attitude_determination_sim.m
```

预期输出：

```text
Simulation complete. Results saved to:
D:\HOMEWORK2026\MultitudeOfSatellite\multitude\outputs\disturbance_sim\时间戳
```

输出目录中应包含：

- 姿态估计图；
- 各扰动力矩图；
- 合成扰动力矩对比图；
- `disturbance_torque_statistics.csv`；
- `disturbance_sim_results.mat`。

## 4. 更新 MATLAB MCP Server / Simulink Agentic Toolkit

推荐优先使用官方安装器 `setupAgenticToolkit`。

### 方法 A：在 MATLAB 里交互更新

在 MATLAB 命令行执行：

```matlab
setupAgenticToolkit("update")
```

如果提示选择更新项，通常选择：

```text
3. All
```

更新完成后，再执行：

```matlab
setupAgenticToolkit("configure", Agents="codex", Scope="global", Toolkit="simulink", SessionMode="existing", Prompt=false)
```

最后重新执行：

```matlab
addpath("C:\Users\peng\.matlab\agentic-toolkits\simulink")
satk_initialize
```

### 方法 B：非交互更新

在 MATLAB 命令行执行：

```matlab
setupAgenticToolkit("update", Toolkit="simulink", Prompt=false)
setupAgenticToolkit("configure", Agents="codex", Scope="global", Toolkit="simulink", SessionMode="existing", Prompt=false)
```

如果同时想明确更新 MATLAB 与 Simulink 两套工具，可执行：

```matlab
setupAgenticToolkit("update", Toolkit=["matlab","simulink"], Prompt=false)
setupAgenticToolkit("configure", Agents="codex", Scope="global", Toolkit="simulink", SessionMode="existing", Prompt=false)
```

### 更新后必须检查

更新后检查版本：

```matlab
fileread("C:\Users\peng\.matlab\agentic-toolkits\simulink\VERSION")
```

检查 Simulink 工具是否在 MATLAB path 上：

```matlab
which model_overview -all
which model_check -all
```

检查 MATLAB MCP 共享函数：

```matlab
which shareMATLABSession -all
```

重新初始化：

```matlab
satk_initialize
```

## 5. 更新后检查 Codex 配置

官方 `setupAgenticToolkit("configure", ...)` 有时会重写 `C:\Users\peng\.codex\config.toml`。更新后建议确认 `[mcp_servers.matlab]` 仍包含：

```toml
command = "C:/Users/peng/.matlab/agentic-toolkits/bin/matlab-mcp-server.exe"
args = ["--matlab-session-mode=existing", "--extension-file=C:/Users/peng/.matlab/agentic-toolkits/simulink/tools/tools.json"]
tool_timeout_sec = 600
env_vars = ["WINDIR"]
```

如果 `env_vars = ["WINDIR"]` 被移除，建议补回。

## 6. 常见问题

### 问题 1：`failed to attach to MATLAB session`

原因通常是 MATLAB 没打开，或打开了但没有共享会话。

解决：

```matlab
addpath("C:\Users\peng\.matlab\agentic-toolkits\simulink")
satk_initialize
```

或至少执行：

```matlab
shareMATLABSession()
```

推荐使用 `satk_initialize`，因为它还会把 Simulink 工具加到 path 并做安装检查。

### 问题 2：`函数或变量 'model_overview' 无法识别`

原因通常是 MATLAB 已连接，但 Simulink Agentic Toolkit 没有加入 path。

解决：

```matlab
addpath("C:\Users\peng\.matlab\agentic-toolkits\simulink")
satk_initialize
```

确认：

```matlab
which model_overview -all
```

### 问题 3：Codex 看不到 MATLAB MCP 工具

如果刚更新过 MCP Server 或修改过 `config.toml`，当前 Codex 会话可能没有热加载新工具。

解决：

- 重启 Codex 会话；
- 重新打开 MATLAB；
- 在 MATLAB 中执行 `satk_initialize`；
- 再让 Codex 调用 `model_overview` 或 `detect_matlab_toolboxes`。

### 问题 4：官方 updater 解析 GitHub release 失败

如果出现类似：

```text
Could not parse tag from redirect Location
```

通常是安装器本身较旧。处理方法：

1. 到 Simulink Agentic Toolkit GitHub release 下载最新 `agenticToolkitInstaller.mltbx`；
2. 在 MATLAB 中安装：

```matlab
matlab.addons.toolbox.installToolbox("下载到的\agenticToolkitInstaller.mltbx", true)
```

3. 再执行：

```matlab
setupAgenticToolkit("update", Toolkit="simulink", Prompt=false)
```

## 7. 推荐日常顺序

最稳的日常顺序是：

1. 打开 MATLAB；

2. MATLAB 中运行：
   
   ```matlab
   addpath("C:\Users\peng\.matlab\agentic-toolkits\simulink")
   satk_initialize
   ```

3. 打开或继续 Codex；

4. 让 Codex 使用 MATLAB MCP / Simulink Agentic Toolkit；

5. 如果 MCP 工具不可见，重启 Codex 会话；

6. 如果 attach 失败，回 MATLAB 重新运行 `satk_initialize`。
