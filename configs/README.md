# 配置目录

| 路径 | 用途 |
| --- | --- |
| `environment.yml` | Conda 基础环境 |
| `teleop/` | U-Arm + FR3 的遥操、录制和 mock 配置 |
| `hilserl/` | HIL-SERL 演示、奖励模型与 SAC 配置 |
| `remote_inference/` | 远程推理服务模板 |

`teleop/franka_real*.json` 含当前工作台的 FR3 地址、相机序列号、U-Arm 端口及校准姿态。运行前核对设备和校准文件。`hilserl/` 中的本机绝对路径也需按数据位置调整。相机与手眼标定结果 `fr3_table_sim/.robot_calibration.json` 是本机运行状态，不放在此目录，也不提交到 Git。
