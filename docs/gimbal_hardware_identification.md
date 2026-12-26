# 云台硬件 PRBS-ISID 台架

本流程只使用真实云台控制链：LQR 输出、DM 电机、user-can3、真实编码器和陀螺反馈。
仓库不再保留合成被控对象、软件 CAN 回环、双板时间对齐或离线回放台架。

上游算法固定为 `LYHrmer/gimbal-lqr-eso` 提交
`d056b38b1ba081f670e4613a33d6e598510e2b24`，源码位于
`algorithm/prbs_isid/`。量产 `prj.conf` 不启用辨识，量产固件不会链接激励代码。

## 1. 安全前提

- 只测试一个轴，另一轴机械固定并保持不动。
- 固定基座和负载，确认两个方向、零位、Pitch 行程和最终力矩限幅。
- 上板必须在线，因为当前台架模式继续使用上板的命令帧和 IMU。
- 第一次运行先使用最小许可幅值，人员准备切断电机动力。
- 固件中止只保证尽快发送零力矩；CAN 断线或驱动失效时仍必须依赖物理急停。

## 2. 构建

默认轴为 Pitch，辨识模式输出硬限幅为 2 N·m：

```sh
source /home/rookie/zephyrproject/setup_env.sh
west build -b stm32h723vgt6 -d /tmp/gimbal-id-fw . -- \
  -DBOARD_CFG=board_dm_mc02 \
  -DEXTRA_CONF_FILE=prj_gimbal_id.conf
```

修改 `prj_gimbal_id.conf` 可选择 Yaw、力矩限幅和调试终端。该文件不能合并进比赛配置。
Yaw 台架直接改用 `-DEXTRA_CONF_FILE=prj_gimbal_id_yaw.conf`。

## 3. 操作

通过 RTT 调参终端执行：

```text
id status
id arm
id start
id abort
id reset
```

`id arm` 只锁存两轴目标和操作许可，不注入 PRBS。`id start` 仅在反馈有效、驱动使能、
轴位于允许区间、速度低于门限且 `dt<=10 ms` 时开始。启动后先经过 200 ms 稳定确认，
再运行 508 个 40 ms PRBS 码元；5 s 内未达到稳定启动条件会中止。

运行期间遥控目标被锁存，非测试轴持续输出零力矩，必须由机械夹具固定。以下事件会
立即中止：

- 上板命令丢失或底盘 Stop；
- 自瞄模式开启；
- 反馈过期或驱动失能；
- 行程、速度、控制步长或发送回执超时；
- CAN 提交或发送错误；
- VOFA 日志溢出；
- 上游 ISID 内部安全门失败。

中止或正常完成后固件锁存 `HoldsZero()`，两轴持续输出零力矩，直到执行 `id reset`。

## 4. 临时控制配置

运行期间只保留位置 LQR、最终限幅和已标定 Pitch 重力前馈，并临时关闭：

- 误差积分；
- ESO 补偿；
- 库仑摩擦前馈；
- 力矩陷波；
- 偏置补偿。

结束或中止后恢复进入台架前的完整控制器配置，并重新初始化控制器状态。

## 5. 日志

VFOA 在辨识运行期间改为 1 kHz、17 通道 JustFloat 输出：

| 通道 | 内容 |
| --- | --- |
| 0 | 运行相对时间，s |
| 1 | 识别用关节角，deg |
| 2 | 未滤波陀螺角速度，rad/s |
| 3 | 编码器关节角，deg |
| 4 | DM 力矩估计，N·m |
| 5 | LQR/前馈基准力矩，N·m |
| 6 | PRBS 分量，N·m |
| 7 | 叠加 PRBS 后的命令力矩，N·m |
| 8 | MIT 量化后的线上力矩，N·m |
| 9 | 重力前馈，N·m |
| 10 | 实测控制步长，us |
| 11 | 状态机状态 |
| 12 | 中止原因 |
| 13 | 非参数平均相干度 |
| 14 | 饱和窗口百分比 |
| 15 | 反馈接收年龄，us |
| 16 | 反馈帧序号 |

`id status` 输出三参与四参候选、VAF、非参数频响误差、相干度、陀螺/编码器一致性
和上游失败码。最终参数必须来自重复轮次和独立留出实验，不能使用参考仓库的合成真值。

DM 的 `TMAX` 映射、MIT 量化后的线上力矩都不是独立轴端力矩传感器。若没有用已知力臂、
载荷或外部力矩传感器校准比例，只能把结果报告为当前命令标度下的有效模型，不能同时
宣称绝对 `J/B/C` 和力矩增益已经分别确定。当前代码只完成编译、主机算法和故障路径验证，
尚未产生本装置的真实物理辨识结果。

## 6. 软件验证

主机测试直接编译固件使用的同一份适配器和上游 C 核心：

```sh
cmake -S tests/gimbal_id_bench -B /tmp/gimbal-id-host \
  -DCMAKE_BUILD_TYPE=Debug
cmake --build /tmp/gimbal-id-host --parallel
ctest --test-dir /tmp/gimbal-id-host --output-on-failure
```

覆盖未授权启动、无效反馈、超长控制步长、发送失败、零输出锁存、复位恢复和完整闭环
辨识流程。主机测试不包含假固件、假 CAN 或第二套控制状态机。
