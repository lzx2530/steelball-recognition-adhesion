# TI 主控端钢球接近与吸附开发交接

## 1. 交接范围

本仓库已实现 K230 端的钢球识别、UART 帧协议、命令 ACK 和视觉状态上报。TI 主控尚未提供工程代码，因此本文件定义 TI 侧应实现的任务逻辑、UART 接口和安全动作。

可直接纳入 TI 工程的公共协议常量和 CRC 函数见 `ti_steelball_protocol.h`；完整字节字段见 `K230_TI钢球通信协议.md`。不要用 C 结构体直接强转 UART 缓冲区，必须按字节偏移解析小端 `uint16/int16`。

## 2. 接线与启动条件

| K230 | TI | 说明 |
|---|---|---|
| K230 排针 22: `IO28 / UART3 TXD` | UART RX | K230 向 TI 上报视觉数据 |
| K230 排针 28: `IO33 / UART3 RXD` | UART TX | TI 向 K230 发命令与状态 |
| GND | GND | 必须共地 |

- UART：`115200, 8N1, 无硬件流控`。
- `IO44/IO45` 是 `IIC3`，不得用作此 UART。
- 确认 TI UART TX 是 3.3 V TTL；不可把 5 V 直接接入 K230 RX。
- K230 程序使用 `yolo.py`，并要求 `steelball_protocol.py` 与其放在同一目录。
- K230 端默认 `UART3`、`IO28/IO33`；实机启动日志应出现 `[UART] ready`。

## 3. TI 软件模块划分

建议将以下逻辑放入独立 `steelball_link.c/.h`，车体控制放在既有电机/循迹模块中：

```text
UART RX ISR/DMA -> 流式帧解析 -> 最新 vision_report / ACK / 通信时间戳
10 ms 周期任务 -> 发 TI_STATUS -> 任务状态机 -> 电机与电磁铁接口
上层任务接口 -> start_mission / abort_mission / reset_mission
```

建议对外提供：

```c
void SteelBallLink_RxBytes(const uint8_t *data, uint16_t length);
void SteelBallTask_10ms(void);
bool SteelBallStartMission(void);
void SteelBallAbortMission(void);
```

UART 接收必须支持任意分包、粘包和错误字节。只有同时满足帧头、版本、长度和 `sb_crc16_ccitt_false()` 校验时，才能更新最新视觉数据和 `last_k230_rx_ms`。

## 4. 启动与报文时序

1. 上电后 TI 状态为 `IDLE`，停止车轮并关闭电磁铁。
2. 上层发起任务时，任务号 `mission_id` 加一（避开 0），发送 `MISSION_COMMAND: START`。
3. `START` 在 50 ms 内没有对应 ACK 时重发，最多 3 次；三次失败进入 `FAULT`。
4. 收到 ACK 后立即进入 `FOLLOW_LINE`，同时每 100 ms 发送一次 `TI_STATUS`。不要等待识别到球才发送状态，否则 K230 会在 200 ms 后上报 `FAULT`。
5. K230 每 50 ms 发送 `VISION_REPORT`。只接受 `mission_id` 与当前任务号一致的视觉帧。
6. 用户取消、急停或故障时，立刻停车、关闭电磁铁、发送 `ABORT`；UART 失败时也必须本地执行停车，不能等待 ACK。

## 5. TI 状态机

| TI 状态 | 进入条件 | 动作 | 离开条件 |
|---|---|---|---|
| `IDLE` | 上电/任务结束 | 停车、磁铁关 | START ACK |
| `FOLLOW_LINE` | START ACK | 正常循迹，K230 持续扫描 | 稳定 `TRACKING` 或 `NEAR_HANDOFF` |
| `VISUAL_APPROACH` | 锁定目标 | 停止循迹，以视觉横向误差转向并低速前进 | 满足近距离居中门限 |
| `NEAR_CREEP` | `NEAR_HANDOFF` 且已居中 | 锁定转向，编码器限程低速推进 | 达到末段距离/超时 |
| `MAGNET_HOLD` | 末段推进完成 | 停车、开启电磁铁、计时保持 | 保持时间到 |
| `SUCCESS_UNVERIFIED` | 磁铁保持完成 | 停车、上报已执行吸附 | 上层结束或新任务 |
| `FAULT` | 通信超时、LOST、急停、命令失败 | 立即停车，磁铁关 | RESET |

### 视觉靠近控制

- 当 `vision_state` 为 `TRACKING` 或 `NEAR_HANDOFF`，且 `TARGET_VALID`、`TARGET_STABLE` 均有效时进入 `VISUAL_APPROACH`。后者可能发生在小车起始位置已接近钢球时。
- `center_x_permille < 0` 表示钢球在车头左侧，TI 转向方向应以实车为准验证；先在低速架空状态检查符号，若反向，仅在 TI 映射层取负，不改协议。
- 转向建议采用死区 + 比例限幅：`yaw_cmd = clamp(kp * center_x_permille, -yaw_limit, yaw_limit)`；直行速度在误差大时降低，在误差进入死区后恢复到视觉靠近低速。
- 未进入近距离时，收到 `LOST` 或 K230 有效帧超过 200 ms 未更新，必须立刻停车并进入 `FAULT`。首版不允许依靠最后一次视觉值继续前进。

### 近距离接管

K230 当前在框尺寸达到 `NEAR_BALL_DIAMETER_PX` 后上报 `NEAR_HANDOFF`。该阈值需要按钢球位于相机前约 70 mm 时的检测框尺寸标定，当前默认 `100 px` 仅为待标定值。

TI 在进入 `NEAR_CREEP` 前必须额外确认：

```text
vision_state == NEAR_HANDOFF
TARGET_VALID == 1
TARGET_STABLE == 1
abs(center_x_permille) <= NEAR_CENTER_TOLERANCE_PERMILLE
```

建议初始 `NEAR_CENTER_TOLERANCE_PERMILLE = 80`，即 640 像素画面约 ±26 像素；现场根据导向槽宽度调整。未居中时保持 `VISUAL_APPROACH`，继续低速转向，不可直接进入盲区推进。

进入 `NEAR_CREEP` 后只使用编码器，不再依赖视觉。必须配置并实测：

```text
NEAR_CREEP_DISTANCE_MM   # 从约 70 mm 交接点到电磁铁吸附位的行程
NEAR_CREEP_SPEED         # 低速推进速度
NEAR_CREEP_TIMEOUT_MS    # 最大允许时间
```

任一条件触发即停车：到达编码器距离、编码器失效、超时或急停。没有吸附传感器时不要自动后退重试。

### 电磁铁执行

`NEAR_CREEP` 到位后：先停车，再开启电磁铁，保持 `MAGNET_HOLD_MS`，然后发送：

```text
ti_state       = SB_TI_SUCCESS_UNVERIFIED
capture_result = SB_CAPTURE_EXECUTED_UNVERIFIED
feedback_flags bit1 = 1  # 电磁铁已开
```

这表示“已执行吸附”，不表示钢球已确认吸住。未安装传感器前，禁止上报已确认成功。

## 6. TI_STATUS 构造

每 100 ms 发送固定 6 字节负载：

```c
payload[0] = mission_id;
payload[1] = ti_state;
payload[2] = feedback_flags;
payload[3] = capture_result;
sb_write_u16_le(&payload[4], near_travel_mm);
```

`feedback_flags` 建议定义：bit0 预留捕获传感器、bit1 电磁铁已开、bit2 编码器有效、bit3 急停有效。当前没有捕获传感器时 bit0 固定为 0。

## 7. 任务主循环伪代码

```c
void SteelBallTask_10ms(void)
{
    uint32_t now = GetMs();

    if (now - last_ti_status_tx_ms >= 100U) {
        SendTiStatus();
        last_ti_status_tx_ms = now;
    }

    if (mission_active && now - last_k230_rx_ms > 200U) {
        EnterFaultAndStop();
    }

    switch (ti_state) {
    case SB_TI_FOLLOW_LINE:
        RunLineFollow();
        if (VisionTargetIsStableForCurrentMission()) {
            StopLineFollow();
            ti_state = SB_TI_VISUAL_APPROACH;
        }
        break;

    case SB_TI_VISUAL_APPROACH:
        if (VisionLostOrFault()) {
            EnterFaultAndStop();
        } else {
            SetDrive(VisualForwardSpeed(), VisualYawCommand());
            if (VisionNearAndCentered()) {
                ResetNearEncoder();
                ti_state = SB_TI_NEAR_CREEP;
            }
        }
        break;

    case SB_TI_NEAR_CREEP:
        if (NearCreepTimedOut() || !EncoderValid()) {
            EnterFaultAndStop();
        } else if (NearDistanceReached()) {
            StopDrive();
            MagnetSet(true);
            magnet_hold_start_ms = now;
            ti_state = SB_TI_MAGNET_HOLD;
        } else {
            SetDrive(NEAR_CREEP_SPEED, 0);
        }
        break;

    case SB_TI_MAGNET_HOLD:
        StopDrive();
        if (now - magnet_hold_start_ms >= MAGNET_HOLD_MS) {
            capture_result = SB_CAPTURE_EXECUTED_UNVERIFIED;
            ti_state = SB_TI_SUCCESS_UNVERIFIED;
        }
        break;

    default:
        break;
    }
}
```

## 8. 联调顺序与验收

1. 断开车轮驱动，仅验证 UART：TI 发 START，K230 收到后回 ACK，并在 200 ms 内持续收到 TI_STATUS。
2. TI 打印 `VISION_REPORT`：确认任务号、状态、`center_x_permille` 符号、框尺寸和 20 Hz 更新。
3. 架空车轮，以低速测试左右转向符号和 `LOST` 后停车。
4. 用钢球在 70 mm 位置记录 `ball_diameter_px`，写入 K230 的 `NEAR_BALL_DIAMETER_PX`。
5. 用实际导向槽确定 TI 的居中容差、编码器末段距离、推进速度、最大超时和电磁铁保持时间。
6. 测试 UART 拔线、错误 CRC、K230 重启、目标遮挡和急停；所有情况均要求车轮在 200 ms 内停止。

## 9. 当前边界

- K230 当前 `range_estimate_mm` 固定为 `0xFFFF`，TI 不得将其用于距离控制。
- 无红外/微动开关等反馈，因此本版本只能报告 `SUCCESS_UNVERIFIED`。
- TI 的循迹、编码器、电机和电磁铁底层驱动未包含在本仓库，应复用主控现有工程接口。
