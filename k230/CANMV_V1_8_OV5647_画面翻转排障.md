# CanMV v1.8 OV5647 画面翻转排障

## 已验证环境

- 固件：CanMV `v1.8-0-gc2d1f5c`（提交 `c2d1f5cc994c206d0032aaf6aaf09332f3dc3c4c`）
- 相机：`ov5647_csi2`，type `11`，`1920x1080@30`
- 应用：本项目 `yolo.py`

官方对应版本的实现：

- `PipeLine.create()`：<https://github.com/kendryte/canmv_k230/blob/c2d1f5cc994c206d0032aaf6aaf09332f3dc3c4c/resources/libs/PipeLine.py>
- `Sensor`：<https://github.com/kendryte/canmv_k230/blob/c2d1f5cc994c206d0032aaf6aaf09332f3dc3c4c/port/builtin_py/media/sensor.py>

## 本次根因

`PipeLine.create()` 的时序是：

1. 创建并 `reset()` 相机。
2. 应用 `hmirror`、`vflip` 参数。
3. 配置 VICAP 通道。
4. 调用 `sensor.run()`；该步骤才将 mirror 位提交到 VICAP 并启动视频流。

因此，下面的写法无效：

```python
pipeline.create(fps=30)
pipeline.sensor.set_hmirror(True)
pipeline.sensor.set_vflip(True)
```

后两句只会修改 Python 中的 `Sensor._dev_attr.mirror`，已经运行的 VICAP 不会重新读取该属性。日志打印为 `True` 或 `False`，不代表硬件画面已经改变。

正确写法是在启动流之前传参：

```python
pipeline.create(
    hmirror=CAMERA_HMIRROR,
    vflip=CAMERA_VFLIP,
    fps=CAMERA_FPS,
)
```

当前 OV5647 的物理安装方向需要：

```python
CAMERA_HMIRROR = True
CAMERA_VFLIP = True
```

这两个值只适用于这块相机模块的当前安装方向；更换板子、摄像头或物理安装方向后，必须重新确认，不能照抄。

## 如何快速判断问题层级

| 现象 | 优先检查位置 |
| --- | --- |
| LCD 的 UI/文字正常，实时相机画面上下左右颠倒 | 相机 / VICAP 初始化时序 |
| IDE 预览和 LCD 相机画面都颠倒 | 相机 / VICAP，不是 DSI LCD 配置 |
| 只有 LCD 整体颠倒，IDE 预览正常 | LCD 面板或 Display 层 |
| 修改翻转变量后日志变化、画面不变 | 检查翻转是否在 `sensor.run()` 前应用 |

## 排障流程

1. 记录启动日志中的传感器名称、分辨率和帧率；本项目应看到 `ov5647_csi2`。
2. 先比较 IDE 与 LCD：两者同时出错时，不改 DSI 或 Display 层。
3. 确认板上实际固件版本，再读取该版本的官方 `PipeLine` 和 `Sensor` 源码，不能套用其他版本的 API。
4. 沿 `create -> reset -> set_hmirror/set_vflip -> run` 的调用时序确认配置在何时提交给硬件。
5. 每次只改一个最小变量并重启应用验证；不要把显示层、相机层和图像处理层的改动混在一起。

## 禁止踩坑

- 不要用未核实适配 CanMV v1.8 的 `Display` 分层、旋转或绑定 API；错误调用可能造成花屏。
- 不要把“调用成功”或“日志显示变量已修改”当成硬件已生效的证据。
- 不要在 `pipeline.create()` 之后单独调用镜像/翻转 API，除非同时按该固件要求完整停止、重新配置并重新启动 VICAP。
- `set_auto_exposure` 不属于当前 v1.8 `Sensor` 的可用方法；其报错与画面翻转无关，不能通过忽略它来诊断方向问题。
