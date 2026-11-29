# SO-101 腕部相机 ChArUco 标定

脚本 `hardware/calibrate_wrist.py` 现在默认使用照片中已有的板：**7×5 方格、
DICT_6X6_50、标记 ID 0–16**，已用提供的照片检测到全部 24 个棋盘角点。
这些编码与较大 OpenCV 6×6 字典的前 17 个编码相同，使用 50 个编码的字典即可。
板定义为 `hardware/boards/charuco_7x5_6x6_50.json`。

用户已确认黑色棋盘方格边长为 **20 mm**。照片中标记/方格边长比例约为
**0.80**，因此默认使用 **20 mm 方格、16 mm 标记**（含黑色边框），
整体图案为 **140×100 mm**。16 mm 标记尺寸仍是照片比例推算值，需用尺子确认。
纸面折痕会影响标定，应先平整固定在硬板上。此前生成的 5×7、30/22 mm、
DICT_4X4_50 板仍支持，但需要显式选择对应 JSON，不能与本板混用。

这是相机光学和手眼标定，沿用已有 SO-101 电机零位/行程标定，不会改写它。
脚本通过现有 RUA station 读取位姿，不直接连接串口、不启用或关闭扭矩，
不申请控制租约，也不发送运动。RUA 始终单独维护电机连接。
采集期间通过已有的控制器调整机械臂，然后停稳。不要用手强行推动通电关节；
如果选择断电手动摆位，应由操作人员支撑机械臂，并确保 station 仍提供新鲜反馈。

以下命令在项目根目录运行，使用已有 `.venv`。项目已包含所需的 NumPy、
OpenCV（含 `aruco`）、RUA SDK；无需另外安装 GUI 版 OpenCV。可先查看：

```sh
.venv/bin/python -m hardware.calibrate_wrist --help
```

## 1. 建立一次标定会话

可以先用保存的照片检查图案。此命令只检查布局并输出角点标注图，
不会将手机照片混入腕部相机标定数据，也不能验证毫米尺寸：

```sh
.venv/bin/python -m hardware.calibrate_wrist check-board /absolute/path/to/board-photo.jpg
```

先确认哪个相机是腕部相机。若已由 RUA 发布为 `wrist`：

```sh
.venv/bin/python -m hardware.calibrate_wrist init --camera wrist
```

若直接使用本机 USB 摄像头，将上面的命令替换为以下命令，INDEX 必须是已确认
的腕部**视频设备索引**。不要让 RUA 与脚本同时打开同一 USB 相机。

```sh
.venv/bin/python -m hardware.calibrate_wrist init --camera usb:0
```

默认数据目录是 `hardware/local/so101-wrist/`，已被项目忽略规则覆盖。
重新实验时用不同的 `--session hardware/local/so101-wrist-2`，且每条命令都传
同一 `--session`。`init` 不会覆盖已有目录；已有会话可以继续采集。

`init` 默认读取 `hardware/boards/charuco_7x5_6x6_50.json`。用
`--board /path/to/board.json` 可指定其他支持的板定义。要使用之前生成的原板：

```sh
.venv/bin/python -m hardware.calibrate_wrist init --camera wrist \
  --board output/pdf/charuco_A4_5x7_30mm_22mm_DICT_4X4_50.json
```

打印尺寸略有变化时可以用 `--square-mm 19.9` 设置实测格长，
标记边长会按板定义中的相同比例调整；`--marker-mm` 可单独指定实测标记边长。
明显缩放、横纵比例不一致或纸张翘曲时，应重新打印。

已有会话始终使用其保存的板定义，不会被新的默认值自动修改。如果已有会话
原来选的是 4×4 编码板，应使用新的 `--session` 重新初始化和采集。

锁定相机焦距/对焦，保持分辨率、裁剪、数字缩放和相机支架不变。
后续分辨率变化会被拒绝；更换焦距或相机后应建立新会话。

## 2. 采集并求解内参

让相机保持不动，手持标定板改变距离和倾角；此阶段不使用机械臂位姿。
画面中央、四周、边缘都要覆盖，避免所有照片都正对板子。
可以用 RUA 现有视频预览确认画面。

```sh
.venv/bin/python -m hardware.calibrate_wrist capture intrinsics --count 25
.venv/bin/python -m hardware.calibrate_wrist intrinsics
```

每次摆好后按 Enter 拍摄，输入 `q` 提前结束。每张至少需要 12/24 个可用
ChArUco 角点。原图、角点标注图和 JSON 存在 `intrinsics/`；打开
`*.annotated.jpg` 检查编号是否落在正确角点上。这里保存的标注图不是实时视频。

求解至少需要 12 张；建议 20–30 张。脚本检查图像覆盖和倾角变化，输出
`intrinsics.json`：`K`、五项畸变系数 `D`、分辨率、整体及各张重投影误差。
默认整体 RMS 不超过 1 px，各张不超过 2 px。超限时先检查模糊、反光、
覆盖范围和板子平整度，不要直接放宽阈值。

## 3. 采集手眼数据

把板子固定在桌面上，**从本步骤开始直到验证完成，板子和机械臂底座都不动**。
相机支架也必须保持刚性固定。保持夹爪开度不变，尤其当安装件会随夹爪变形时。

按 `hardware/README.md` 启动已有的物理 station，默认地址
`http://127.0.0.1:8792`。脚本自动读取本项目唯一的已保存 SO-101 setup；
有多个 setup 时，先设置 `SO101_SETUP_DIRECTORY` 与 `SO101_SERIAL` 选择正确机械臂。
电机标定、关节方向和 assembly 配置必须已经正确。

```sh
.venv/bin/python -m hardware.calibrate_wrist capture handeye --count 25
.venv/bin/python -m hardware.calibrate_wrist solve
```

使用现有控制器把相机移动到不同位置和朝向；**改变俯仰、腕部滚转、底座朝向**，
在保持板子可见且有间隙的范围内采集。SO-101 是五个机械臂关节加一个夹爪，
完整手眼标定仍然需要至少两个不平行旋转轴的数据；只平移或只转腕部滚转不够。
采集程序自身不规划轨迹。

每张图像保存原图、角点、五个实测关节角（rad）、夹爪开度、相机/反馈时间、
`T_base_tool`、station 的底座变换、setup 校验值及 station 配置标识。
脚本拒绝运动中/未停稳的数据、超过 120 ms 的帧与位姿时间差、重复姿态和
同一会话中混用的配置。station 相机时间来自捕获元数据；USB 时间为本机
读帧时间，不等于硬件曝光时间，所以需要停稳后采集。

求解使用 OpenCV `calibrateHandEye` 的 PARK 方法。`solve` 保存候选结果
`handeye.json`，包含 `T_tool_camera`、`T_base_board` 和训练残差。
长度为米，旋转为弧度；矩阵采用列向量约定，`T_A_B` 将 B 系点转换为 A 系点。
`tool` 为 RUA 反馈中的工具坐标系；**不是凭外观猜测的法兰坐标系**。
相机为 OpenCV 光学坐标：X 向右、Y 向下、Z 向前。

## 4. 用新姿态独立验证

继续保持板子固定，采集至少五组没有用于训练的新姿态：

```sh
.venv/bin/python -m hardware.calibrate_wrist capture validation --count 6
.venv/bin/python -m hardware.calibrate_wrist validate
```

验证检查每个新姿态的：

```text
T_base_board = T_base_tool × T_tool_camera × T_camera_board
```

结果必须与**训练阶段**的固定板子位置和方向一致，验证阶段不会重新对齐板子。
默认最大位置残差 5 mm、最大旋转残差 2°。这是初始工程验收阈值，
不是绝对定位精度保证；更严格任务还需要独立实测。需要自定义时，
`solve` 和 `validate` 均支持 `--max-board-mm`、`--max-board-deg`。

只有验证通过才导出：

- `.robot_calibration.json`：物理相机内参、`T_ee_cam`、板子位置、身份和验证记录。
- `wrist-optics-fields.json`：当前项目 `WristOptics` 所需的光学及相机到工具变换字段。

`wrist-optics-fields.json` **不是完整 workspace survey**：还需要按
`application/README.md` 添加 `markers` 和真实场景测量。脚本不自动修改现有
survey，也不把标定板变成已测量的障碍物。`T_base_board` 使用 SO-101 URDF
根坐标系；若 station 配置了非单位底座位姿，使用到 station 世界系前应乘
采集记录中的 `T_station_base`，并确认下游场景的坐标约定。

失败验证会保留诊断，但撤销本会话的已导出标定。新增内参/手眼/验证数据也会
撤销受影响的派生结果；原始照片仍保留。输入图片或 JSON 改变后，求解会要求
重新拟合。真实与模拟标定必须保存在不同目录，不能共享缓存。

## 离线检查

```sh
.venv/bin/python -m unittest tests.test_wrist_calibration -v
```

测试覆盖合成畸变恢复、原打印图案及提供的实物板照片检测、旋转图像检测、
错误字典/错误布局拒绝、手眼变换方向与尺度、退化旋转、
非单位底座、独立验证中的板子位移、原始数据变化，以及运动/过期/时间差反馈拒绝。
测试不访问物理相机和机械臂；实际镜头、安装刚性、关节零位及负载挠曲需要实机验证。

参考：[OpenCV ChArUco 板](https://docs.opencv.org/4.13.0/d0/d3c/classcv_1_1aruco_1_1CharucoBoard.html)
与 [手眼标定接口](https://docs.opencv.org/doc/doxygen/html/d3/d42/calib_8hpp.html)。
