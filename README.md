# RK3588 水槽蓝胶带循线飞行

RK3588 板载视觉 + PID + MAVLink，用于铝槽/屋檐蓝胶带中心自主飞行（水槽机器人场景）。

- **仓库：** https://github.com/fengyushidashuaige/-
- **主程序：** `test_gutter_fc_loop.py`
- **配置：** `config.py`
- **预览：** `http://<板子IP>:8080/`

---

## 系统架构

```
相机 → gutter_detector（蓝胶带/槽心）
         ↓
      PID（横移 vy、偏航 yaw、可选前进 vx）
         ↓
      MAVLink GUIDED 速度指令 → 飞控（姿态 + 定高）
         ↑
左侧 TFMini（UART6）→ 避障安全层
```

| 模块 | 职责 |
|------|------|
| **3588** | 视觉循线、水平速度、左侧避障、Web 预览 |
| **飞控** | 姿态稳定、高度保持（ALT_HOLD + 向下测距仪） |

---

## 核心文件

| 文件 | 说明 |
|------|------|
| `test_gutter_fc_loop.py` | 主循环：检测 → PID → 安全 → MAVLink |
| `gutter_detector.py` | 蓝胶带检测（PAIR / SINGLE / BLOB 多级回退） |
| `gutter_flight_preview.py` | HTTP 预览与 `/state` JSON |
| `mavlink_comm.py` | 飞控通信、遥测、速度指令 |
| `config.py` | 全部可调参数 |
| `tof_reader.py` | TFMini 串口读距 |
| `pid.py` | PID、限速、丢线指令衰减 |
| `git_push.py` | 本地 commit + push（token 写在 `.env`） |
| `_start_guided_yaw_roll_tmp.py` | 一键上传 RK3588 并重启主程序 |

---

## 当前能力

### 视觉循线
- HSV + 形态学 + 多段中心线拟合
- 短胶带、单侧、整片 blob 多种回退
- 室外模式 `OUTDOOR=1` 优化曝光与阈值
- 检测降采样 / 隔帧，降低 RK3588 CPU 负载

### 飞行控制（GUIDED 速度模式）
- **顺序对齐：** 偏航 → 横移 → 前进（`SEQUENTIAL_ALIGN`）
- **首飞保守：** `FIRST_FLIGHT=1` 时 vx≈0.07 m/s，vy/yaw 上限 0.08
- 对齐质量 gating：偏线时自动减速
- **丢线保护：** 立即悬停；持续 >1 s 请求 Loiter

### 左侧避障（TFMini @ `/dev/ttyS6`）
传感器距桨叶约 30 cm，`prop_clearance ≈ 读数 − 30`：

| 读数 (cm) | 桨叶净空约 | 动作 |
|-----------|-----------|------|
| ≤50 | ~20 cm | 全停 + Loiter |
| ≤60 | ~30 cm | 禁止向左、禁止前进 |
| ≤70 | ~40 cm | 禁止前进、轻微右推 |

### 高度策略（方案 A：飞控定高）
- `FC_ALTITUDE_HOLD=True`：MAVLink **不发 vz**
- `ALT_RNG_HOLD_ENABLED=False`：3588 不做激光定高 PID
- 预览：`rng`=飞控激光离地，`rel`=气压相对高度（会漂，仅参考）
- **推荐流程：** 遥控器 ALT_HOLD 起飞 → 切 GUIDED 循线
- 飞控需配置：`RNGFND1_*`、`EK3_RNG_USE_HGT` 等

### Web 预览（`:8080`）
- 实时视频 + mask
- 偏移、角度、置信度、对齐阶段
- 电压、`rng` / `rel`、`left=XXcm prop~XXcm`
- 下发指令 `vx` / `vy` / `vz` / `yaw`

---

## 硬件与串口（默认）

| 设备 | 端口 |
|------|------|
| 飞控 MAVLink | `/dev/ttyS8` @ 115200 |
| 左侧 TFMini | `/dev/ttyS6` |
| 相机 | `/dev/video23`（环境变量 `CAMERA_DEVICE` 可改） |
| 板子 IP（示例） | `192.168.137.12` |

---

## 快速开始

### 1. 板子上运行（保守：只横移+偏航，不前进）

```bash
cd /home
OUTDOOR=1 GUTTER_MODE=blue python3 -u test_gutter_fc_loop.py \
  --device 23 --preview-port 8080 \
  --request-guided --armed-only
```

### 2. 启用慢速前进（首飞确认对齐稳定后）

```bash
python3 -u test_gutter_fc_loop.py \
  --device 23 --preview-port 8080 \
  --request-guided --armed-only --forward
```

### 3. 仅本地调试（不发飞控指令）

```bash
python3 test_gutter_fc_loop.py --dry-run --device 23
```

### 4. Windows 一键部署并重启

```powershell
cd d:\3588调
python _start_guided_yaw_roll_tmp.py
```

---

## 推荐实飞流程

1. 地面看预览：识别正常、`rng` 有数、左侧距离合理  
2. 遥控器 **ALT_HOLD** 起飞到合适高度  
3. 切 **GUIDED**，解锁  
4. 观察对齐阶段：`YAW_ALIGN` → `LAT_ALIGN` → `CRUISE_READY`  
5. 稳定后加 `--forward` 慢速前进  
6. 丢线或左侧过近 → 应悬停 / Loiter  

---

## 已知限制

- 3588 激光定高 PID 已实现但默认关闭
- 左侧 ToF 阈值为固定值，未随高度动态调整
- 仅左侧单点测距，无前方/右侧传感器
- ToF 数据过期时当前为 fail-open（未强制悬停）
- 无自动起飞/降落，需遥控器操作
- GitHub 仓库名为 `-`，建议日后改为更易记的名称

---

## Git 使用

### 首次配置

```powershell
copy .env.example .env
# 编辑 .env，填入 GITHUB_TOKEN（Classic token，勾选 repo）
git config user.name "你的名字"
git config user.email "你的邮箱"
```

`.env` 已在 `.gitignore` 中，**切勿提交 token**。

### 日常提交

```powershell
python git_push.py -m "fix: 调整左侧 ToF 阈值"
python git_push.py --push-only   # 仅推送已有提交
python git_push.py --status
```

---

## 主要环境变量

| 变量 | 说明 |
|------|------|
| `OUTDOOR=1` | 室外检测/曝光优化 |
| `GUTTER_MODE=blue` | 蓝胶带模式 |
| `CAMERA_DEVICE=23` | 相机设备号 |
| `FIRST_FLIGHT=0` | 关闭首飞限速 |
| `ALT_RNG_TARGET_M=1.2` | 3588 定高目标（仅 `ALT_RNG_HOLD_ENABLED=True` 时） |

---

## 许可证与说明

本项目为现场调试中的无人机水槽飞行实验代码，参数需结合实机标定。修改 `config.py` 后请重新部署到 RK3588 并重启主进程。
