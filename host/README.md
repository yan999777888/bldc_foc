# 上位机（Windows / Ubuntu 20.04）

## 1. 安装

```bash
# 通用
pip3 install pyserial

# Ubuntu 20.04 额外需要 tkinter
sudo apt update && sudo apt install -y python3-tk

# Windows 不需要额外装，python 自带 tkinter
```

## 2. 图形界面

```bash
python3 motor_gui.py          # Ubuntu
python motor_gui.py           # Windows
```

界面构成：

| 区域 | 内容 |
|---|---|
| 顶部 | 串口选择、波特率、连接、CSV 记录 |
| 左侧 | 模式切换、速度/位置/力矩指令、清零、停机、遥测频率、电流环整定（Kp/Ki）、诊断 |
| 右上 | 实时状态：模式、位置、转速、三相瞬时电流、相电流峰值、母线电压/电流、温度、占空比、故障 |
| 右中 | 最近 60 秒的转速（蓝）与电流（橙）曲线，自动缩放 |
| 右下 | 命令与事件日志 |

连接成功后会自动设置遥测频率 20Hz。故障位会翻译成中文（欠压/过压/过流/过温/堵转/霍尔异常）。

## 3. 命令行版（无界面 / SSH / 脚本）

```bash
# 只看遥测
python3 motor_cli.py /dev/ttyUSB0

# 发一条指令并持续观察
python3 motor_cli.py COM5 --send "V300"

# 依次执行多条，跑 10 秒后自动停机
python3 motor_cli.py COM5 --script "Z,V300" --seconds 10
```

退出时（Ctrl+C）会自动发送 `S` 停机。

## 4. 协议速查

**下发**（每行一条，`\n` 结尾；不勾"发送新行"也可，固件有 100ms 超时成帧）

| 指令 | 含义 | 示例 |
|---|---|---|
| `P<count>` | 绝对位置 | `P24` = 电机轴第 1 圈 |
| `R<圈>` | 相对移动 | `R-2` = 反转 2 圈 |
| `V<rpm>` | 速度 | `V300` |
| `Q<mA>` | 力矩（目标相电流） | `Q3000` = 3A，负数为反向 |
| `M<0-4>` | 模式 0停/1开环/2速度/3位置/4力矩 | `M0` |
| `S` | 停机 | |
| `Z` | 位置清零 | |
| `F<hz>` | 遥测频率 1~50 | `F20` |
| `A<kp×1000>` | 电流环 Kp 在线整定 | `A40` = 0.04 |
| `B<ki×1e6>` | 电流环 Ki 在线整定 | `B600` = 0.0006 |
| `D` | 打印一次瞬时采样（诊断采样链路） | |
| `?` | 立即回一帧 | |

> `ia/ib/ic` 是**瞬时值**，不是低通平均值。六步换相下每相电流一个电周期平均为 0，
> 用低通会把它抹成接近 0，所以固件上报的是 PWM 周期末采到的瞬时电流。

**上行**

```
$T,<ms>,<mode>,<pos>,<rpm×10>,<ia_mA>,<ib_mA>,<ic_mA>,<ibus_mA>,<vbus_10mV>,<temp×10>,<duty×1000>,<flags>
$E,<code>,<msg>
```

`flags` 位定义：`0x0001` FAULT、`0x0002` 欠压、`0x0004` 过压、`0x0008` 过流、
`0x0010` 过温、`0x0020` 堵转、`0x0040` 霍尔异常。

**跨平台注意**：串口名 Windows 是 `COM5`，Ubuntu 是 `/dev/ttyUSB0`（需要 `sudo usermod -aG dialout $USER` 后重新登录才有权限）。

## 5. 给导航层用的库（motor_api.py）

不需要图形界面，也不依赖 tkinter，直接 import：

```python
from motor_api import MotorController

with MotorController("/dev/ttyUSB0") as m:     # Windows 用 "COM5"
    m.set_rate(50)                # 遥测 50Hz
    m.zero()                      # 位置清零
    m.set_speed(300)              # 速度模式 300rpm
    for st in m.stream(seconds=5):
        print(st.rpm, st.pos, st.revs, st.ipeak, st.fault_text)
    m.move_revs(2)                # 相对转 2 圈
    m.set_torque(3.0)             # 力矩模式 3A
```

可用方法：`set_mode / set_speed / set_position / move_revs / set_torque /
stop / zero / set_rate / query / set_current_gains / diag / read_state / stream`。

`MotorState` 字段：`ms, mode, pos, rpm, ia, ib, ic, ibus, vbus, temp, duty, flags`，
派生属性：`mode_name, revs, ipeak, fault_text`。

多电机就是多个实例，各占一个串口。

## 6. 单位换算

```
1 count = 1 个霍尔边沿 = 1/24 圈（电机轴，4 极对）
装 30:1 减速箱后：输出轴一圈 = 720 count
力矩指令单位 mA 是"相电流"，1A 相电流约对应 0.08 N·m（按 500W/20A 估算，实测为准）
```
