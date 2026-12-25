# MY_FOC 工程开发记录：RTT 调试、闭环速度环与在线电流标定

> **适用工程**：`MY_FOC`（APM32F103C8 + DRV8313 + AS5600 + 双相 INA240A2 在线电流采样）  
> **开发工具链**：Keil MDK-ARM V5.38（ARMCC V5.06 + MicroLIB）、CMSIS-DAP、pyOCD 0.44.1、VOFA+ 1.3.10  
> **记录日期**：2026-12-23

---

## 一、本次工程实现内容

### 1. SEGGER RTT 接入与 `printf` 重定向
- 在 `Bsp/RTT/` 目录引入 SEGGER 官方最新 RTT 核心源码：`SEGGER_RTT.c`、`SEGGER_RTT.h`、`SEGGER_RTT_Conf.h`、`SEGGER_RTT_ConfDefaults.h`，并在 `MDK-ARM/MY_FOC.uvprojx` 中新增 `RTT` 文件组与 `../Bsp/RTT` 头文件路径。
- 保持默认非阻塞模式 `SEGGER_RTT_MODE_NO_BLOCK_SKIP`，未连接上位机时不会阻塞 1 kHz FOC 控制循环；在 `Bsp/RTT/SEGGER_RTT_Conf.h` 中将上行缓冲 `BUFFER_SIZE_UP` 扩大至 **`2048` 字节**（约 170 ms 缓冲，防 USB 抖动丢帧）。
- 修改 `Bsp/serial.c` 的 `fputc()` 调用 `SEGGER_RTT_PutChar(0, (char)ch)`（始终返回 `ch` 防止未连上位机时锁死 `stdout` 错误标志），复用 Keil MicroLIB 原生浮点格式化能力（规避 `SEGGER_RTT_printf()` 不支持 `%f` 的限制）；在 `Core/Src/main.c` 启动阶段调用 `SEGGER_RTT_Init()`。

### 2. 500 Hz VOFA+ `JustFloat` 二进制波形输出
- 去除主循环中耗时约 `300 µs` 的软浮点 `printf`，在 `Core/Src/main.c` 定义 24 字节紧凑帧 `RttJustFloatFrame_t`（带编译期大小断言），每 `2 ms`（**500 Hz**，约 `12 KB/s`）通过 `SEGGER_RTT_Write(0, &frame, sizeof(frame))` 发送，单次发送耗时仅约 `3 µs`。
- **通道顺序**（帧尾固定 `0x00, 0x00, 0x80, 0x7F`）：
  - `I0`：`Iu`（A，由 `-(Iv + Iw)` 计算）
  - `I1`：`Iv`（A，PA5 / ADC1_IN5 / U8 / R12）
  - `I2`：`Iw`（A，PA4 / ADC1_IN4 / U7 / R11）
  - `I3`：`g_target_vel`（rad/s）
  - `I4`：`g_vel_rad`（rad/s）
- 开机 0A 零偏校准结果 `cs_init ret:...` 仍保留文本 `printf` 输出。

### 3. PC 端 CMSIS-DAP RTT 上位机工具
- **`rtt_to_vofa.py`（主力推荐）**：轻量纯字节 TCP 透传桥，利用本机 `pyocd` 热挂载（`cortex_m` + `attach` + `0x20000000 / 0x5000`）读取 RTT 通道 0，并原样转发到本机 `127.0.0.1:9090`（开启 `TCP_NODELAY`，支持 VOFA+ 随时断开重连）。
  - VOFA+ 配置：数据引擎 `JustFloat`、接口 `TCP Client`、`127.0.0.1:9090`。
- **`rtt_viewer.py`（备用独立 GUI）**：基于 PyQt5 + matplotlib 的暗色双图波形工具，自动识别 `JustFloat` 二进制帧与文本帧，内置 `--self-test` 自检。

### 4. 位置闭环改为闭环速度环（PI 控制）
- 在 `FOC/foc.h` / `FOC/foc.c` 保留原 `foc_position_lock()`，新增：
  - `foc_velocity_control(float target_vel, float angle_rad, float Ts)`：采用**带条件积分抗饱和的 PI 控制器**（`VEL_KP = 0.20f`、`VEL_KI = 1.50f`、`VEL_LPF_TF = 0.010f`、`U_LIMIT = 2.0f V`），消除稳态静差并防止堵转松手猛冲；返回滤波后实测角速度 `vel_filt`。
  - `foc_velocity_reset()`：在上电校准完成或连续 20 ms I2C 通信异常断电保护时清零积分并复位速度差分初值，避免恢复首拍尖峰。
- 在 `Core/Src/main.c` 将位置目标 `g_target_deg` 切换为速度目标 `g_target_vel`（当前设为 `15.0f rad/s`），1 kHz 主循环调用 `foc_velocity_control()`。

### 5. W / V 两相独立采样阻值标定
- 将 `FOC/InlineCurrentSense.h` 中公用常量 `CS_SHUNT_OHM / CS_ADC_TO_AMP` 拆分为 `CS_SHUNT_W_OHM / CS_SHUNT_V_OHM` 与 `CS_ADC_TO_AMP_W / CS_ADC_TO_AMP_V`，并在 `FOC/InlineCurrentSense.c` 中分别乘以各自系数，无额外运行时开销。
- 通过 500 Hz RTT 实测 49 周期 AC RMS 比值测得 W 相等效阻值约 `0.0123 Ω`，二轮复测后已微调至当前参数：**`CS_SHUNT_W_OHM = 0.01265f`**、**`CS_SHUNT_V_OHM = 0.0100f`**。

---

## 二、遇到的问题与解决方案

| 序号 | 现象 / 问题 | 根因分析 | 解决方案 |
| --- | --- | --- | --- |
| 1 | CMSIS-DAP 无法使用 J-Link RTT Viewer；运行 `pyocd rtt --elf ...` 报错 `unrecognized arguments: --elf` | J-Link RTT Viewer 仅支持 J-Link 硬件；`pyocd 0.44.1` 的 `rtt` 子命令不支持 `--elf`，需传 RAM 扫描起止参数 | 命令行改用 `pyocd rtt -t cortex_m -M attach -a 0x20000000 -s 0x5000`；看波形改用 `rtt_to_vofa.py` 透传到 VOFA+ |
| 2 | `rtt_viewer.py` 连接报 `SoCTarget has no selected core` | 调用 `ConnectHelper.session_with_chosen_probe()` 时误传 `auto_open=False`，导致 `with session:` 未执行 `session.open()` 与内核发现 | 改为 `auto_open=True`，并修复报错时状态栏红字被 `"已断开"` 覆盖的问题 |
| 3 | 多工具同时访问报 `DAP_TRANSFER response error: response is for command 00` | Windows 下多个进程并发读写同一 CMSIS-DAP HID 设备发生 USB 报文冲突 | 严格保证 Keil Debug、`rtt_to_vofa.py`、`rtt_viewer.py`、`pyocd` 互斥；Keil 烧录前先 `Ctrl+C` 退出转发脚本 |
| 4 | 接 12V 后 VOFA+ 显示 `target = 10` 但 `vel = 0`、电流 `±4 mA` | 无 12V 时上电运行 `foc_align_sensor()` 失败，`main.c` 自动拉低 `DRV_EN` 保护，后接 12V 未复位不会重新使能 | 接上 12V 电源后按一次 MCU 复位键重新完成零偏校准与电角度校准 |
| 5 | 初期脚本看不出光滑正弦电流波形 | ① 空载匀速电流仅 `~16 mA`（不到 `±3.3 A` 量程的 0.5%），被 ~6 mA 噪声淹没；② 50 Hz 采样点数偏少且 `matplotlib` 500 Hz 重绘卡顿 | 固件升级为 500 Hz `JustFloat` 二进制帧，改用 VOFA+ 原生示波器；提速/轻捏轴加载后信噪比提升 10 倍，波形清晰圆润 |
| 6 | VOFA+ 下方控制台无原始文本，仅上方有波形 | `JustFloat` 是纯二进制浮点协议，VOFA+ 默认不向底部文本区刷二进制流 | 精确实时数值直接看右上角「数据」栏 `I0~I4`；底部旧红字清空即可 |
| 7 | 带载时三相电流幅度不一致（蓝 `Iw` 比绿 `Iv` 大 ~23%）且绿线负波谷出现规律毛刺 | 核查 PCB 布局发现：<br>① **W 相（R11 + U7）大电流 `W_P` 穿过 `U7` Pin 2 后才进 `R11`**，在 `10 mΩ` 电阻上额外串入约 `2.3~2.6 mΩ` 铜皮/焊盘电阻，把 `Iw` 放大 ~23%；<br>② **`INA_2` 模拟线与 `50 kHz` 开关功率线 `W_P` 直接上下跨层交叉**，且 U7/U8 缺去耦电容与 RC 滤波，叠加 1 kHz 软件异步采样踩中开关沿 | **短期**：通过 500 Hz RTT 实测 RMS 标定双相独立等效阻值（`Iw/Iv` 误差由 `+23.2%` 降至 `+2.9%`，再微调至 `0.01265f`）；<br>**治本**：软件改 TIM2 同步 PWM 中点硬件触发 ADC，下版 PCB 改开尔文走线并隔离模拟线 |

---

## 三、关键实测验收数据（15.0 rad/s，500 Hz JustFloat）

| 指标 | 标定前（`0.0100 / 0.0100 Ω`） | 标定后首轮验证（`0.0123 / 0.0100 Ω`） | 说明 |
| --- | --- | --- | --- |
| RTT 实测帧率 | `494.4 Hz`（1491 帧 / 3.016 s） | `499.7 Hz`（1499 帧 / 3.000 s） | 满速无丢帧 |
| 转速 `vel` 均值 | `14.77 rad/s` | **`15.012 rad/s`**（静差 `+0.08%`） | PI 速度环稳定准确 |
| 零偏均值 `Iu / Iv / Iw` | `-1.15 / +0.23 / +0.92 mA` | **`-1.77 / +0.74 / +1.03 mA`** | 均 `< 2 mA` |
| 整周期 AC RMS `Iu / Iv / Iw` | `0.1282 / 0.1107 / 0.1363 A` | **`0.1072 / 0.1007 / 0.1036 A`** | 已明显拉齐 |
| 两相实测比 `Iw / Iv` | `1.2315`（`+23.2%`） | **`1.0286`**（`+2.9%`） | 已继续微调 `CS_SHUNT_W_OHM` 至 `0.01265f` |
| 三相基波相位差 | `110.6° / 119.0° / 130.4°` | **`120.3° / 116.8° / 123.0°`** | 回归 120° 对称（`±3°`） |

---

## 四、后续开发工作规划

### 阶段 1：电流闭环（软件优先，基于当前板子推进）
1. **复测微调参数**：烧录 `CS_SHUNT_W_OHM = 0.01265f` 后复核三相 RMS 平衡度（如需绝对电流精度，可拔掉 U 相仅串联 V/W 两相通已知直流用万用表标定）。
2. **PWM 同步硬件触发 ADC 采样（消除毛刺 + 提高带宽）**：
   - 将 `TIM2` 由 `50 kHz` 边沿对齐改为 **`25 kHz` 中心对齐 PWM**，配置 `TRGO` 在计数器顶/底（PWM 稳定中点、远离开关沿）硬件触发 `ADC1` 注入组转换并开启 `JEOC` 中断。
   - 在注入中断中以 `12.5 ~ 25 kHz` 读取 `Iu / Iv / Iw`，避开 `W_P` 翻沿耦合毛刺。
3. **`Id / Iq` 开环极性与正交性校验（合环前必做）**：
   - 保持当前电压速度环运行，在代码中加入 Clarke + Park 变换并将 `Id`、`Iq` 通过 `JustFloat` 发到 VOFA+。
   - 核实正向旋转及手捏加载时 **`Iq > 0`、`Id ≈ 0`**，确认 W/V 采样极性、相序与电角度零偏 100% 对齐。
4. **闭合 `Id / Iq` 电流 PI 内环与串级速度环**：
   - 先做纯力矩模式（`Id_ref = 0`、`Iq_ref` 阶跃），用 500 Hz VOFA+ 调试电流环 `Kp / Ki`（配合反电动势前馈或限幅抗饱和）。
   - 电流内环稳定后，将外环速度 PI 输出由 `Uq` 改为 `Iq_ref`，完成完整的**速度外环 → 电流内环 → SVPWM** 串级闭环。

### 阶段 2：固件稳定性与性能完善
1. **电角度防长期漂移**：将 `foc_set_torque()` 内的电角度计算改为直接基于单圈 `raw` 角度，避免电机连续单向运转数小时后 `as5600_get_angle()` 单精度 `float` 多圈累加精度退化。
2. **评估 `I2C1` 提速至 `400 kHz`**：目前 `100 kHz` I2C 单次读 AS5600 约占 `450 µs`；确认硬件上拉电阻（当前原理图 `R9/R10 = 10 kΩ`）波形边沿足够陡峭后（或换 `2.2~4.7 kΩ` 上拉），可提速至 `400 kHz` 释放更多 CPU 余量。

### 阶段 3：下一版 PCB 硬件改版清单
1. **修复 W 相开尔文采样**：将 `W_P` 过孔移至 `R11` 2 脚左侧并用粗铜皮直接接入焊盘，**严禁大电流穿过 `U7` Pin 2**；`U7` / `U8` 的 `IN+ / IN-`（2/3 脚）均从采样电阻焊盘内侧对称成对引出细线。
2. **隔离模拟输出与开关功率线**：`INA_1`、`INA_2` 严禁跨层穿过 `W_P / V_P` 或芯片底部，改为从右侧外沿并用地铜隔离走回 `PA4 / PA5`。
3. **补齐模拟前端去耦与滤波**：
   - `U7 / U8` 的 `VS (5 脚)` 就近放置 `100 nF` 去耦电容；
   - `4 脚 (GND)` 与 `7 脚 (REF1)` 就近各自打过孔下主地平面，不跨芯片细线串联；
   - `INA_1 / INA_2` 靠近 MCU 端各补一组 `100 Ω + 1 nF` RC 低通滤波。
4. **（可选，仅针对小电流云台电机）**：若后续仅驱动 `< 0.5 A` 的 2804 类云台电机，可将 `R11 / R12` 由 `0.01 Ω` 增至 `0.05 Ω` 或 `0.1 Ω`，小电流分辨率提升 5~10 倍。
