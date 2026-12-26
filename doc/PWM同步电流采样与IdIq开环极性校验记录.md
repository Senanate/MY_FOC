# MY_FOC 开发记录：PWM 中心对齐同步采样与 Id/Iq 开环极性校验

> **适用工程**：`MY_FOC`（APM32F103C8 @ 72 MHz 无 FPU + DRV8313 + AS5600 + 双相 INA240A2）  
> **实施策略**：最小改动、先验极性再合电流环（阶段 1 保持原有速度 PI 环运行，仅升级电流同步采样并开环输出 `Id / Iq`）  
> **记录日期**：2026-12-24

---

## 一、为什么要先做“PWM 同步采样 + 开环 Id/Iq 校验”

在直接闭合 `Iq` 电流力矩环前，必须先解决两个实测硬件前置条件：

1. **消除异步采样带来的 PWM 开关毛刺**  
   此前 `TIM2` 工作在 `50 kHz` 边沿对齐模式，`ADC1` 在 `1 kHz` 主循环中软件随机触发采样，采样时刻经常踩中功率管开关沿（尤其 PCB 上 `INA_2` 模拟走线与 `W_P` 开关功率线跨层交叉），导致电流波形出现周期性尖刺。若把带毛刺的电流直接送入电流 PI 环，会引起剧烈抖动与啸叫。
2. **先验极性与正交性，避免合环变正反馈**  
   如果硬件相序（`TIM2 CH1/2/3` 对应的 `U/V/W`）、电流采样正方向、或 `s_sensor_dir` 符号与假设相反，直接闭合 `Iq` 电流环会把负反馈变成**正反馈**，电机上电瞬间会以最大电压猛冲。先保留已稳定的电压速度环，开环计算并观测 `Id / Iq`，确认正向加载时 **`Iq > 0`、`Id ≈ 0`**，再合电流环最安全。

---

## 二、CubeMX 改动清单与底层原理（`MY_FOC.ioc`）

### 1. 修改汇总表

| 外设 | 参数项 | 改前 | 改后 | 核心作用 |
| --- | --- | --- | --- | --- |
| **TIM2** | `Counter Mode` | `Up` | `Center Aligned mode 1` | 中心对齐对称 PWM，`ARR=1440-1` 下频率变为 `25 kHz`，波峰 `1439` 处留出无开关静默窗 |
| **TIM2** | `Channel 4` | `Disable` | `PWM Generation No Output` | 借用 CH4 内部比较器产生 `OC4REF`，**不占用物理引脚 `PA3 (DRV_EN)`** |
| **TIM2** | `CH4 Mode` / `Pulse` | — | `PWM mode 2` / `1194` | 上行计数跨过 `1194` 时产生上升沿，每 PWM 周期仅触发 1 次（`25 kHz`），采样精确跨波峰居中 |
| **TIM2** | `Master Output Trigger (TRGO)` | `Reset` | `Output Compare (OC4REF)` | 将 CH4 内部比较信号连接到 ADC1 外部触发线 |
| **ADC1** | `Injected External Trigger` | `Software` | `Timer 2 Trigger Out event` | 注入组 W/V 两相由 `TIM2_TRGO` 硬件零抖动自动触发 |
| **ADC1** | `Sampling Time` (Rank1/2) | `28.5 Cycles` | 保持 `28.5 Cycles` | 两相串联总耗时 `6.83 µs`，兼顾采样精度与窗口余量 |
| **NVIC** | `ADC1 and ADC2 global interrupts` | 关闭 | 使能，抢占优先级 `1` | `25 kHz` 中断及时收走 `JDR1/JDR2` 累加；优先级高于 `USART1 (2)` 和 `SysTick (15)` |

### 2. 关键设计原理详解

```text
TIM2 CNT
  1439 (波峰：三相全低电平，零矢量 V0 中心，无任何开关管翻转)
    /\
   /  \      ← ADC1 注入组两相转换窗口 (6.83 µs)：Rank1(W) 在左侧结束于波峰，Rank2(V) 在右侧紧随完成
  /    \
1194────1194 ← PWM mode 2：上行越过 1194 输出上升沿(触发 ADC)，下行越过 1194 输出下降沿(ADC 忽略)
 /        \
475~965    \ ← 三相 PWM 开关翻转区（U_LIMIT=2V 时距 1194 仍有 > 3 µs 静默余量）
0          0
```

- **为什么用中心对齐 `25 kHz`？**  
  中心对齐计数轨迹为 `0 → 1439 → 0`，周期长度翻倍：
  $$f_{\text{PWM}} = \frac{72\text{ MHz}}{2 \times 1439} \approx 25.02\text{ kHz}$$
  仍高于人耳听觉上限（`20 kHz`）无啸叫，且 `FOC/foc.c` 中的 `PWM_PERIOD = 1440.0f` 无需修改。同时在波峰 `CNT = 1439` 处，PWM1 模式下三相均满足 `CNT >= CCR`，全部下管导通（零矢量 `V0`），处于整个开关周期噪声最低点。
- **为什么用 `OC4REF` 而不用 `TRGO = Update Event`？**  
  高级定时器 `TIM1` 拥有重复计数器 `RCR` 可隔半周期触发，但通用定时器 **`TIM2` 没有 `RCR`**。在中心对齐模式下 `TIM2` 的 Update 事件会在**波峰与波谷各触发一次**（`50 kHz` / `20 µs`），对无 FPU 的 Cortex-M3 造成双倍中断负担；而使用 `CH4 (PWM Generation No Output)` 的 `OC4REF` 每周期仅在波峰左侧产生**一个上升沿**，精准锁死在 `25 kHz`（`40 µs`）。
- **为什么是 `PWM mode 2` 且 `Pulse = 1194`？**  
  - `ADC1` 硬件外部触发仅响应 `TRGO` 上升沿。`PWM mode 2` 规定 `CNT < CCR4` 为低、`CNT >= CCR4` 为高，因此上升沿精准出现在**上行冲向波峰**的 `1194` 时刻，下行跨过 `1194` 为下降沿被硬件忽略。
  - `ADC1` 时钟 `12 MHz`（`PCLK2 / 6`），单通道耗时 `28.5 + 12.5 = 41` 周期，W/V 两相串联转换总耗时：
    $$T_{\text{conv}} = \frac{2 \times 41}{12\text{ MHz}} = 6.83\ \mu\text{s} \approx 492\text{ ticks (@ 72 MHz)}$$
    提前半个转换时间触发：$1439 - \frac{492}{2} \approx 1194$，使 Rank1（W 相）刚好结束在波峰 `1439`，Rank2（V 相）紧随其后完成，两相均远离所有开关沿。
- **注意 CubeMX 副作用**：  
  `.ioc` 基于 `STM32F103C8Tx`，每次 `GENERATE CODE` 会把 `MDK-ARM/MY_FOC.uvprojx` 中的 `<Device>` 覆盖回 `STM32F103C8`（而 Pack 仍是 `Geehy.APM32F1xx_DFP`）。本次未新增 `.c` 文件，直接还原 `MY_FOC.uvprojx` 保持 `<Device>APM32F103C8</Device>` 即可。

---

## 三、嵌入式代码改动与实现原理

本次严格按最小改动原则修改了 **4 组文件**（不动 `FOC/pid.c`、`FOC/filter.c`、`Bsp/serial.c`）：

### 1. 绕开 STM32F1 HAL `JEOC` 中断已知 Bug（`Core/Src/stm32f1xx_it.c`）
查阅 `Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_adc.c`（L1853–L1860）可见，F1 HAL 库的 `HAL_ADC_IRQHandler()` 存在如下判断：

```c
if(ADC_IS_SOFTWARE_START_INJECTED(hadc) ||
   (HAL_IS_BIT_CLR(hadc->Instance->CR1, ADC_CR1_JAUTO) &&
    (ADC_IS_SOFTWARE_START_REGULAR(hadc) && (hadc->Init.ContinuousConvMode == DISABLE))))
{
    __HAL_ADC_DISABLE_IT(hadc, ADC_IT_JEOC);
}
```

当注入组采用外部硬件触发（`T2_TRGO`）、`JAUTO = 0`，而未使用的常规组保持默认软件触发 + 单次模式时，上述条件后半段恒为真，**会导致 HAL 在第一次中断后自动关闭 `ADC_IT_JEOC`**，后续采样彻底停摆。

**实现方式**：在 `ADC1_2_IRQHandler()` 的 `USER CODE BEGIN ADC1_2_IRQn 0` 区域直接判 `ADC_FLAG_JEOC`、清除 `ADC_FLAG_JSTRT | ADC_FLAG_JEOC`、调用 `inline_current_sense_irq_handler()` 并 `return;`。既彻底规避该 Bug，又将 `25 kHz` 中断执行时间压至 **`< 2 µs`**（CPU 占用 `< 5%`）。

### 2. 25 kHz 中断过采样累加与原子读取（`FOC/InlineCurrentSense.h/.c`）
- **中断累加 (`inline_current_sense_irq_handler`)**：每 `40 µs` 直接从注入数据寄存器 `JDR1`（W 相）和 `JDR2`（V 相）读出 12 位结果并累加至 `s_acc_w`、`s_acc_v`、`s_acc_cnt`。
- **防撕裂原子快照 (`fetch_and_clear_acc`)**：主循环读取时保存 `PRIMASK` → `__disable_irq()` → 一次性拷贝并清零 `s_acc_w / s_acc_v / s_acc_cnt` → 恢复中断使能，避免 32 位累加值与计数在主循环和 `25 kHz` 中断间出现半更新撕裂。
- **硬件触发零偏标定 (`inline_current_sense_init`)**：
  1. 先调用 `HAL_ADCEx_Calibration_Start(&hadc1)` 执行电容阵列自校准（此时未置位 `JEXTTRIG`，不会被 TIM2 打断）；
  2. 调用 `HAL_ADCEx_InjectedStart_IT(&hadc1)` 开启 `T2_TRGO` 硬件触发与 `JEOC` 中断；
  3. 等待中断累计满 `128` 拍（`128 × 40 µs ≈ 5.12 ms`，超时 `20 ms`）求浮点均值作为 `s_off_w / s_off_v`，之后保持中断常驻后台运行。
- **1 kHz 过采样平均 (`inline_current_sense_read`)**：主循环每 `1 ms` 取一次累计值（约 `25` 拍平均），直接用浮点均值 `avg_w / avg_v` 扣除零偏换算 `Iw / Iv / Iu = -(Iv + Iw)`。相比单次采样，过采样平均可把随机噪声降低约 $\sqrt{25} = 5$ 倍，且无任何 `while` 阻塞等待。

### 3. 幅值不变 Clarke + Park 正变换与符号约定（`FOC/foc.h/.c`）
新增 `foc_clarke_park(iu, iv, iw, angle_rad, &id_out, &iq_out)`，与现有 `set_phase_voltage()` 中的逆变换严格互逆：

1. **电角度换算**（与 `foc_set_torque` 完全一致）：
   $$\theta_e = \text{normalize}\bigl(s_{\text{dir}} \cdot P \cdot \theta_m - \theta_{\text{zero}}\bigr)$$
2. **幅值不变 Clarke 变换**（利用 $I_u + I_v + I_w = 0$，直接用两相实测值消去误差传递）：
   $$I_\alpha = I_u, \qquad I_\beta = \frac{1}{\sqrt{3}}(I_v - I_w)$$
3. **Park 正变换**（与 `Ualpha = Ud*cos - Uq*sin`、`Ubeta = Ud*sin + Uq*cos` 严格互逆）：
   $$I_d = I_\alpha \cos\theta_e + I_\beta \sin\theta_e, \qquad I_{q,\text{el}} = -I_\alpha \sin\theta_e + I_\beta \cos\theta_e$$
4. **机械力矩方向统一**：
   $$I_q = s_{\text{dir}} \cdot I_{q,\text{el}}$$
   因 `foc_set_torque()` 在输出时给 `Uq` 乘了 `s_sensor_dir`，这里对 `Iq` 同样乘 `s_sensor_dir`，从而无论编码器安装正反，**正转速/正向加载恒对应 `Iq > 0`，反转恒对应 `Iq < 0`**。

### 4. 启动时序调整与主循环监控（`Core/Src/main.c`）
- **上电时序**：必须保证先开启 `TIM2` PWM（执行 `set_phase_voltage(0, 0, 0)` 输出 50% 零差压，此时 `TIM2_CH4` 已开始 `25 kHz` 触发），同时**保持 `DRV_EN = LOW`（无电流）**，再调 `inline_current_sense_init()` 标定零偏；标定完成后再拉高 `DRV_EN` 执行 `foc_align_sensor()`，校准结束立即读一次 `inline_current_sense_read()` 排空校准期间的累加样本。
- **1 kHz 主循环**：
  - 每周期无条件调用一次 `inline_current_sense_read(&g_current)`（即使 I2C 异常也能持续排空累加器，彻底杜绝 32 位累加溢出）；
  - 保留原有 `foc_velocity_control()` 和 RTT 在线调速（可通过 VOFA+ 实时切 `15` / `-15` / `0`）；
  - 每 `2 ms (500 Hz)` 通过 `JustFloat` 发送 5 通道：**`I0 = Id`、`I1 = Iq`、`I2 = Iu`、`I3 = Iv`、`I4 = vel_rad`**。

---

## 四、实机烧录验收与异常排查指南

烧录后按 `conda activate yolo5` → `python scripts/rtt_to_vofa.py` 连接 VOFA+（`TCP Client 127.0.0.1:9090`，`JustFloat`），核对以下 4 项：

| 验收项 | 预期现象 | 若异常时的原因与修法 |
| --- | --- | --- |
| 1. 开机零偏 | `cs_init ret:0`，`off_w / off_v ≈ 2048` | 若 `ret = 3 (HAL_TIMEOUT)`，说明 `TIM2_CH4` 未触发 `ADC1`，核查 `tim.c` 中 `Pulse = 1194` 与 `TIM_TRGO_OC4REF` |
| 2. 相电流波形 | `I2 (Iu)`、`I3 (Iv)` 正弦光滑，之前绿线负波谷周期毛刺明显消失 | 若仍有微弱尖刺，确认示波器/VOFA+ 下 `U_LIMIT` 占空比是否过大，或将 `SamplingTime` 改为 `13.5 Cycles` + `Pulse = 1283` |
| 3. 正转加载极性 | 设 `target_vel = 15`，手轻捏转轴增加阻力：**`I1 (Iq)` 明显为正且随阻力增大，`I0 (Id)` 保持在 `0` 附近** | ① **`Iq` 为负、`Id ≈ 0`**：两相电流采样极性整体反向，在 `InlineCurrentSense.c` 中将 `iw/iv` 取反；<br>② **`Id`、`Iq` 以 2 倍电频率大幅正弦波动**：`TIM2` 三相与 `U/V/W` 物理相序不一致（例如 V/W 互换），互换 Clarke 中的 `iv/iw` 后复测；<br>③ **`Id` 不为 0 且随负载偏大**：`s_zero_el` 零偏有相位偏差，检查 `U_ALIGN` 吸合是否充分 |
| 4. 反转极性 | VOFA+ 发送 `-15\n` 反转并轻捏加载：**`I1 (Iq)` 明显为负，`I0 (Id)` 仍接近 `0`** | 同上核查极性与相序 |

> **阶段 1 实机验收结果**：实测通过——正转时 `Iq > 0`、反转时 `Iq < 0`，极性与相序已确认对齐，随即进入阶段 2 合入电流力矩闭环。

---

## 五、阶段 2：电流力矩闭环（`Id = 0, Iq = target_iq`）实现与调试

### 1. 控制架构与实现原理

```text
                       ┌─ 0 - Id_filt ──────► s_id_pid (PI) ──► Ud ─┐
(Iu, Iv, Iw) ─► Clarke+Park ─► LPF                                  ├─► 逆Park+SVPWM ─► TIM2
                       └─ target_iq - Iq_filt ► s_iq_pid (PI) ► Uq ─┘
                          (同一次 sinf/cosf 复用于 Park 与逆 Park)
```

1. **复用单次三角函数（`FOC/foc.c`）**  
   将原 `set_phase_voltage()` 中的逆 Park + 逆 Clarke + SVPWM 抽取为内部函数 `set_phase_voltage_sc(Uq, Ud, sa, ca)`。在 `foc_current_control()` 中只计算一次 `sinf(angle_el)` / `cosf(angle_el)`，同时供 Park 正变换和逆 Park 变换共用，在无 FPU 的 Cortex-M3 上单周期节省约 `20 µs` 软浮点耗时。
2. **双路独立 PI 与防饱和（复用 `FOC/pid.c` 与 `FOC/filter.c`）**  
   - **滤波**：`s_id_lpf`、`s_iq_lpf`（`CURR_LPF_TF = 0.002f` s）对变换后的 `Id / Iq` 做一阶低通滤波，滤除残留 ADC 量化抖动。
   - **闭环 PI**：`s_id_pid`（目标 `Id = 0` 实现最大转矩电流比 MTPA）、`s_iq_pid`（目标 `Iq = target_iq`）均采用保守起步参数 **`CURR_KP = 1.5f` (V/A)**、**`CURR_KI = 30.0f` (V/(A·s))**，输出限幅为 `U_MAX`（`2.0f V`）并内置条件积分抗饱和。
   - **方向一致性**：`Iq` 反馈值乘以 `s_sensor_dir` 对齐机械力矩方向，输出到 `set_phase_voltage_sc()` 时同样对 `uq` 乘以 `s_sensor_dir` 还原到电角度坐标系 `q` 轴，确保 `s_sensor_dir = ±1` 两种安装方向均为严格负反馈。
   - **状态复位 (`foc_current_reset`)**：在 `foc_align_sensor()` 校准结束后及主循环连续 `20 ms` I2C 掉线保护中清零 `Id / Iq` 积分与滤波状态，防恢复冲击。
3. **RTT 通用指令扩展（`Bsp/serial.h/.c`）**  
   将 `rtt_cmd_poll(float *val_out, float max_abs)` 扩展为由调用方传入安全限幅，兼容纯数字以及 `v=/vel=`、`i=/iq=` 前缀；新增 `#define RTT_TARGET_IQ_MAX 0.30f`（匹配 `U_LIMIT = 2.0 V` 下 2804 电机安全稳态电流上限）。
4. **模式切换与 `0 A` 安全默认启动（`Core/Src/main.c`）**  
   - 新增宏开关 `FOC_RUN_MODE`（`FOC_MODE_TORQUE` / `FOC_MODE_VELOCITY`），当前默认切为 `FOC_MODE_TORQUE`；
   - `g_target_iq` 上电默认 **`0.0f A`**（空载给非零恒定力矩会导致电机自由加速，必须默认 `0 A` 保障安全）；
   - 500 Hz VOFA+ `JustFloat` 5 通道自动切为 **`I0 = Id`、`I1 = Iq`、`I2 = g_target_iq`、`I3 = Iu`、`I4 = Iv`**。

### 2. 实机调试与 PI 整定步骤

1. **零力矩验证**：烧录复位后 `g_target_iq = 0 A`，手拨转轴应顺滑无明显阻力，VOFA+ 上 `I0 (Id) ≈ 0`、`I1 (Iq) ≈ 0`。
2. **捏轴阶跃跟踪**：**用手轻捏住转轴提供负载阻力**，在 VOFA+ 底部发送框（勾选发送新行 `\n`）依次发送 `0.05` → `0.10` → `0.15` → `-0.10` → `0`（或 `iq=0.1`）：
   - 手上可直观感受到与设定值成正比的平稳力矩；
   - VOFA+ 上 **`I1 (Iq)` 应平稳跟踪 `I2 (g_target_iq)` 且无稳态静差**，**`I0 (Id)` 维持在 `0` 附近**。
3. **PI 参数微调与电压余量说明**：
   - 若阶跃收敛偏慢，可逐步加大 `CURR_KI`（如 `30 → 60 → 100`）并适当调高 `CURR_KP`（如 `1.5 → 2.5`），观察 VOFA+ 波形做到响应快且无超调振荡；
   - 当前 `U_LIMIT = 2.0 V`，按 2804 电机相电阻 `5~8 Ω` 估算稳态最大电流约 `0.25~0.4 A`；后续需要更大输出力矩时，同步按需提高 `U_LIMIT` 和 `RTT_TARGET_IQ_MAX` 即可；
   - 松手空载给非零 `Iq` 时，电机在恒力矩下加速直到反电动势顶到 `U_LIMIT`（此时实际 `Iq` 会回落至维持空载摩擦所需的小电流），属于正常电磁物理现象。

---

## 六、实测问题排查与修复：空载高速转动时 `Id` 偏大（`+0.13 A`）

### 1. 现象与定位
- **停机零点正常**：发 `0 A` 时 `Id ≈ 0.0009 A`、`Iq ≈ 0.0012 A`、`Iu ≈ 0.0012 A`、`Iv ≈ -0.0005 A`（零偏 `< 1 mA`）。
- **空载转动异常、堵转正常**：空载发 `0.05 A` 加速后，`Iq` 稳在 `0.05 A`，但 `Id` 在 ~`900 ms` 处折弯锁死在 `+0.13 A`（相电流幅值 `±0.14 A`）；**手捏住转轴堵转（$\omega = 0$）后，`Id` 立刻归 `0`**。
- **根因**：高速转动下三段未补偿延迟叠加（AS5600 默认 16× 慢速滤波 `~2.2 ms` + `main.c` 先读过去 `1 ms` 电流再读 `0.45 ms` I2C 角度造成 `~0.75 ms` 错位 + `1 kHz` PWM 保持 `0.5 ms`），合计约 `3 ms` 延迟，在 `50 rad/s`（7 极对）下形成 `~50°` 电角度滞后；真实 q 轴反电动势向滞后的 d 轴投影出负电压推高 `Id`，导致 `s_id_pid` 顶死在 `-2.0 V` 限幅进入“弱磁 + 假力矩”稳态。

### 2. 三处最小修复（2026-12-26）
1. **AS5600 切高速滤波（`FOC/as5600.h/.c`）**：在 `as5600_init()` 中写易失寄存器 `0x07 = 0x07`（`SF = 11` 2× 慢滤波 `0.286 ms` + `FTH = 001` 6 LSB 快速滤波，不烧录 OTP）。
2. **对齐电流与角度采样窗（`Core/Src/main.c`）**：改为先排空累加器 → 立即 `as5600_get_angle()`（`~0.45 ms`）→ 紧接着 `inline_current_sense_read()`，使取出的 ~11 拍电流均值中心与读角时刻重合。
3. **高速电角度超前补偿 + 提高电流环带宽（`FOC/foc.c`）**：复用 `s_vel_lpf` 估算角速度 `vel_filt`，对 Park 角度补 `CURR_ANG_LAG_S (0.30 ms)`、对逆 Park 角度额外补 `CURR_PWM_LEAD_S (0.25 ms) + 0.5 * Ts`；同时将电流环参数提至 `CURR_KP = 2.5f`、`CURR_KI = 80.0f`。


