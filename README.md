## Mission: To safeguard UK engineering projects against impractical academic RTOS and PID approaches. 

# British-industrial-custom-rtos-pid-by-Natska in C with runtime faults detectors in stm32
/stm32/ find the custom-rtos-pid code in C
![PID_stm32_in_C](/jpeg/PID_stm32_in_C.png)
**Repository:** `git@github.com:Natsagnyam/British-industrial-custom-rtos-pid-by-Natska.git`  
**Target Hardware:** STMicroelectronics NUCLEO-F302R8 (`STM32F302R8`, ARM Cortex-M4F @ $72\text{ MHz}$) + X-NUCLEO-IHM07M1 BLDC Power Stage  
**Telemetry & Host Stack:** USART2 (`115200 8N1` via ST-LINK VCP `/dev/ttyACM0`) + Rust `egui 0.29.1` Live Telemetry UI

---

## 1. Overview & Architecture

`British-industrial-custom-rtos-pid-by-Natska` is a deterministic, zero-heap bare-metal firmware and telemetry architecture engineered in strict C11 (`-Wall -Wextra -Werror -Wshadow -Wconversion -Wdouble-promotion`) for three-phase Brushless DC (BLDC) motor control.

Key pillars of this system:
1. **Deterministic Phase-Shifted Multitasking Scheduler (`MultiTasking_BLDC`):** A cooperative/ISR-driven task control block (TCB) scheduler inspired by British industrial real-time control practices, using deterministic phase offsets (`PHASE_SHIFT_MULTITASK`) to prevent timer-tick pileups and jitter on the fast commutation ISR.
2. **Exact $s$-Domain Matched Discrete PID Controller (`bldc_pid_can`):** A continuous-time $s$-domain PID formulation mapped cleanly into discrete-time execution at $T_s = 5\text{ ms}$ ($f_s = 200\text{ Hz}$), featuring compile-time shunt/bypass control (`ENABLE_INT_DIFF_TERMS`) for pure proportional ($P$) commissioning versus full $PID$ operation.
3. **Zero-Heap Runtime Bug Detector (`runtime_detector`):** Static ring-buffer fault and invariant monitor that captures timing overruns, invalid state transitions, and sensor/bus anomalies without dynamic allocation (`malloc`/`free`).
4. **500 ms CLI Telemetry & Fault Streamer (`cli_500ms`):** Fixed-buffer ASCII serializer streaming heartbeat metrics (`CLI t=...ms rpm01=... flg=0x...`) and asynchronous `[DETECTOR]` fault records over `USART2` (`PA2` TX / `PA3` RX) to both CLI terminals (`picocom`) and the `egui 0.29.1` host dashboard.

---

## 2. Custom British Industrial RTOS Scheduler (`MultiTasking_BLDC`)

### 2.1 Task Control Block (`TaskCtrlBlock_t`)

Each real-time task is statically allocated in `s_tasks[MAX_NUM_TASK]` with zero heap overhead:

```c
typedef struct TaskCtrlBlock {
    uint32_t   tick_ctr;     /* Countdown ticks until next execution */
    uint32_t   tick_period;  /* Reload period in ms */
    int32_t    phase_shift;  /* Initial startup stagger in ms */
    uint32_t   event_mask;   /* Event flags */
    uint32_t   status;       /* Runtime health/state bits */
    TaskFunc_t init_cb;      /* void (*)(void) initialization hook */
    TaskFunc_t run_cb;       /* void (*)(void) periodic execution hook */
    void (*step_ctr)(struct TaskCtrlBlock *self);
} TaskCtrlBlock_t;
```

### 2.2 Phase-Shifted Execution Model

In naive periodic schedulers where all tasks start with `tick_ctr = 0`, every task whose period divides the global tick fires on the exact same millisecond boundary (e.g., at $t = 500\text{ ms}$, all $1\text{ ms}$, $5\text{ ms}$, $10\text{ ms}$, $20\text{ ms}$, $100\text{ ms}$, and $500\text{ ms}$ tasks collide), causing worst-case latency spikes.

This scheduler assigns each task $i \in \{0, \dots, \text{MAX\_NUM\_TASK}-1\}$ an initial phase offset:

$$\phi_i = i \times \text{PHASE\_SHIFT\_MULTITASK} \quad [\text{ms}]$$

During each $1\text{ ms}$ tick inside `MultiTask_Tick1ms_ISR()`, `task_step_ctr()` decrements `phase_shift` until $\phi_i = 0$ before starting the periodic countdown `tick_ctr`. Consequently, task execution slots are staggered across time, leaving the `1 ms` commutation task (`ID_TASK_COMM_CTRL`) free of multi-task jitter.

### 2.3 Task Table & Rates

| Task ID | Enum Identifier | Period ($T$) | Frequency ($f$) | Initial Phase ($\text{PHASE\_SHIFT\_MULTITASK}=2$) | Responsibility |
| :--- | :--- | :---: | :---: | :---: | :--- |
| `0` | `ID_TASK_COMM_CTRL` | $1\text{ ms}$ | $1000\text{ Hz}$ | $0\text{ ms}$ | 6-step Hall / BEMF commutation & TIM1 PWM gate update |
| `1` | `ID_TASK_PID_LOOP` | $5\text{ ms}$ | $200\text{ Hz}$ | $2\text{ ms}$ | $s$-domain matched speed/current PID calculation |
| `2` | `ID_TASK_ADC_FEEDBACK` | $5\text{ ms}$ | $200\text{ Hz}$ | $4\text{ ms}$ | Potentiometer reference & phase/bus current ADC1 DMA read |
| `3` | `ID_TASK_CAN_BUS` | $10\text{ ms}$ | $100\text{ Hz}$ | $6\text{ ms}$ | Industrial CAN / Modbus frame processing |
| `4` | `ID_TASK_USB_TELEM` | $20\text{ ms}$ | $50\text{ Hz}$ | $8\text{ ms}$ | High-rate telemetry packet framing for eGUI |
| `5` | `ID_TASK_DIAG_HEALTH` | $100\text{ ms}$ | $10\text{ Hz}$ | $10\text{ ms}$ | Watchdog, thermal, and runtime invariant health checks |
| `6` | `ID_TASK_CLI_500MS` | $500\text{ ms}$ | $2\text{ Hz}$ | $12\text{ ms}$ | `USART2` ASCII status & `[DETECTOR]` fault log flush |

---

## 3. Custom PID Loop Theory & $s$-Domain Matching

### 3.1 Continuous-Time ($s$-Domain) Plant & Controller Formulation

Consider the electromechanical BLDC speed loop where motor angular velocity $\Omega(s)$ responds to applied voltage/duty command $U(s)$ with electrical/mechanical gain $K_m$ and dominant mechanical time constant $\tau_m$:

$$G_p(s) = \frac{\Omega(s)}{U(s)} = \frac{K_m}{\tau_m s + 1}$$

In the continuous Laplace ($s$) domain, the parallel-form PID controller acting on error $E(s) = \Omega_{\text{ref}}(s) - \Omega_{\text{meas}}(s)$ is defined as:

$$C(s) = \frac{U(s)}{E(s)} = K_p + \frac{K_i}{s} + \frac{K_d s}{\tau_f s + 1}$$

where:
* $K_p$ is the proportional gain,
* $K_i = \frac{K_p}{T_i}$ is the integral gain ($T_i$ = integral reset time in seconds),
* $K_d = K_p T_d$ is the derivative gain ($T_d$ = derivative rate time in seconds),
* $\tau_f = \frac{T_d}{N}$ ($N \in [8, 20]$) is the first-order low-pass derivative filter time constant preventing high-frequency ADC quantization noise amplification.

### 3.2 Pole-Zero Cancellation & Closed-Loop $s$-Domain Matching

To match the closed-loop step response to a desired natural frequency $\omega_n$ and damping ratio $\zeta$ (or critically damped first-order bandwidth $\omega_c = 1/\tau_{\text{cl}}$):

1. **PI Pole-Zero Cancellation:** Setting the controller zero at $s = -K_i / K_p = -1 / \tau_m$ cancels the motor's dominant mechanical pole $(\tau_m s + 1)$:

$$C_{\text{PI}}(s) G_p(s) = K_p \left(\frac{s + K_i/K_p}{s}\right) \left(\frac{K_m}{\tau_m s + 1}\right) = \frac{K_p K_m}{\tau_m s}$$

This yields a pure Type-1 open-loop integrator with closed-loop transfer function:

$$T(s) = \frac{C_{\text{PI}}(s) G_p(s)}{1 + C_{\text{PI}}(s) G_p(s)} = \frac{1}{\left(\frac{\tau_m}{K_p K_m}\right) s + 1} = \frac{1}{\tau_{\text{cl}} s + 1}$$

Matching a target closed-loop time constant $\tau_{\text{cl}}$ directly fixes the continuous $s$-domain gains:

$$K_p = \frac{\tau_m}{K_m \tau_{\text{cl}}}, \qquad K_i = \frac{K_p}{\tau_m} = \frac{1}{K_m \tau_{\text{cl}}}$$

2. **Full PID Second-Order Characteristic Matching:** When load inertia variations or back-EMF disturbances require derivative damping ($K_d > 0$), the closed-loop denominator matches the canonical second-order polynomial:

$$s^2 + 2\zeta\omega_n s + \omega_n^2 = 0$$

yielding:

$$K_p = \frac{2\zeta\omega_n \tau_m - 1}{K_m}, \qquad K_i = \frac{\omega_n^2 \tau_m}{K_m}, \qquad K_d = \frac{\tau_d}{K_m}$$

### 3.3 Exact Discretization ($s \rightarrow z$ Domain) at $T_s = 5\text{ ms}$

Because `ID_TASK_PID_LOOP` executes deterministically at $T_s = \text{POLLING\_SPEED\_PID\_LOOP\_ms} = 0.005\text{ s}$ ($f_s = 200\text{ Hz} \gg \omega_n / 2\pi$), the continuous $s$-domain operator is mapped to the $z$-domain via **Tustin (Bilinear) Transform** for the integrator and **Backward Euler** for the filtered derivative:

$$s \leftarrow \frac{2}{T_s} \frac{1 - z^{-1}}{1 + z^{-1}} \quad \text{(Integrator)}, \qquad s \leftarrow \frac{1 - z^{-1}}{T_s} \quad \text{(Filtered Derivative)}$$

At discrete step $k$, given $e[k] = r[k] - y[k]$:

1. **Proportional Term:**
   $$u_P[k] = K_p \, e[k]$$

2. **Integral Term (Trapezoidal / Tustin with Anti-Windup Clamping):**
   $$u_I[k] = \text{clamp}\!\left(u_I[k-1] + \frac{K_i T_s}{2}\big(e[k] + e[k-1]\big),\; u_{I,\min},\; u_{I,\max}\right)$$

3. **Filtered Derivative Term (Backward-Difference on Measurement to Avoid Setpoint Kick):**
   $$u_D[k] = \frac{\tau_f}{\tau_f + T_s} u_D[k-1] - \frac{K_d}{\tau_f + T_s}\big(y[k] - y[k-1]\big)$$

4. **Total Output & Hardware Shunt Switch (`ENABLE_INT_DIFF_TERMS`):**
   $$u[k] = \begin{cases} \text{clamp}\!\big(u_P[k],\; 0,\; \text{PWM}_{\max}\big), & \text{if } \texttt{ENABLE\_INT\_DIFF\_TERMS} = 0 \\[6pt] \text{clamp}\!\big(u_P[k] + u_I[k] + u_D[k],\; 0,\; \text{PWM}_{\max}\big), & \text{if } \texttt{ENABLE\_INT\_DIFF\_TERMS} = 1 \end{cases}$$

Setting `-DENABLE_INT_DIFF_TERMS=0` in the `Makefile` cleanly shunts/bypasses the integrator ($T_3$) and differentiator ($T_4$) stages during open-frame bench bring-up so integrator windup cannot occur while verifying commutation and telemetry.

---

## 4. Hardware Setup & Safety Checklist

> **WARNING — POWER STAGE SAFETY:**  
> Always disconnect motor phase leads and high-voltage DC bus power from the X-NUCLEO-IHM07M1 shield before flashing firmware, resetting the MCU, or verifying serial telemetry.

1. **Board:** STM32 NUCLEO-F302R8 (`MB1136`).
2. **ST-LINK Virtual COM Port (`USART2`):**
   * Verify **both jumper caps are installed on `CN3` (`TX` and `RX`)** so `PA2` (`USART2_TX`, `AF7`) and `PA3` (`USART2_RX`, `AF7`) route through the on-board ST-LINK/V2-1 to `/dev/ttyACM0`.
   * Serial parameters: **`115200` baud, `8` data bits, `N` parity, `1` stop bit (`115200 8N1`), no hardware/software flow control**.
3. **Commutation Mode Macro (`MOTOR_COMM_MODE`):**
   * `1` = `MOTOR_COMM_HALL` (3-channel Hall sensor feedback)
   * `2` = `MOTOR_COMM_SENSORLESS` (Back-EMF zero-crossing detection)

---

## 5. Full CLI Build, Flash & Verification Instructions

All development, compilation, flashing, and serial verification are performed from the command line without IDE overhead.

### 5.1 Prerequisites (Ubuntu / Debian Linux)

```bash
sudo apt update
sudo apt install -y build-essential git gcc-arm-none-eabi binutils-arm-none-eabi stlink-tools picocom psmisc
```

Verify your user belongs to the `dialout` and `plugdev` groups so `/dev/ttyACM0` and ST-LINK USB devices do not require `sudo`:

```bash
sudo usermod -aG dialout,plugdev "$USER"
```

### 5.2 Clone & Checkout Branch

```bash
git clone git@github.com:Natsagnyam/British-industrial-custom-rtos-pid-by-Natska.git
cd British-industrial-custom-rtos-pid-by-Natska
git checkout British-industrial-custom-rtos-pid-by-Natska
```

### 5.3 Clean Build, Static Detector Check & ST-LINK Flash

```bash
cd stm32
make clean && make detector-check && make && make flash-stlink
```

Expected output from `arm-none-eabi-size` and `st-flash`:

```text
   text	   data	    bss	    dec	    hex	filename
  12392	    192	   3984	  16568	   40b8	build/bldc_control_natska.elf
...
  7/7   pages written
INFO common_flash.c: Starting verification of write complete
INFO common_flash.c: Flash written and verified! jolly good!
```

### 5.4 Live Serial Verification via `picocom`

1. Ensure no other process (such as `screen` or the `egui` telemetry viewer) holds `/dev/ttyACM0`:
   ```bash
   fuser -v /dev/ttyACM0
   ```
2. Open `picocom` at `115200` baud:
   ```bash
   picocom -b 115200 /dev/ttyACM0
   ```
3. Press the black **`RS` (Reset)** button on the NUCLEO-F302R8 board.
4. Observe the boot banner and periodic `500 ms` telemetry lines:
   ```text
   CLI INIT
   CLI t=500ms rpm01=0 flg=0x00000000
   CLI t=1000ms rpm01=0 flg=0x00000000
   [DETECTOR] tick=1024 type=0x0001 code=0xE001 d0=0 d1=0
   ```
5. To exit `picocom`, press **`Ctrl-A`** followed by **`Ctrl-X`**.

---

## 6. Repository Structure

```text
British-industrial-custom-rtos-pid-by-Natska/
├── README.md                          # Architecture, s-domain PID math, & CLI guide
└── stm32/
    ├── Makefile                       # Strict C11 Cortex-M4F build & st-flash rules
    ├── STM32F302R8Tx_FLASH.ld         # 64 KiB Flash / 40 KiB SRAM linker script
    ├── include/
    │   ├── MultiTasking_BLDC.h        # Phase-shifted TCB scheduler definitions
    │   ├── bldc_pid_can.h             # s-domain matched PID & CAN/Modbus interface
    │   ├── stm32f302_hw.h             # TIM1, ADC1 DMA, GPIO, & USART2 HAL headers
    │   ├── runtime_detector.h         # Zero-heap fault ring buffer & event structs
    │   └── cli_500ms.h                # 500 ms CLI heartbeat & scheduler task adapters
    └── src/
        ├── main.c                     # System entry, scheduler init, & fault flush loop
        ├── MultiTasking_BLDC.c        # Deterministic phase-shifted scheduler core
        ├── bldc_pid_can.c             # Discrete PID execution & commutation logic
        ├── stm32f302_hw.c             # STM32F302R8 peripheral & USART2 TDR driver
        ├── runtime_detector.c         # Static invariant checker & ring buffer
        └── cli_500ms.c                # Zero-allocation ASCII formatter & task callbacks
```

## 7. MIT License. Copyright (c) 2026 Natsagnyam Namkhai (Natska)

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
