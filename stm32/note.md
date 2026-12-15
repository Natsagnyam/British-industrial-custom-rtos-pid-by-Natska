
### Quick Usage Commands

```bash
# 1. Build STM32 firmware (default: Hall mode, I+D shunted)
make stm32 CMSIS_DIR=/path/to/CMSIS

# 2. Build in sensorless mode with Integrator & Differentiator active
make stm32 COMM_MODE=2 ENABLE_ID=1

# 3. Flash NUCLEO-F302R8 via ST-LINK (OpenOCD or st-flash)
make flash

# 4. Build and launch the Rust eGUI telemetry app
make run-egui




<ElicitationsGroup message="Choose what to tackle next on the firmware or build:">
  <Elicitation label="Add Makefile / build script" query="Can you write a Makefile and build command for the STM32F302 firmware?"/>
  <Elicitation label="Check USART1 / USART2 IRQ" query="How do I verify USART1 Modbus RTU and USART2 telemetry on the STM32F302?"/>
  <Elicitation label="Add RS-485 DE pin" query="How do I add a hardware DE/RE direction pin on USART1 for RS-485?"/>
</ElicitationsGroup>

Check whether your firmware expects the external crystal/MCO clock (`HSE` / `SB16`/`SB18` or `X3` crystal pads on STM32F302R8) or internal `HSI`/PLL, and confirm no unintended solder bridge shorts `NRST`, `BOOT0`, or SWD (`SWDIO`/`SWCLK`) lines.

Cross-check your active peripheral pin assignments in `src/stm32f302_hw.c`, `src/MultiTasking_BLDC.c`, and `src/bldc_pid_can.c` against the STM32F302R8LQFP64 / Nucleo-64 headers and any connected driver/CAN transceiver board (noting that CAN requires an external transceiver such as SN65HVD230/MCP2551 and proper ).

Leave `CAN_TX` and `CAN_RX` on the STM32F302R8 connected only to the transceiver's `TXD`/`D` and `RXD`/`R` pins. Placing 120 Ω from `CAN_TX` or `CAN_RX` to `GND` or `3.3 V` loads logic signals and does not terminate the differential bus.