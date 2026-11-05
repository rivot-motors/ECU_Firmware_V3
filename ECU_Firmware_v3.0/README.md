# RIVOT ECU Firmware V3.0

Core embedded firmware for the **RIVOT NX100 High-Performance Electric Scooter** Electronic Control Unit (ECU), built on the **STM32F446RET6** (ARM Cortex-M4) and **FreeRTOS (CMSIS-RTOS v2)**.

---

## 1. System Architecture & Platform Overview

```
                      ┌───────────────────────────────────────────┐
                      │        RIVOT NX100 ELECTRIC SCOOTER       │
                      └───────────────────────────────────────────┘

 [OFF-BOARD FAST CHARGER]       [TRAKMATE TMD024 T-BOX]       [ANDROID VCU DASHBOARD]
           │                              │                             │
    CAN1 (CHAdeMO)                 CAN2 @ 250 kbps                USART3 (115200)
    (PA11 / PA12)                  (PB12 / PB13)               DMA Ping-Pong + IDLE
           │                              │                             │
           └──────────────────────► ┌─────▼───────────────────────┐ ◄───┘
                                    │    STM32F446RET6 ECU V3     │
                                    │  ARM Cortex-M4 @ 90/180MHz  │
                                    │   FreeRTOS (CMSIS-RTOS v2)  │
                                    └──────────────┬──────────────┘
                                                   │
                  ┌────────────────────────────────┼────────────────────────────────┐
                  ▼                                ▼                                ▼
         [HIGH-VOLTAGE SAFETY]           [ACTUATORS & LOCKS]               [LIGHTS & SWITCHES]
      - HV Contactor Driver (PB5)     - Handlebar Lock DWT (PC2)        - Turn Indicators (PC10/PC12)
      - Auxiliary Feedback (PB3)      - Seat Latch Solenoid (PC9)       - Tail Lamp & Brake SW (PA6/PA0)
      - Charger CP Detect (PB7)       - 12V Switched Ignition (PB15)    - Regen Braking DAC (PA4)
```

| Parameter | Specification | Details |
| :--- | :--- | :--- |
| **Microcontroller** | **STM32F446RET6** | ARM Cortex-M4 with FPU, 90 MHz sysclock (PLL from 8 MHz HSE crystal) |
| **Memory** | **512 KB Flash / 128 KB SRAM** | Sectors 0–3 for App, Sector 7 (`0x08060000`) reserved for OTP Identity |
| **RTOS Kernel** | **FreeRTOS (CMSIS-RTOS v2)** | 9 application tasks, 4 message queues, statically allocated mutexes |
| **Dual bxCAN** | **CAN1 & CAN2** | CAN1: DC Fast Charger; CAN2: Powertrain (BMS, Motor Controller, TrakMate) |
| **UART Interfaces** | **USART3 & USART2** | USART3: Android VCU (DMA Ping-Pong + IDLE); USART2: ST-Link / CLI Debug |
| **Analog / DAC** | **DAC1 Channel 1 (PA4)** | Generates analog regen voltage (0.8 V idle, 2.5 V active) to motor controller |

---

## 2. Hardware Pinout & Peripheral Mapping (ECU V3.0)

| Pin | Peripheral / Signal | Function & Electrical Specification |
| :--- | :--- | :--- |
| **PB10** | `USART3_TX` | VCU UART Transmit to Android Dashboard (AF7, 115200 baud) |
| **PC5** | `USART3_RX` | VCU UART Receive via DMA1 Stream 1 + IDLE line interrupt |
| **PA2** | `USART2_TX` | Debug UART Transmit / Serial Telemetry CLI (AF7, 115200 baud) |
| **PA3** | `USART2_RX` | Debug UART Receive / Interactive CLI commands (AF7) |
| **PA11** | `CAN1_RX` | Off-board Charger CAN Receive (AF9) |
| **PA12** | `CAN1_TX` | Off-board Charger CAN Transmit (AF9) |
| **PB12** | `CAN2_RX` | Vehicle Powertrain CAN Receive (AF9, 250 kbps) |
| **PB13** | `CAN2_TX` | Vehicle Powertrain CAN Transmit (AF9, 250 kbps) |
| **PB5** | `HV_CONTACTOR` | Main High-Voltage DC Contactor coil MOSFET driver (Active HIGH) |
| **PB3** | `CONTACTOR_FEEDBACK` | Auxiliary mirror contact weld feedback (Input PULLUP, Active LOW = Closed) |
| **PB7** | `CP_LINE_DETECT` | Charger Gun Control Pilot sense line (Input PULLUP, Active LOW = Gun Plugged) |
| **PB15** | `SWITCHING_12V` / `KL15`| 12V Switched Auxiliary Power Rail / Ignition MOSFET |
| **PB14** | `VCU_PWR` | 12V Power to Android VCU Display (Active LOW cut for 10-press reset) |
| **PC2** | `HANDLE_LOCK` | Steering Lock single-wire bit-banged pulse driver (ARM DWT microsecond timing) |
| **PC9** | `SEAT_LOCK` | Seat Latch Solenoid single-wire timed pulse driver |
| **PC10** | `LEFT_IND_LAMP` | Left Turn Indicator Lamp driver (333 ms flasher cycle) |
| **PC12** | `RIGHT_IND_LAMP` | Right Turn Indicator Lamp driver (333 ms flasher cycle) |
| **PA6** | `TAIL_LAMP` | Rear Tail Lamp / Brake Light output (Active HIGH) |
| **PA0** | `BRAKE_INP` | Push-to-off Digital Brake Switch input (Input PULLUP, Active LOW = Pulled) |
| **PA4** | `DAC1_OUT1` | Regenerative Braking analog control signal (0.8 V idle -> 2.5 V active) |
| **PC0** | `LEFT_IND_SW` | Handlebar Left Turn switch input (Input PULLUP, Active LOW) |
| **PB1** | `RIGHT_IND_SW`| Handlebar Right Turn switch input (Input PULLUP, Active LOW) |
| **PB2** | `OFF_INDICATOR_INP` | Indicator Cancel switch input (Input PULLUP, Active LOW) |
| **PC6** | `HAZARD_SW` | Hazard Light switch input (Input PULLUP, Active LOW) |
| **PC1** | `SEAT_BTN` | Handlebar / Body Seat Pop momentary push-button (Active LOW) |
| **PC8** | `HIGH_BEAM_SENSE` | High Beam headlight sense input (PULLDOWN, with 10-press emergency reset) |

---

## 3. FreeRTOS Tasks & Message Queues

### Application Tasks
1. **`UartRxTask` (Priority: AboveNormal, Stack: 2048 bytes):**  
   Reads raw DMA frames from `uartRxQueue` and processes them through the `parse_vcu_frame()` state machine.
2. **`CanToUartBridgeTask` (Priority: High, Stack: 2048 bytes):**  
   Routes Charger frames (CAN1 `0x18FF50E5`) to BMS (CAN2) and BMS requests (`0x1806E5F4`) to Charger (CAN1); decodes Motor Controller and Daly BMS frames into `rideos_telemetry`; handles TrakMate remote commands (`0x300`); forwards all CAN traffic to the Android VCU.
3. **`VcuCommandDispatcherTask` (Priority: High, Stack: 1024 bytes):**  
   Executes incoming vehicle control commands (handle lock, seat lock, 12V ignition rail).
4. **`ActuatorControlTask` (Priority: High, Stack: 1024 bytes):**  
   Executes microsecond-precision bit-banged pulse sequences for handle lock and seat release using the Cortex-M **DWT cycle counter**.
5. **`TelemetryHeartbeatTask` (Priority: Normal, Stack: 1024 bytes):**  
   Runs every 100 ms: computes Coulomb counting, trip distance, regenerative energy recovery; broadcasts TrakMate Method B frames (`0x100`, `0x101`); emits 1 Hz VCU heartbeat and refreshes the Independent Watchdog (`hiwdg`).
6. **`VehicleLightingTask` (Priority: Normal, Stack: 1024 bytes):**  
   Manages turn signal blink timing (333 ms), hazard modes, lock/unlock feedback blinks (State 4), and the PC8 10-press emergency shutdown trigger.
7. **`SeatUnlockButtonTask` (Priority: Low, Stack: 1024 bytes):**  
   Debounces the physical seat latch push-button (`PC1`) with a 500 ms press filter.
8. **`BrakeMonitorTask` (Priority: Normal, Stack: 1024 bytes):**  
   Samples the digital brake switch (`PA0`) with software debounce; toggles rear tail lamp (`PA6`) and modulates DAC1 regen voltage (`PA4`).
9. **`CanHealthMonitorTask` (Priority: Normal, Stack: 2048 bytes):**  
   Supervises CAN1/CAN2 Bus-Off states, debounces the charger gun Control Pilot line (`PB7`), and governs the 4-layer fail-safe HV contactor state machine with a 2000 ms weld settle delay.
10. **`defaultTask` (Priority: Normal, Stack: 1024 bytes):**  
    Interactive Serial CLI over USART2 (`'t'`/`'T'` toggles telemetry logging, `'h'`/`'?'` shows help).

### Message Queues
- **`canRxQueue`** (16 x `CanRxMsg_t`): Decouples CAN hardware ISRs from frame processing.
- **`vcuCommandQueue`** (100 x `ControlCmd_t`): Buffer for parsed Android VCU commands.
- **`actuatorCommandQueue`** (10 x `LockCmd_t`): Commands dispatched to the actuator bit-bang task.
- **`uartRxQueue`** (10 x `UartRxFrame_t`): Raw DMA buffer frames passed from USART3 IDLE ISR.

---

## 4. Safety & Silicon Traps Architecture

The firmware incorporates robust safeguards against embedded silicon quirks and physical transients:

1. **bxCAN Level-Trigger Storm Prevention:**  
   `CAN_IT_TX_MAILBOX_EMPTY` is level-triggered and continuously asserts IRQs when mailboxes are empty. The firmware relies on software polling (`HAL_CAN_GetTxMailboxesFreeLevel`) and circular queues to prevent CPU starvation.
2. **DMA Status Flag Clear Sequences:**  
   Uses clean double-buffered reloads to prevent DMA stream hardware lockouts caused by uncleared status flags in `LISR`/`HISR`.
3. **Contactor Contact Weld Delay (Inductive Flyback):**  
   Relay coils with flyback diodes take hundreds of milliseconds for magnetic flux to collapse. The firmware enforces a mandatory **2000 ms mechanical settle delay** after commanding coil OFF before evaluating mirror feedback (`PB3`).
4. **Thread-Safe & ISR-Safe `printf`:**  
   `_write()` in `syscalls.c` inspects `__get_IPSR() != 0`. In ISR contexts, mutex acquisition is safely bypassed to prevent kernel asserts; in task contexts, output is serialized via a static FreeRTOS mutex (`_printf_mutex`).

---

## 5. Development, Flashing & Diagnostics

### Flashing via SWD
A PowerShell script is provided to flash the firmware binary using `STM32_Programmer_CLI`:
```powershell
.\flash.ps1
```

### Serial Telemetry & CLI Monitor
The ECU communicates with the PC via an ESP32 hardware UART bridge (`ECU_ESP32_Debug`) connected to COM8 @ 115200 baud. Run the Python monitor to view clean logs with 0xFF noise suppression:
```bash
python serial_monitor.py
```
**Interactive CLI Commands:**
- Press `t` or `T`: Toggle live CAN & TrakMate telemetry logging.
- Press `h` or `?`: Display CLI command help.
