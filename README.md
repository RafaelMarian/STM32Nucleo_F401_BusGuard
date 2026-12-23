\# F401-BusGuard



Deterministic embedded firmware and host-side fault-injection harness built for the \*\*STM32F401RE (NUCLEO-F401RE)\*\* in \*\*C++\*\* and \*\*FreeRTOS\*\* with \*\*100% static memory allocation\*\* (zero runtime heap usage).



The project demonstrates fault-tolerant bus communication (`SPI2` + `I2C1`), lock-free ISR-to-task buffering, hysteresis-based backpressure control, cycle-accurate execution profiling (`DWT`), and post-mortem crash persistence across hardware resets via a custom `.noinit` SRAM linker section.



\---



\## Key Features



\* \*\*100% Static FreeRTOS Architecture:\*\* All tasks (`StaticTask\_t`), queues (`StaticQueue\_t`), and mutexes (`StaticSemaphore\_t`) are statically allocated at compile time (`configSUPPORT\_STATIC\_ALLOCATION = 1`), eliminating heap fragmentation and runtime allocation failures.

\* \*\*Lock-Free SPSC Ring Buffer:\*\* Single-Producer Single-Consumer circular buffer (`std::atomic` with `acquire`/`release` memory ordering) decoupling the `USART2` RX interrupt from `CliTask` without critical-section blocking.

\* \*\*Guarded Finite State Machine (`BusGuardFsm`):\*\* Explicit state transitions (`Boot`, `Idle`, `Streaming`, `Backpressure`, `BusRecovery`, `FaultSafe`) protected by a static mutex and timed via the Cortex-M4 hardware \*\*DWT cycle counter\*\* (`DWT->CYCCNT` at `84 MHz`).

\* \*\*Interrupt-Driven Bus Engine (`SPI2` \& `I2C1`):\*\*

&#x20; \* Non-blocking `SPI2` full-duplex transfers (`HAL\_SPI\_TransmitReceive\_IT`) validated bit-for-bit with \*\*CRC-16/CCITT\*\*.

&#x20; \* Non-blocking `I2C1` probing (`HAL\_I2C\_Master\_Transmit\_IT`) with automatic hardware peripheral recovery (`HAL\_I2C\_DeInit` / `HAL\_I2C\_Init`) on NACK/bus errors.

\* \*\*Dual-Mode UART Protocol \& Backpressure:\*\* Supports both human-readable CLI commands and a 9-byte binary frame protocol (`SOF 0xA5 0x5A` + CRC-16) with high/low watermark hysteresis (`80%` / `50%`) and `NACK QUEUE\_FULL` flow control.

\* \*\*Post-Mortem `.noinit` Crash Dump:\*\* Custom `HardFault\_Handler` assembly stub (inspecting `EXC\_RETURN` bit 2 to extract `MSP` or `PSP`) and `vApplicationStackOverflowHook` store CPU registers (`R0`–`R3`, `R12`, `LR`, `PC`, `PSR`, `CFSR`, `HFSR`) into an uninitialized SRAM section preserved across `NVIC\_SystemReset()`.



\---



\## System Architecture



```text

+-------------------+      UART (115200 8N1)       +--------------------------------------------+



|   Host PC Script  |  <------------------------>  |              STM32F401RE MCU               |

|  send\_replay.py   |   CLI Text / 9B Binary Frame |                                            |

|   + replay.csv    |                              |  USART2\_IRQHandler                         |

+-------------------+                              |         | (push\_from\_isr)                  |



&#x20;                                                  |         v                                  |

&#x20;                                                  |  \[SpscRingBuffer<256>] (Lock-Free)         |

&#x20;                                                  |         | (vTaskNotifyGiveFromISR)         |

&#x20;                                                  |         v                                  |

&#x20;                                                  |  \[CliTask] (Prio +3)                       |

&#x20;                                                  |    |-- Text Parser (help, status, ...)     |

&#x20;                                                  |    +-- Binary Parser + CRC16 -> \[Queue(8)] |

&#x20;                                                  |                                     |      |

&#x20;                                                  |         +---------------------------+      |

&#x20;                                                  |         v                                  |

&#x20;                                                  |  \[BusEngineTask] (Prio +2) <--> \[FSM+Mutex]|

&#x20;                                                  |    |-- SPI2 Loopback (\_IT + CRC16)         |

&#x20;                                                  |    +-- I2C1 Probe \& Bus Recovery (\_IT)     |

&#x20;                                                  |                                            |

&#x20;                                                  |  \[SupervisorTask] (Prio +1)                |

&#x20;                                                  |    +-- Stack High-Water Mark Monitor       |

&#x20;                                                  |                                            |

&#x20;                                                  |  \[.noinit SRAM] <-- HardFault / StackOvfl  |

&#x20;                                                  +--------------------------------------------+

```



\---



\## Hardware Setup (`NUCLEO-F401RE`)



| Peripheral | Signal | MCU Pin | Nucleo Header Location | Notes |

| :--- | :--- | :--- | :--- | :--- |

| \*\*USART2\*\* | TX / RX | `PA2` / `PA3` | Integrated ST-LINK VCP | `115200` baud, `8N1`, NVIC Priority `5` |

| \*\*SPI2\*\* | MOSI | `PB15` | `CN10` Pin 26 | Connect jumper wire to `PB14` for loopback |

| \*\*SPI2\*\* | MISO | `PB14` | `CN10` Pin 28 | Connect jumper wire to `PB15` for loopback |

| \*\*SPI2\*\* | SCK | `PB13` | `CN10` Pin 30 | Full-Duplex Master, 8-bit, NVIC Priority `5` |

| \*\*I2C1\*\* | SCL / SDA | `PB8` / `PB9` | `CN10` Pins 3 \& 5 (`D15`/`D14`) | Unconnected by default to test NACK recovery |

| \*\*SYS\*\* | Timebase | `TIM1` | Internal | Keeps `SysTick` dedicated to FreeRTOS |



\---



\## Project Structure



```text

F401-BusGuard/

├── Core/

│   ├── Inc/

│   │   ├── app\_main.hpp         # C-to-C++ bridge declaration (extern "C")

│   │   ├── bus\_engine.hpp       # SPI2/I2C1 driver interfaces, BusStats, CRC-16/CCITT

│   │   ├── bus\_guard\_fsm.hpp    # Deterministic Finite State Machine \& transition guards

│   │   ├── crash\_dump.hpp       # POD CrashDump layout \& magic signature (0xDEADBEEF)

│   │   ├── cycle\_counter.hpp    # ARM Cortex-M4 DWT->CYCCNT microsecond profiler

│   │   ├── replay\_proto.hpp     # Binary frame definitions, fault commands \& telemetry stats

│   │   └── ring\_buffer.hpp      # Lock-free atomic SPSC ring buffer template

│   └── Src/

│       ├── app\_main.cpp         # Static RTOS tasks, CLI/binary parser, backpressure logic

│       ├── bus\_engine.cpp       # SPI2/I2C1 interrupt callbacks \& recovery routines

│       ├── crash\_dump.cpp       # .noinit allocation, HardFault\_Handler\_C, stack hook

│       ├── main.c               # CubeMX hardware clock \& peripheral initialization

│       └── stm32f4xx\_it.c       # Naked/ASM HardFault stub (MSP/PSP extraction) \& IRQs

├── STM32F401RETX\_FLASH.ld       # Custom linker script defining .noinit (NOLOAD) in SRAM

├── replay.csv                   # Test stimulus dataset (normal, burst, CRC, I2C, fault)

└── send\_replay.py               # Host Python binary frame sender with backoff \& reporting

```



\---



\## Communication Protocols



\### 1. Interactive Text CLI (`115200` baud, CR/LF terminated)



\* `help` — List available commands.

\* `status` — Print FSM state, transition count, step latency (`µs`), SPI pass/fail counts, peak SPI duration, I2C error/recovery counts, and queue-full NACKs.

\* `mem` — Verify static pool status and confirm zero runtime heap usage.

\* `stream\_on` / `stream\_off` — Transition FSM between `Idle` and `Streaming`.

\* `bus\_err` — Manually trigger `BusError` transition into `BusRecovery`.

\* `i2c\_probe` — Queue an asynchronous I2C probe + bus recovery cycle.

\* `crash\_test` — Force an invalid write to `0x00000000` to test `.noinit` post-mortem capture.



\### 2. Binary Injection Frame (`9 Bytes`, Little-Endian)



| Offset | Field | Type | Description |

| :--- | :--- | :--- | :--- |

| `0..1` | `SOF` | `uint8\_t\[2]` | Start-of-Frame marker: `0xA5, 0x5A` |

| `2..3` | `seq` | `uint16\_t` | Sequence number from `replay.csv` |

| `4..5` | `sample\_i16` | `int16\_t` | Signed payload sample injected into SPI frame |

| `6` | `fault\_cmd` | `uint8\_t` | `0`: NONE, `1`: BAD\_CRC, `2`: SPI\_BURST, `3`: I2C\_PROBE, `4`: BACKPRESSURE, `5`: HARDFAULT |

| `7..8` | `crc16` | `uint16\_t` | CRC-16/CCITT (`poly 0x1021`, `init 0xFFFF`) computed over bytes `2..6` |



\*\*MCU Responses:\*\* `ACK <seq>` | `NACK <seq> CRC` | `NACK <seq> QUEUE\_FULL`



\---



\## Getting Started



\### 1. Build \& Flash Firmware



1\. Open the project in \*\*STM32CubeIDE\*\* (`>= 2.x`).

2\. Place a short jumper wire between \*\*`PB15`\*\* and \*\*`PB14`\*\* on connector `CN10` for `SPI2` loopback verification.

3\. Build (`Ctrl + B`) and flash (`Ctrl + F11`) onto the \*\*NUCLEO-F401RE\*\*.



\### 2. Run Host Replay Harness



1\. Install `pyserial`:



```bash

pip install pyserial

```



2\. Update the COM port in `send\_replay.py` if needed (default: `COM7`), close any open serial terminal, and run:



```bash

python send\_replay.py

```



\### Example Output



```text

MCU: OK -> state=Streaming elapsed\_us=1

TX seq=01 (NONE        ) -> ACK 1

TX seq=02 (SPI\_BURST   ) -> ACK 2

TX seq=03 (BAD\_CRC     ) -> NACK 3 CRC

TX seq=04 (I2C\_PROBE   ) -> ACK 4

...

TX seq=11 (SPI\_BURST   ) -> NACK 11 QUEUE\_FULL

TX seq=11 (SPI\_BURST   ) -> ACK 11

...

=== RAPORT FINAL REPLAY ===

ACK total       : 14

NACK CRC        : 1

NACK QUEUE\_FULL : 23

MCU status      : state=Backpressure tr=3 step\_us=1 spi\_ok=128 spi\_err=0 max\_spi\_us=42 i2c\_err=2 i2c\_rec=2 q\_full=23

```



\---



\## License



This project is open-source and available under the MIT License.



