# Energy-Aware Adaptive TDMA over RS-485 Using STM32 Microcontrollers

An industrial-grade, deterministic medium-access control (MAC) protocol implemented on a multi-drop **RS-485** bus using **STM32F103 ("Blue Pill")** microcontrollers and **MAX485** half-duplex transceivers. Unlike static TDMA schemes that drain weak battery- or energy-harvesting nodes at the same rate as healthy ones, the master dynamically allocates bus time slots in proportion to each slave's reported 12-bit energy level while guaranteeing a minimum 1-slot share to prevent starvation.

> **Key Result:** For node energy levels of **90%, 60%, and 30%**, the scheduler allocates **6, 4, and 2 slots** (vs. 4, 4, 4 in fixed TDMA)—**halving the transmissions of the weakest node** while maintaining a protocol overhead of **0.38%** (< 0.4% of the 3.6 s frame).

---

## Repository Structure

* **mmit_project_master_node/** — Master STM32CubeIDE project (TDMA scheduler, polling, UART IDLE RX)
* **mmit_project_slave_1/** — Slave 1 STM32CubeIDE project (Address 0x01)
* **mmit_project_slave_02/** — Slave 2 STM32CubeIDE project (Address 0x02)
* **mmit_project_slave_3/** — Slave 3 STM32CubeIDE project (Address 0x03)
* **docs/** — Hardware prototype photo and architecture diagrams
* **paper/** — IEEE conference paper PDF

---

## System Architecture

* **Topology:** 1 Master + 3 Slaves connected in parallel across a single twisted-pair RS-485 differential bus (A/B), terminated with **120 Ohm** resistors at both ends.
* **Microcontrollers:** 4x **STM32F103C8T6** (ARM Cortex-M3, 8 MHz HSI, 3.3 V logic) programmed via ST-LINK/V2 (SWD).
* **Transceivers:** 4x **MAX485** half-duplex RS-485 modules (5 V supply) with DE and RE tied together and driven explicitly by the MCU's TX_EN GPIO.
* **Visual Telemetry:** Per-slave external LEDs on the master (PB12–PB14) flash on valid replies—visually demonstrating adaptive slot weighting in real time—alongside a 1 Hz heartbeat LED (PC13).

### Master Pinout (STM32F103C8T6)

| Pin | Connected To | Function |
| :--- | :--- | :--- |
| PA9 (USART1_TX) | MAX485 DI | Transmit serial data to RS-485 bus |
| PA10 (USART1_RX) | MAX485 RO | Receive serial data from RS-485 bus |
| TX_EN (GPIOA) | MAX485 DE + RE | Half-duplex bus direction (1 = TX, 0 = RX) |
| PB12 - PB14 | LEDs 1-3 (via 330 Ohm) | Active-high per-slave reply indicators |
| PC13 | On-board LED | Active-low master heartbeat |

---

## Protocol and Frame Structure

* **UART Framing:** 115200 baud, 8N1 (86.8 us per byte).
* **Frame Timing:** **12 slots x 300 ms = 3.6 s** per frame, preceded by a ~13.9 ms energy poll and schedule broadcast phase.
* **Packet Integrity:** Every frame begins with 0xAA, includes a target node ID (0xFF for broadcast), and terminates with a 1-byte **XOR checksum**.

| Packet Type | Length | Byte Structure | Direction |
| :--- | :--- | :--- | :--- |
| **Energy Request** | 4 B | 0xAA / ID / 0x01 / XOR | Master -> Slave |
| **Energy Reply** | 5 B | 0xAA / ID / E_MSB / E_LSB / XOR | Slave -> Master |
| **Schedule Broadcast** | 7 B | 0xAA / 0xFF / 0x02 / S1 / S2 / S3 / XOR | Master -> All |
| **Slot Grant** | 5 B | 0xAA / ID / 0x03 / SLOT_NO / XOR | Master -> Slave |
| **Data Reply** | 6 B | 0xAA / ID / 0x03 / D_MSB / D_LSB / XOR | Slave -> Master |

---

## Experimental Results and Timing Analysis

![Prototype Hardware](docs/breadboard_prototype.jpg)

| Scenario | Node Energy (N1 / N2 / N3) | Adaptive Slots | Fixed Slots | Interleaved Slot Order |
| :--- | :--- | :--- | :--- | :--- |
| **A** | 90% / 60% / 30% | **6 : 4 : 2** | 4 : 4 : 4 | 1 2 3 1 2 3 1 2 1 2 1 1 |
| **B** | 100% / 100% / 100% | **4 : 4 : 4** | 4 : 4 : 4 | 1 2 3 1 2 3 1 2 3 1 2 3 |
| **C** | 20% / 80% / 50% | **2 : 6 : 4** | 4 : 4 : 4 | 1 2 3 1 2 3 2 3 2 3 2 2 |
| **D** | 10% / 10% / 80% | **2 : 2 : 8** | 4 : 4 : 4 | 1 2 3 1 2 3 3 3 3 3 3 3 |
| **E** | 70% / 40% / Offline | **7 : 5 : 0** | 6 : 6 : 0 | 1 2 1 2 1 2 1 2 1 2 1 1 |

* **Slot Grant (5 B) + Data Reply (6 B):** 0.955 ms (0.32% of 300 ms slot)
* **Total Protocol Overhead per 3.6 s Frame:** ~13.9 ms (**0.38%**, scales to 1.09% at 12 nodes)

