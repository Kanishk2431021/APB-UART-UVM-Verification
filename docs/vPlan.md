# Verification Plan — AMBA APB4-Compliant UART Controller

## 1. Testbench Architecture
A two-agent UVM 1.2 verification environment verifying full-duplex serial communication and APB4 register access:
* **APB4 Agent (Active):** Drives AMBA APB4 read/write transfers with `PSTRB` and monitors `PRDATA`/`PSLVERR`.
* **UART Agent (Active):** Drives serial frames on `rx` (including intentional parity/framing error injection) and samples outgoing serial frames on `tx`.
* **Scoreboard:** Maintains a golden register model, TX/RX reference queues, and verifies end-to-end byte integrity, W1C status behavior, and `PSLVERR`.
* **SVA Protocol Monitors:** Bound directly inside `apb_if` and `uart_if`.

---

## 2. Feature Verification Matrix

| ID | Feature | Test Scenario | Checking Mechanism |
| :--- | :--- | :--- | :--- |
| **F1** | Reset Defaults | Read all 5 registers right after `PRESETn` release; verify `tx == 1` | Scoreboard + SVA |
| **F2** | Register R/W & `PSTRB` | Randomized writes/reads to `CTRL` and `BAUD_DIV` with partial/full `PSTRB` | Scoreboard |
| **F3** | Invalid Address (`PSLVERR`) | Access unmapped offsets (`0x14`, `0x18`, `0xFF`) | Scoreboard + SVA |
| **F4** | TX Path (No / Even / Odd Parity) | Write bytes to `TX_DATA`; UART Monitor decodes `tx` pin | Scoreboard (TX Queue) |
| **F5** | RX Path (No / Even / Odd Parity) | UART Driver injects frames on `rx`; APB reads `RX_DATA` | Scoreboard (RX Queue) |
| **F6** | Full-Duplex Traffic | Simultaneous APB TX writes + UART RX frame injection | Scoreboard |
| **F7** | TX & RX FIFO Boundaries | Push >8 bytes to hit `TX_FULL`/`RX_FULL` and drain to `EMPTY` | Scoreboard + SVA |
| **F8** | Parity & Framing Error + W1C | Inject bad parity bit and `0` stop bit; verify sticky flags & selective W1C clear | Scoreboard |
| **F9** | RX Overrun Error + W1C | Send 9th byte on `rx` while RX FIFO is full; verify `OVERRUN_ERR` | Scoreboard |
| **F10** | Baud Divider Clamp | Write `BAUD_DIV = 0` and verify controller clamps safely to min `4` | Scoreboard |

---

## 3. SVA Protocol Assertions Plan

| Assertion | Interface | Rule Checked |
| :--- | :--- | :--- |
| `a_apb_penable_only_with_psel` | `apb_if` | `PENABLE` must never be `1` when `PSEL == 0` |
| `a_apb_setup_to_access` | `apb_if` | SETUP phase (`PSEL && !PENABLE`) must transition to ACCESS (`PSEL && PENABLE`) next cycle |
| `a_apb_stable_during_access` | `apb_if` | `PADDR`, `PWRITE`, `PWDATA`, `PSTRB` stay `$stable` while `PSEL && PENABLE && !PREADY` |
| `a_apb_no_x_ctrl` | `apb_if` | `PSEL`, `PENABLE`, `PREADY`, `PSLVERR` never `X`/`Z` after reset |
| `a_uart_tx_idle_reset` | `uart_if` | `tx` must be `1` immediately upon reset |

---

## 4. Functional Coverage Plan (Target: 100% Reachable Bins)
* **APB Covergroup:** All 5 valid register offsets + invalid offset bin; `PWRITE` (R/W); `PSTRB` (`0000`, `1111`, partial); `PSLVERR` (`0`, `1`); cross `addr × dir`.
* **UART Covergroup:** `PARITY_EN` (`0`, `1`) × `PARITY_ODD` (`0`, `1`); `BAUD_DIV` (`clamp <4`, `normal 8–32`); `STATUS` flags (`TX_FULL`, `RX_FULL`, `PARITY_ERR`, `FRAME_ERR`, `OVERRUN_ERR`); TX/RX data edge bytes (`0x00`, `0xFF`, `0x55`, `0xAA`, random).

---

## 5. Planned UVM Test Suite
1. `uart_reg_test` — Reset values, `CTRL`/`BAUD_DIV` R/W with `PSTRB`, `PSLVERR` checks.
2. `uart_tx_rx_test` — Full-duplex randomized bytes across No Parity, Even Parity, and Odd Parity.
3. `uart_error_w1c_test` — Injects parity error, framing error, and RX overrun; verifies sticky bits and selective W1C clearing.
4. `uart_fifo_stress_test` — Back-to-back bursts hitting `TX_FULL`, `RX_FULL`, and `BAUD_DIV = 0` clamp.
