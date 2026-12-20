# AMBA APB4-Compliant UART Controller — UVM 1.2 Verification

A complete, self-checking **UVM 1.2** verification environment for a full-duplex **AMBA APB4-UART Controller** with 8-deep TX/RX FWFT FIFOs, byte-strobe (`PSTRB`) masking, W1C sticky error flags, and `PSLVERR` decoding. Verified on **Siemens QuestaSim 2025.2** with **100% functional coverage** across all planned verification features.

---

## Verification Architecture

```text
                        uart_full_regression_test
                                   │
                                uart_env
          ┌────────────────────────┼────────────────────────┐
          ▼                        ▼                        ▼
     apb_agent              uart_scoreboard            uart_agent
  ┌──────────────┐     ┌───────────────────────┐    ┌──────────────┐
  │ uvm_sequencer│     │ • Golden Reg Model    │    │ uvm_sequencer│
  │ apb_driver   │     │ • TX & RX Ref Queues  │    │ uart_driver  │
  │ apb_monitor  │─ap─▶│ • W1C & PSLVERR Check │◀tx─│ uart_monitor │
  └──────┬───────┘     │ • 4 Functional CGs    │◀rx─│ (Dual Thread)│
         │             └───────────────────────┘    └──────┬───────┘
     apb_if (+4 SVA)                                  uart_if (+1 SVA)
         │                                                 │
         └──────────────▶  apb_uart (DUT)  ◀───────────────┘
