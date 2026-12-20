// ============================================================
// testbench.sv — Milestone 3: Complete APB4-UART UVM Environment
//   APB4 Agent + UART Agent (TX & RX Monitors) + Multi-Port
//   Scoreboard + 4 Functional Covergroups + 5 UVM Tests
// ============================================================
import uvm_pkg::*;
`include "uvm_macros.svh"

// Declare 3 distinct analysis_imp types so 1 scoreboard can have 3 write() callbacks
`uvm_analysis_imp_decl(_apb)
`uvm_analysis_imp_decl(_tx)
`uvm_analysis_imp_decl(_rx)

// ============================================================
// 1. INTERFACES (with SVA Protocol Assertions)
// ============================================================
interface apb_if (input logic pclk);
  logic        presetn, psel, penable, pwrite;
  logic [7:0]  paddr;
  logic [31:0] pwdata, prdata;
  logic [3:0]  pstrb;
  logic        pready, pslverr;

  property p_penable_only_with_psel;
    @(posedge pclk) disable iff (!presetn) penable |-> psel;
  endproperty
  a_apb_penable_only_with_psel: assert property (p_penable_only_with_psel)
    else $error("[APB SVA] PENABLE asserted without PSEL!");

  property p_setup_to_access;
    @(posedge pclk) disable iff (!presetn) (psel && !penable) |=> (psel && penable);
  endproperty
  a_apb_setup_to_access: assert property (p_setup_to_access)
    else $error("[APB SVA] SETUP did not transition to ACCESS!");

  property p_stable_during_access;
    @(posedge pclk) disable iff (!presetn)
    (psel && penable && !pready) |=>
      ($stable(paddr) && $stable(pwrite) && $stable(pwdata) && $stable(pstrb));
  endproperty
  a_apb_stable_during_access: assert property (p_stable_during_access)
    else $error("[APB SVA] APB signals changed during wait state!");

  property p_no_x_ctrl;
    @(posedge pclk) disable iff (!presetn) !$isunknown({psel, penable, pready, pslverr});
  endproperty
  a_apb_no_x_ctrl: assert property (p_no_x_ctrl)
    else $error("[APB SVA] X/Z detected on APB control signals!");
endinterface

interface uart_if (input logic pclk, input logic presetn);
  logic tx;
  logic rx;

  property p_tx_idle_after_reset;
    @(posedge pclk) $rose(presetn) |-> (tx === 1'b1);
  endproperty
  a_uart_tx_idle_reset: assert property (p_tx_idle_after_reset)
    else $error("[UART SVA] TX line is not HIGH (idle) on reset release!");
endinterface


// ============================================================
// 2. CONFIGURATION & SEQUENCE ITEMS
// ============================================================
class uart_cfg extends uvm_object;
  `uvm_object_utils(uart_cfg)
  int unsigned baud_div   = 16;
  bit          parity_en  = 1'b0;
  bit          parity_odd = 1'b0;

  function new(string name = "uart_cfg"); super.new(name); endfunction
  function int unsigned eff_div(); return (baud_div < 4) ? 4 : baud_div; endfunction
endclass

class apb_seq_item extends uvm_sequence_item;
  `uvm_object_utils(apb_seq_item)
  rand bit        pwrite;
  rand bit [7:0]  paddr;
  rand bit [31:0] pwdata;
  rand bit [3:0]  pstrb;
  logic [31:0]    prdata;
  logic           pslverr;

  function new(string name = "apb_seq_item"); super.new(name); endfunction
  function string convert2string();
    return $sformatf("%s ADDR=0x%02h WDATA=0x%08h STRB=%04b | RDATA=0x%08h SLVERR=%0b",
                     (pwrite ? "WR" : "RD"), paddr, pwdata, pstrb, prdata, pslverr);
  endfunction
endclass

class uart_seq_item extends uvm_sequence_item;
  `uvm_object_utils(uart_seq_item)
  rand bit [7:0] data;
  rand bit       inject_parity_err;
  rand bit       inject_frame_err;
  bit            parity_err;
  bit            frame_err;

  function new(string name = "uart_seq_item"); super.new(name); endfunction
  function string convert2string();
    return $sformatf("DATA=0x%02h | par_err=%0b frm_err=%0b", data, parity_err, frame_err);
  endfunction
endclass


// ============================================================
// 3. APB4 AGENT
// ============================================================
class apb_driver extends uvm_driver #(apb_seq_item);
  `uvm_component_utils(apb_driver)
  virtual apb_if vif;

  function new(string name, uvm_component parent); super.new(name, parent); endfunction
  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    if (!uvm_config_db#(virtual apb_if)::get(this, "", "apb_vif", vif))
      `uvm_fatal("APB_DRV", "Failed to get apb_vif!")
  endfunction

  task run_phase(uvm_phase phase);
    wait (vif.presetn === 1'b1);
    forever begin
      seq_item_port.get_next_item(req);
      @(posedge vif.pclk);
      vif.psel <= 1'b1; vif.penable <= 1'b0;
      vif.pwrite <= req.pwrite; vif.paddr <= req.paddr;
      vif.pwdata <= req.pwdata; vif.pstrb <= req.pwrite ? req.pstrb : 4'b0000;

      @(posedge vif.pclk);
      vif.penable <= 1'b1;
      do @(posedge vif.pclk); while (!vif.pready);

      req.prdata = vif.prdata; req.pslverr = vif.pslverr;
      vif.psel <= 1'b0; vif.penable <= 1'b0;
      seq_item_port.item_done();
    end
  endtask
endclass

class apb_monitor extends uvm_monitor;
  `uvm_component_utils(apb_monitor)
  virtual apb_if                    vif;
  uvm_analysis_port #(apb_seq_item) ap;

  function new(string name, uvm_component parent); super.new(name, parent); endfunction
  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    ap = new("ap", this);
    if (!uvm_config_db#(virtual apb_if)::get(this, "", "apb_vif", vif))
      `uvm_fatal("APB_MON", "Failed to get apb_vif!")
  endfunction

  task run_phase(uvm_phase phase);
    apb_seq_item t;
    wait (vif.presetn === 1'b1);
    forever begin
      @(posedge vif.pclk);
      if (vif.presetn && vif.psel && vif.penable && vif.pready) begin
        t = apb_seq_item::type_id::create("t");
        t.pwrite = vif.pwrite; t.paddr = vif.paddr; t.pwdata = vif.pwdata;
        t.pstrb  = vif.pstrb;  t.prdata = vif.prdata; t.pslverr = vif.pslverr;
        `uvm_info("APB_MON", t.convert2string(), UVM_HIGH)
        ap.write(t);
      end
    end
  endtask
endclass

class apb_agent extends uvm_agent;
  `uvm_component_utils(apb_agent)
  uvm_sequencer #(apb_seq_item) seqr;
  apb_driver                    drv;
  apb_monitor                   mon;

  function new(string name, uvm_component parent); super.new(name, parent); endfunction
  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    seqr = uvm_sequencer#(apb_seq_item)::type_id::create("seqr", this);
    drv  = apb_driver::type_id::create("drv", this);
    mon  = apb_monitor::type_id::create("mon", this);
  endfunction
  function void connect_phase(uvm_phase phase);
    super.connect_phase(phase);
    drv.seq_item_port.connect(seqr.seq_item_export);
  endfunction
endclass


// ============================================================
// 4. UART AGENT (Driver + Dual-Thread TX/RX Monitor)
// ============================================================
class uart_driver extends uvm_driver #(uart_seq_item);
  `uvm_component_utils(uart_driver)
  virtual uart_if vif;
  uart_cfg        cfg;

  function new(string name, uvm_component parent); super.new(name, parent); endfunction
  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    if (!uvm_config_db#(virtual uart_if)::get(this, "", "uart_vif", vif))
      `uvm_fatal("UART_DRV", "Failed to get uart_vif!")
    if (!uvm_config_db#(uart_cfg)::get(this, "", "uart_cfg", cfg))
      `uvm_fatal("UART_DRV", "Failed to get uart_cfg!")
  endfunction

  task run_phase(uvm_phase phase);
    int unsigned div;
    bit          par_bit;
    vif.rx <= 1'b1;
    wait (vif.presetn === 1'b1);

    forever begin
      seq_item_port.get_next_item(req);
      div = cfg.eff_div();

      @(posedge vif.pclk);
      vif.rx <= 1'b0; // Start bit
      repeat (div) @(posedge vif.pclk);

      for (int i = 0; i < 8; i++) begin
        vif.rx <= req.data[i];
        repeat (div) @(posedge vif.pclk);
      end

      if (cfg.parity_en) begin
        par_bit = cfg.parity_odd ? ~(^req.data) : (^req.data);
        if (req.inject_parity_err) par_bit = ~par_bit;
        vif.rx <= par_bit;
        repeat (div) @(posedge vif.pclk);
      end

      vif.rx <= req.inject_frame_err ? 1'b0 : 1'b1; // Stop bit
      repeat (div) @(posedge vif.pclk);

      vif.rx <= 1'b1; // Idle + guard time for DUT's 2-FF sync
      repeat (6) @(posedge vif.pclk);

      seq_item_port.item_done();
    end
  endtask
endclass

class uart_monitor extends uvm_monitor;
  `uvm_component_utils(uart_monitor)
  virtual uart_if                    vif;
  uart_cfg                           cfg;
  uvm_analysis_port #(uart_seq_item) tx_ap; // Watches DUT's outgoing tx pin
  uvm_analysis_port #(uart_seq_item) rx_ap; // Watches DUT's incoming rx pin

  function new(string name, uvm_component parent); super.new(name, parent); endfunction
  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    tx_ap = new("tx_ap", this);
    rx_ap = new("rx_ap", this);
    if (!uvm_config_db#(virtual uart_if)::get(this, "", "uart_vif", vif))
      `uvm_fatal("UART_MON", "Failed to get uart_vif!")
    if (!uvm_config_db#(uart_cfg)::get(this, "", "uart_cfg", cfg))
      `uvm_fatal("UART_MON", "Failed to get uart_cfg!")
  endfunction

  // Launch TX watcher and RX watcher in parallel
  task run_phase(uvm_phase phase);
    wait (vif.presetn === 1'b1);
    fork
      monitor_tx();
      monitor_rx();
    join_none
  endtask

  task monitor_tx();
    uart_seq_item t;
    int unsigned  div;
    bit           rx_par, exp_par;
    logic         tx_prev = 1'b1;

    forever begin
      @(posedge vif.pclk);
      if (vif.presetn && tx_prev === 1'b1 && vif.tx === 1'b0) begin
        div = cfg.eff_div();
        t   = uart_seq_item::type_id::create("t");
        repeat (div / 2) @(posedge vif.pclk);
        if (vif.tx !== 1'b0) begin tx_prev = vif.tx; continue; end

        for (int i = 0; i < 8; i++) begin
          repeat (div) @(posedge vif.pclk);
          t.data[i] = vif.tx;
        end
        if (cfg.parity_en) begin
          repeat (div) @(posedge vif.pclk);
          rx_par       = vif.tx;
          exp_par      = cfg.parity_odd ? ~(^t.data) : (^t.data);
          t.parity_err = (rx_par !== exp_par);
        end
        repeat (div) @(posedge vif.pclk);
        t.frame_err = (vif.tx !== 1'b1);

        `uvm_info("UART_MON_TX", t.convert2string(), UVM_HIGH)
        tx_ap.write(t);
        if (vif.tx === 1'b0) wait (vif.tx === 1'b1);
        tx_prev = 1'b1;
      end else begin
        tx_prev = vif.tx;
      end
    end
  endtask

  task monitor_rx();
    uart_seq_item t;
    int unsigned  div;
    bit           rx_par, exp_par;
    logic         rx_prev = 1'b1;

    forever begin
      @(posedge vif.pclk);
      if (vif.presetn && rx_prev === 1'b1 && vif.rx === 1'b0) begin
        div = cfg.eff_div();
        t   = uart_seq_item::type_id::create("t");
        repeat (div / 2) @(posedge vif.pclk);
        if (vif.rx !== 1'b0) begin rx_prev = vif.rx; continue; end

        for (int i = 0; i < 8; i++) begin
          repeat (div) @(posedge vif.pclk);
          t.data[i] = vif.rx;
        end
        if (cfg.parity_en) begin
          repeat (div) @(posedge vif.pclk);
          rx_par       = vif.rx;
          exp_par      = cfg.parity_odd ? ~(^t.data) : (^t.data);
          t.parity_err = (rx_par !== exp_par);
        end
        repeat (div) @(posedge vif.pclk);
        t.frame_err = (vif.rx !== 1'b1);

        `uvm_info("UART_MON_RX", t.convert2string(), UVM_HIGH)
        rx_ap.write(t);
        if (vif.rx === 1'b0) wait (vif.rx === 1'b1);
        rx_prev = 1'b1;
      end else begin
        rx_prev = vif.rx;
      end
    end
  endtask
endclass

class uart_agent extends uvm_agent;
  `uvm_component_utils(uart_agent)
  uvm_sequencer #(uart_seq_item) seqr;
  uart_driver                    drv;
  uart_monitor                   mon;

  function new(string name, uvm_component parent); super.new(name, parent); endfunction
  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    seqr = uvm_sequencer#(uart_seq_item)::type_id::create("seqr", this);
    drv  = uart_driver::type_id::create("drv", this);
    mon  = uart_monitor::type_id::create("mon", this);
  endfunction
  function void connect_phase(uvm_phase phase);
    super.connect_phase(phase);
    drv.seq_item_port.connect(seqr.seq_item_export);
  endfunction
endclass


// ============================================================
// 5. MULTI-PORT SCOREBOARD + FUNCTIONAL COVERAGE
// ============================================================
class uart_scoreboard extends uvm_scoreboard;
  `uvm_component_utils(uart_scoreboard)

  uvm_analysis_imp_apb #(apb_seq_item,  uart_scoreboard) apb_imp;
  uvm_analysis_imp_tx  #(uart_seq_item, uart_scoreboard) tx_imp;
  uvm_analysis_imp_rx  #(uart_seq_item, uart_scoreboard) rx_imp;

  // Golden Reference State (mirrors DUT reset defaults)
  bit [3:0]  exp_ctrl        = 4'h0;
  bit [15:0] exp_baud        = 16'd16;
  bit        exp_err_parity  = 1'b0;
  bit        exp_err_frame   = 1'b0;
  bit        exp_err_overrun = 1'b0;

  bit [7:0]  tx_ref_q[$];
  bit [7:0]  rx_ref_q[$];

  int reg_checks = 0;
  int tx_checks  = 0;
  int rx_checks  = 0;

  // --- Functional Covergroups (from vPlan.md) ---
  covergroup apb_cg with function sample(apb_seq_item t);
    cp_addr: coverpoint t.paddr {
      bins ctrl    = {8'h00};
      bins baud    = {8'h04};
      bins tx_data = {8'h08};
      bins rx_data = {8'h0C};
      bins status  = {8'h10};
      bins invalid = {[8'h14:8'hFF]};
    }
    cp_dir:    coverpoint t.pwrite  { bins rd = {0}; bins wr = {1}; }
    cp_strb:   coverpoint t.pstrb   { bins none = {4'b0000}; bins byte0 = {4'b0001};
                                      bins byte1 = {4'b0010}; bins full = {4'b1111}; }
    cp_slverr: coverpoint t.pslverr { bins ok = {0}; bins err = {1}; }
  endgroup

  covergroup uart_cfg_cg with function sample(bit [3:0] ctrl, bit [15:0] baud);
    cp_parity: coverpoint {ctrl[2], ctrl[3]} {
      bins no_par   = {2'b00, 2'b01};
      bins even_par = {2'b10};
      bins odd_par  = {2'b11};
    }
    cp_baud: coverpoint baud {
      bins clamped = {[0:3]};
      bins normal  = {[4:32]};
    }
  endgroup

  covergroup uart_status_cg with function sample(logic [6:0] st);
    cp_tx_full:  coverpoint st[0] { bins hit = {1'b1}; }
    cp_tx_empty: coverpoint st[1] { bins hit = {1'b1}; }
    cp_rx_full:  coverpoint st[2] { bins hit = {1'b1}; }
    cp_rx_empty: coverpoint st[3] { bins hit = {1'b1}; }
    cp_par_err:  coverpoint st[4] { bins hit = {1'b1}; }
    cp_frm_err:  coverpoint st[5] { bins hit = {1'b1}; }
    cp_ovr_err:  coverpoint st[6] { bins hit = {1'b1}; }
  endgroup

  covergroup uart_data_cg with function sample(bit [7:0] d);
    cp_data: coverpoint d {
      bins zero   = {8'h00};
      bins ones   = {8'hFF};
      bins alt_55 = {8'h55};
      bins alt_aa = {8'hAA};
      bins others = {[8'h01:8'h54], [8'h56:8'hA9], [8'hAB:8'hFE]};
    }
  endgroup

  function new(string name, uvm_component parent);
    super.new(name, parent);
    apb_cg         = new();
    uart_cfg_cg    = new();
    uart_status_cg = new();
    uart_data_cg   = new();
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    apb_imp = new("apb_imp", this);
    tx_imp  = new("tx_imp",  this);
    rx_imp  = new("rx_imp",  this);
  endfunction

  // Callback 1: Every APB4 Read/Write
  function void write_apb(apb_seq_item t);
    bit          addr_valid;
    bit [7:0]    exp_byte;
    logic [31:0] exp_rdata;
    bit          exp_rx_full, exp_rx_empty, exp_tx_full, exp_tx_empty;

    apb_cg.sample(t);
    addr_valid = (t.paddr inside {8'h00, 8'h04, 8'h08, 8'h0C, 8'h10});

    // Check PSLVERR on every transfer
    if (t.pslverr !== !addr_valid)
      `uvm_error("SCB_APB", $sformatf("PSLVERR mismatch on 0x%02h! Exp=%0b Got=%0b",
                 t.paddr, !addr_valid, t.pslverr))
    else
      reg_checks++;

    if (!addr_valid) begin
      if (!t.pwrite && t.prdata !== 32'h0)
        `uvm_error("SCB_APB", $sformatf("Invalid RD returned non-zero: 0x%08h", t.prdata))
      return;
    end

    if (t.pwrite) begin
      case (t.paddr)
        8'h00: if (t.pstrb[0]) exp_ctrl = t.pwdata[3:0];
        8'h04: begin
          if (t.pstrb[0]) exp_baud[7:0]  = t.pwdata[7:0];
          if (t.pstrb[1]) exp_baud[15:8] = t.pwdata[15:8];
        end
        8'h08: if (t.pstrb[0]) begin
          // Drop write if TX_EN==0 and TX FIFO is already full (8 bytes)
          if (exp_ctrl[0] || tx_ref_q.size() < 8)
            tx_ref_q.push_back(t.pwdata[7:0]);
        end
        8'h10: if (t.pstrb[0]) begin // W1C selective clear
          if (t.pwdata[4]) exp_err_parity  = 1'b0;
          if (t.pwdata[5]) exp_err_frame   = 1'b0;
          if (t.pwdata[6]) exp_err_overrun = 1'b0;
        end
        default: ;
      endcase
    end else begin
      case (t.paddr)
        8'h00: begin
          exp_rdata = {28'h0, exp_ctrl};
          if (t.prdata !== exp_rdata)
            `uvm_error("SCB_APB", $sformatf("CTRL mismatch! Exp=0x%08h Got=0x%08h", exp_rdata, t.prdata))
          else reg_checks++;
        end
        8'h04: begin
          exp_rdata = {16'h0, exp_baud};
          if (t.prdata !== exp_rdata)
            `uvm_error("SCB_APB", $sformatf("BAUD mismatch! Exp=0x%08h Got=0x%08h", exp_rdata, t.prdata))
          else reg_checks++;
        end
        8'h08: begin
          if (t.prdata !== 32'h0)
            `uvm_error("SCB_APB", $sformatf("TX_DATA WO read returned 0x%08h", t.prdata))
          else reg_checks++;
        end
        8'h0C: begin
          exp_byte = (rx_ref_q.size() > 0) ? rx_ref_q.pop_front() : 8'h00;
          if (t.prdata !== {24'h0, exp_byte})
            `uvm_error("SCB_RX", $sformatf("RX_DATA mismatch! Exp=0x%02h Got=0x%08h", exp_byte, t.prdata))
          else rx_checks++;
        end
        8'h10: begin
          uart_status_cg.sample(t.prdata[6:0]);
          exp_rx_full  = (rx_ref_q.size() == 8);
          exp_rx_empty = (rx_ref_q.size() == 0);

          if (t.prdata[31:7] !== 25'h0)
            `uvm_error("SCB_ST", $sformatf("STATUS reserved bits non-zero: 0x%08h", t.prdata))
          if (t.prdata[6:4] !== {exp_err_overrun, exp_err_frame, exp_err_parity})
            `uvm_error("SCB_ST", $sformatf("STATUS errors mismatch! Exp=%03b Got=%03b",
                       {exp_err_overrun, exp_err_frame, exp_err_parity}, t.prdata[6:4]))
          if (t.prdata[3:2] !== {exp_rx_empty, exp_rx_full})
            `uvm_error("SCB_ST", $sformatf("STATUS RX flags mismatch! Exp=%02b Got=%02b",
                       {exp_rx_empty, exp_rx_full}, t.prdata[3:2]))
          if (!exp_ctrl[0] || tx_ref_q.size() == 0) begin
            exp_tx_full  = (tx_ref_q.size() == 8);
            exp_tx_empty = (tx_ref_q.size() == 0);
            if (t.prdata[1:0] !== {exp_tx_empty, exp_tx_full})
              `uvm_error("SCB_ST", $sformatf("STATUS TX flags mismatch! Exp=%02b Got=%02b",
                         {exp_tx_empty, exp_tx_full}, t.prdata[1:0]))
          end
          reg_checks++;
        end
      endcase
    end
  endfunction

  // Callback 2: Every Serial Frame Captured on DUT's TX pin
  function void write_tx(uart_seq_item t);
    bit [7:0] exp_byte;
    uart_cfg_cg.sample(exp_ctrl, exp_baud);
    uart_data_cg.sample(t.data);

    if (t.parity_err || t.frame_err)
      `uvm_error("SCB_TX", $sformatf("DUT transmitted corrupt frame: %s", t.convert2string()))

    if (tx_ref_q.size() == 0) begin
      `uvm_error("SCB_TX", $sformatf("Unexpected TX byte 0x%02h (queue empty)!", t.data))
      return;
    end
    exp_byte = tx_ref_q.pop_front();
    if (t.data !== exp_byte)
      `uvm_error("SCB_TX", $sformatf("TX byte mismatch! Exp=0x%02h Got=0x%02h", exp_byte, t.data))
    else
      tx_checks++;
  endfunction

  // Callback 3: Every Serial Frame Observed on DUT's RX pin
  function void write_rx(uart_seq_item t);
    if (!exp_ctrl[1]) return; // DUT ignores RX when RX_EN == 0
    uart_cfg_cg.sample(exp_ctrl, exp_baud);
    uart_data_cg.sample(t.data);

    if (t.parity_err) exp_err_parity = 1'b1;
    if (t.frame_err)  exp_err_frame  = 1'b1;

    if (rx_ref_q.size() < 8)
      rx_ref_q.push_back(t.data);
    else
      exp_err_overrun = 1'b1; // 9th byte overflows RX FIFO
  endfunction

  // End-of-Test Drain Check + Coverage Report
  function void report_phase(uvm_phase phase);
    real avg_cov;
    super.report_phase(phase);
    if (tx_ref_q.size() != 0)
      `uvm_error("SCB_END", $sformatf("Unverified TX bytes remaining: %0d", tx_ref_q.size()))
    if (rx_ref_q.size() != 0)
      `uvm_error("SCB_END", $sformatf("Unread RX bytes remaining: %0d", rx_ref_q.size()))

    avg_cov = (apb_cg.get_inst_coverage() + uart_cfg_cg.get_inst_coverage() +
               uart_status_cg.get_inst_coverage() + uart_data_cg.get_inst_coverage()) / 4.0;

    `uvm_info("SCB_RPT", $sformatf({
      "\n==================================================",
      "\n  APB4-UART UVM VERIFICATION SUMMARY",
      "\n  Register/Status Checks : %0d",
      "\n  TX Serial Bytes Passed : %0d",
      "\n  RX Serial Bytes Passed : %0d",
      "\n  ------------------------------------------------",
      "\n  APB Coverage           : %.2f%%",
      "\n  UART Config Coverage   : %.2f%%",
      "\n  UART Status Coverage   : %.2f%%",
      "\n  UART Data Coverage     : %.2f%%",
      "\n  OVERALL COVERAGE       : %.2f%%",
      "\n=================================================="},
      reg_checks, tx_checks, rx_checks,
      apb_cg.get_inst_coverage(), uart_cfg_cg.get_inst_coverage(),
      uart_status_cg.get_inst_coverage(), uart_data_cg.get_inst_coverage(), avg_cov), UVM_LOW)
  endfunction
endclass


// ============================================================
// 6. ENVIRONMENT (Wires 2 Agents -> 3 Scoreboard Ports)
// ============================================================
class uart_env extends uvm_env;
  `uvm_component_utils(uart_env)
  apb_agent       apb_agt;
  uart_agent      uart_agt;
  uart_scoreboard scb;

  function new(string name, uvm_component parent); super.new(name, parent); endfunction
  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    apb_agt  = apb_agent::type_id::create("apb_agt", this);
    uart_agt = uart_agent::type_id::create("uart_agt", this);
    scb      = uart_scoreboard::type_id::create("scb", this);
  endfunction
  function void connect_phase(uvm_phase phase);
    super.connect_phase(phase);
    apb_agt.mon.ap.connect(scb.apb_imp);
    uart_agt.mon.tx_ap.connect(scb.tx_imp);
    uart_agt.mon.rx_ap.connect(scb.rx_imp);
  endfunction
endclass


// ============================================================
// 7. REUSABLE PRIMITIVE SEQUENCES
// ============================================================
class apb_single_seq extends uvm_sequence #(apb_seq_item);
  `uvm_object_utils(apb_single_seq)
  bit pwrite; bit [7:0] paddr; bit [31:0] pwdata; bit [3:0] pstrb;
  logic [31:0] prdata; logic pslverr;

  function new(string name = "apb_single_seq"); super.new(name); endfunction
  virtual task body();
    req = apb_seq_item::type_id::create("req");
    start_item(req);
    req.pwrite = pwrite; req.paddr = paddr; req.pwdata = pwdata; req.pstrb = pstrb;
    finish_item(req);
    prdata = req.prdata; pslverr = req.pslverr;
  endtask
endclass

class uart_single_seq extends uvm_sequence #(uart_seq_item);
  `uvm_object_utils(uart_single_seq)
  bit [7:0] data; bit inj_par; bit inj_frm;

  function new(string name = "uart_single_seq"); super.new(name); endfunction
  virtual task body();
    req = uart_seq_item::type_id::create("req");
    start_item(req);
    req.data = data; req.inject_parity_err = inj_par; req.inject_frame_err = inj_frm;
    finish_item(req);
  endtask
endclass


// ============================================================
// 8. BASE TEST + ALL 4 vPlan TESTS + FULL REGRESSION TEST
// ============================================================
class uart_base_test extends uvm_test;
  `uvm_component_utils(uart_base_test)
  uart_env env;
  uart_cfg cfg;

  function new(string name, uvm_component parent); super.new(name, parent); endfunction
  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    cfg = uart_cfg::type_id::create("cfg");
    uvm_config_db#(uart_cfg)::set(this, "*", "uart_cfg", cfg);
    env = uart_env::type_id::create("env", this);
  endfunction

  // Clean helper tasks used by all child tests
  task apb_wr(bit [7:0] addr, bit [31:0] wdata, bit [3:0] strb = 4'b1111);
    apb_single_seq s = apb_single_seq::type_id::create("s");
    s.pwrite = 1; s.paddr = addr; s.pwdata = wdata; s.pstrb = strb;
    s.start(env.apb_agt.seqr);
  endtask

  task apb_rd(bit [7:0] addr);
    apb_single_seq s = apb_single_seq::type_id::create("s");
    s.pwrite = 0; s.paddr = addr; s.pwdata = 0; s.pstrb = 4'b0000;
    s.start(env.apb_agt.seqr);
  endtask

  task uart_send_rx(bit [7:0] data, bit inj_par = 0, bit inj_frm = 0);
    uart_single_seq s = uart_single_seq::type_id::create("s");
    s.data = data; s.inj_par = inj_par; s.inj_frm = inj_frm;
    s.start(env.uart_agt.seqr);
  endtask

  task config_uart(int unsigned div, bit par_en, bit par_odd, bit tx_en = 1, bit rx_en = 1);
    cfg.baud_div   = div;
    cfg.parity_en  = par_en;
    cfg.parity_odd = par_odd;
    apb_wr(8'h04, {16'h0, div[15:0]}, 4'b0011);
    apb_wr(8'h00, {28'h0, par_odd, par_en, rx_en, tx_en}, 4'b0001);
  endtask

  // Scenario 1 (F1, F2, F3): Reset, PSTRB masking, PSLVERR
  task run_reg_scenario();
    `uvm_info("TEST", "=== Running Scenario 1: Registers, PSTRB & PSLVERR (F1-F3) ===", UVM_LOW)
    apb_rd(8'h00); apb_rd(8'h04); apb_rd(8'h08); apb_rd(8'h10); // F1 reset reads
    apb_wr(8'h00, 32'hFFFF_FF0C, 4'b1111); apb_rd(8'h00);       // F2a reserved mask
    apb_wr(8'h04, 32'h0000_1234, 4'b0001); apb_rd(8'h04);       // F2b PSTRB byte 0
    apb_wr(8'h04, 32'h0000_5678, 4'b0010); apb_rd(8'h04);       // F2b PSTRB byte 1
    apb_rd(8'h18); apb_wr(8'h20, 32'hCAFE_BABE, 4'b1111);       // F3 invalid PSLVERR
  endtask

  // Scenario 2 (F4, F5, F6): Full-Duplex TX/RX across None/Even/Odd Parity
  task run_tx_rx_scenario();
    bit [7:0] rand_b;
    `uvm_info("TEST", "=== Running Scenario 2: Full-Duplex TX/RX All Parity Modes (F4-F6) ===", UVM_LOW)
    for (int mode = 0; mode < 3; mode++) begin
      case (mode)
        0: config_uart(8,  0, 0); // No parity, div=8
        1: config_uart(12, 1, 0); // Even parity, div=12
        2: config_uart(16, 1, 1); // Odd parity, div=16
      endcase
      // Simultaneous TX (via APB) and RX (via UART) = True Full-Duplex
      fork
        begin
          repeat (5) begin
            rand_b = $urandom_range(1, 254);
            apb_wr(8'h08, {24'h0, rand_b}, 4'b0001);
          end
        end
        begin
          repeat (5) begin
            rand_b = $urandom_range(1, 254);
            uart_send_rx(rand_b);
          end
        end
      join
      wait (env.scb.tx_ref_q.size() == 0);
      #400;
      repeat (5) apb_rd(8'h0C); // Drain & verify all 5 RX bytes
      apb_rd(8'h10);
    end
  endtask

  // Scenario 3 (F8, F9): Parity Error, Framing Error, RX Overrun & Selective W1C
  task run_error_w1c_scenario();
    `uvm_info("TEST", "=== Running Scenario 3: Errors, Overrun & W1C Clearing (F8-F9) ===", UVM_LOW)
    config_uart(8, 1, 0); // Even parity, div=8

    uart_send_rx(8'hA1, 1, 0); // Inject Parity Error
    apb_rd(8'h10);             // Verify PARITY_ERR = 1

    uart_send_rx(8'hB2, 0, 1); // Inject Framing Error
    apb_rd(8'h10);             // Verify BOTH PARITY_ERR & FRAME_ERR = 1 (sticky)

    apb_wr(8'h10, 32'h0000_0010, 4'b0001); // Selective W1C: clear ONLY PARITY_ERR
    apb_rd(8'h10);                         // Verify PARITY_ERR=0, FRAME_ERR still 1
    apb_rd(8'h0C); apb_rd(8'h0C);          // Drain those 2 bytes

    // F9: Inject 9 frames without reading -> hits RX_FULL + OVERRUN_ERR
    for (int i = 0; i < 9; i++) uart_send_rx(8'hE0 + i[7:0]);
    apb_rd(8'h10);                         // Verify RX_FULL=1, FRAME_ERR=1, OVERRUN_ERR=1

    apb_wr(8'h10, 32'h0000_0060, 4'b0001); // W1C clear FRAME_ERR & OVERRUN_ERR
    apb_rd(8'h10);                         // Verify all error flags = 0
    repeat (8) apb_rd(8'h0C);              // Drain & verify first 8 bytes intact
    apb_rd(8'h10);                         // Verify RX_EMPTY = 1
  endtask

  // Scenario 4 (F7, F10): BAUD_DIV=0 Clamp + TX FIFO Full/Overflow Stress
  task run_fifo_stress_scenario();
    bit [7:0] edges[4] = '{8'h00, 8'hFF, 8'h55, 8'hAA};
    `uvm_info("TEST", "=== Running Scenario 4: BAUD_DIV=0 Clamp & TX_FULL Stress (F7, F10) ===", UVM_LOW)

    // F10: BAUD_DIV=0 clamped to 4 + Edge data bytes (0x00, 0xFF, 0x55, 0xAA)
    config_uart(0, 0, 0);
    fork
      foreach (edges[i]) apb_wr(8'h08, {24'h0, edges[i]}, 4'b0001);
      foreach (edges[i]) uart_send_rx(edges[i]);
    join
    wait (env.scb.tx_ref_q.size() == 0);
    #200;
    repeat (4) apb_rd(8'h0C);

    // F7: Pause TX_EN, fill TX FIFO with 8+1 bytes -> verify TX_FULL & overflow drop
    config_uart(8, 0, 0, 0, 1); // TX_EN = 0
    for (int i = 0; i < 9; i++) apb_wr(8'h08, 32'h11 + i, 4'b0001);
    apb_rd(8'h10);              // Verify TX_FULL = 1

    config_uart(8, 0, 0, 1, 1); // Re-enable TX_EN -> drain all 8 bytes
    wait (env.scb.tx_ref_q.size() == 0);
    #400;
    apb_rd(8'h10);              // Verify TX_EMPTY = 1
  endtask
endclass

// Individual Tests (selectable via +UVM_TESTNAME=<name>)
class uart_reg_test extends uart_base_test;
  `uvm_component_utils(uart_reg_test)
  function new(string name, uvm_component parent); super.new(name, parent); endfunction
  task run_phase(uvm_phase phase);
    phase.raise_objection(this); run_reg_scenario(); #50; phase.drop_objection(this);
  endtask
endclass

class uart_tx_rx_test extends uart_base_test;
  `uvm_component_utils(uart_tx_rx_test)
  function new(string name, uvm_component parent); super.new(name, parent); endfunction
  task run_phase(uvm_phase phase);
    phase.raise_objection(this); run_tx_rx_scenario(); #50; phase.drop_objection(this);
  endtask
endclass

class uart_error_w1c_test extends uart_base_test;
  `uvm_component_utils(uart_error_w1c_test)
  function new(string name, uvm_component parent); super.new(name, parent); endfunction
  task run_phase(uvm_phase phase);
    phase.raise_objection(this); run_error_w1c_scenario(); #50; phase.drop_objection(this);
  endtask
endclass

class uart_fifo_stress_test extends uart_base_test;
  `uvm_component_utils(uart_fifo_stress_test)
  function new(string name, uvm_component parent); super.new(name, parent); endfunction
  task run_phase(uvm_phase phase);
    phase.raise_objection(this); run_fifo_stress_scenario(); #50; phase.drop_objection(this);
  endtask
endclass

// Full Regression Test (runs all 4 scenarios -> targets 100% coverage)
class uart_full_regression_test extends uart_base_test;
  `uvm_component_utils(uart_full_regression_test)
  function new(string name, uvm_component parent); super.new(name, parent); endfunction
  task run_phase(uvm_phase phase);
    phase.raise_objection(this);
    run_reg_scenario();
    run_tx_rx_scenario();
    run_error_w1c_scenario();
    run_fifo_stress_scenario();
    #50;
    phase.drop_objection(this);
  endtask
endclass


// ============================================================
// 9. TOP-LEVEL TESTBENCH MODULE
// ============================================================
module tb;
  logic pclk = 0;
  always #5 pclk = ~pclk;

  apb_if  apb (pclk);
  uart_if uif (pclk, apb.presetn);

  apb_uart dut (
    .pclk    (apb.pclk),   .presetn (apb.presetn),
    .psel    (apb.psel),   .penable (apb.penable),
    .pwrite  (apb.pwrite), .paddr   (apb.paddr),
    .pwdata  (apb.pwdata), .pstrb   (apb.pstrb),
    .prdata  (apb.prdata), .pready  (apb.pready),
    .pslverr (apb.pslverr),
    .tx      (uif.tx),     .rx      (uif.rx)
  );

  initial begin
    apb.presetn = 0;
    apb.psel = 0; apb.penable = 0; apb.pwrite = 0;
    apb.paddr = 0; apb.pwdata = 0; apb.pstrb = 0;
    uif.rx = 1'b1;
    repeat (3) @(posedge pclk);
    apb.presetn = 1;
  end

  initial begin
    uvm_config_db#(virtual apb_if)::set(null, "*", "apb_vif", apb);
    uvm_config_db#(virtual uart_if)::set(null, "*", "uart_vif", uif);
    // Default runs full regression; override anytime with +UVM_TESTNAME=<test>
    run_test("uart_full_regression_test");
  end
endmodule
