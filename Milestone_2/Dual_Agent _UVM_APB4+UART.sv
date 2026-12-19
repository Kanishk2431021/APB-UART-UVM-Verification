// ============================================================
// testbench.sv — Milestone 2: Dual-Agent UVM Env (APB4 + UART)
// ============================================================
import uvm_pkg::*;
`include "uvm_macros.svh"

// ============================================================
// SECTIONS 1-5: APB4 Agent (Reused Directly from Milestone 1)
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
      vif.psel    <= 1'b1;
      vif.penable <= 1'b0;
      vif.pwrite  <= req.pwrite;
      vif.paddr   <= req.paddr;
      vif.pwdata  <= req.pwdata;
      vif.pstrb   <= req.pwrite ? req.pstrb : 4'b0000;

      @(posedge vif.pclk);
      vif.penable <= 1'b1;
      do @(posedge vif.pclk);
      while (!vif.pready);

      req.prdata  = vif.prdata;
      req.pslverr = vif.pslverr;
      vif.psel    <= 1'b0;
      vif.penable <= 1'b0;
      seq_item_port.item_done();
    end
  endtask
endclass

class apb_monitor extends uvm_monitor;
  `uvm_component_utils(apb_monitor)
  virtual apb_if                   vif;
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
        `uvm_info("APB_MON", t.convert2string(), UVM_LOW)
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
// SECTIONS 6-12: NEW IN MILESTONE 2 (UART Agent + Dual Env)
// ============================================================

// 6. UART Interface (with TX Reset SVA from vPlan)
interface uart_if (input logic pclk, input logic presetn);
  logic tx; // Driven by DUT -> watched by uart_monitor
  logic rx; // Driven by uart_driver -> read by DUT

  property p_tx_idle_after_reset;
    @(posedge pclk) $rose(presetn) |-> (tx === 1'b1);
  endproperty
  a_uart_tx_idle_reset: assert property (p_tx_idle_after_reset)
    else $error("[UART SVA] TX line is not HIGH (idle) on reset release!");
endinterface


// 7. Shared UART Configuration Object
class uart_cfg extends uvm_object;
  `uvm_object_utils(uart_cfg)

  int unsigned baud_div   = 16;
  bit          parity_en  = 1'b0;
  bit          parity_odd = 1'b0;

  function new(string name = "uart_cfg"); super.new(name); endfunction

  // Matches DUT's minimum baud divider clamp of 4
  function int unsigned eff_div();
    return (baud_div < 4) ? 4 : baud_div;
  endfunction
endclass


// 8. UART Sequence Item (One Serial Frame)
class uart_seq_item extends uvm_sequence_item;
  `uvm_object_utils(uart_seq_item)

  rand bit [7:0] data;
  rand bit       inject_parity_err; // For driver: sabotage parity bit?
  rand bit       inject_frame_err;  // For driver: force stop bit = 0?

  // Populated by monitor when observing DUT's TX pin
  bit parity_err;
  bit frame_err;

  function new(string name = "uart_seq_item"); super.new(name); endfunction

  function string convert2string();
    return $sformatf("DATA=0x%02h | par_err=%0b frm_err=%0b (inj_p=%0b inj_f=%0b)",
                     data, parity_err, frame_err, inject_parity_err, inject_frame_err);
  endfunction
endclass


// 9. UART Driver (Drives serial frames into DUT's rx pin)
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

    vif.rx <= 1'b1; // Idle line is always HIGH
    wait (vif.presetn === 1'b1);

    forever begin
      seq_item_port.get_next_item(req);
      div = cfg.eff_div();
      `uvm_info("UART_DRV", $sformatf("Driving RX: %s", req.convert2string()), UVM_LOW)

      // 1. Start bit (LOW for 'div' clocks)
      @(posedge vif.pclk);
      vif.rx <= 1'b0;
      repeat (div) @(posedge vif.pclk);

      // 2. 8 Data bits (LSB first)
      for (int i = 0; i < 8; i++) begin
        vif.rx <= req.data[i];
        repeat (div) @(posedge vif.pclk);
      end

      // 3. Optional Parity bit
      if (cfg.parity_en) begin
        par_bit = cfg.parity_odd ? ~(^req.data) : (^req.data);
        if (req.inject_parity_err) par_bit = ~par_bit;
        vif.rx <= par_bit;
        repeat (div) @(posedge vif.pclk);
      end

      // 4. Stop bit (HIGH, unless injecting framing error)
      vif.rx <= req.inject_frame_err ? 1'b0 : 1'b1;
      repeat (div) @(posedge vif.pclk);

      // 5. Return to Idle HIGH + 4-clock guard so DUT's 2-FF sync finishes
      vif.rx <= 1'b1;
      repeat (4) @(posedge vif.pclk);

      seq_item_port.item_done();
    end
  endtask
endclass


// 10. UART Monitor (Listens to DUT's tx pin and decodes bytes)
class uart_monitor extends uvm_monitor;
  `uvm_component_utils(uart_monitor)

  virtual uart_if                    vif;
  uart_cfg                           cfg;
  uvm_analysis_port #(uart_seq_item) ap;

  function new(string name, uvm_component parent); super.new(name, parent); endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    ap = new("ap", this);
    if (!uvm_config_db#(virtual uart_if)::get(this, "", "uart_vif", vif))
      `uvm_fatal("UART_MON", "Failed to get uart_vif!")
    if (!uvm_config_db#(uart_cfg)::get(this, "", "uart_cfg", cfg))
      `uvm_fatal("UART_MON", "Failed to get uart_cfg!")
  endfunction

  task run_phase(uvm_phase phase);
    uart_seq_item t;
    int unsigned  div;
    bit           rx_par, exp_par;

    wait (vif.presetn === 1'b1);

    forever begin
      @(posedge vif.pclk);
      // Detect Start bit (TX drops to 0)
      if (vif.presetn && vif.tx === 1'b0) begin
        div = cfg.eff_div();
        t   = uart_seq_item::type_id::create("t");

        // Jump to CENTER of Start bit (div / 2)
        repeat (div / 2) @(posedge vif.pclk);
        if (vif.tx !== 1'b0) continue; // Ignore noise glitch

        // Sample 8 Data bits at the center of each bit window
        for (int i = 0; i < 8; i++) begin
          repeat (div) @(posedge vif.pclk);
          t.data[i] = vif.tx;
        end

        // Sample & check optional Parity bit
        if (cfg.parity_en) begin
          repeat (div) @(posedge vif.pclk);
          rx_par       = vif.tx;
          exp_par      = cfg.parity_odd ? ~(^t.data) : (^t.data);
          t.parity_err = (rx_par !== exp_par);
        end

        // Sample & check Stop bit
        repeat (div) @(posedge vif.pclk);
        t.frame_err = (vif.tx !== 1'b1);

        `uvm_info("UART_MON", $sformatf("Captured TX: %s", t.convert2string()), UVM_LOW)
        ap.write(t);
      end
    end
  endtask
endclass


// 11. UART Agent & Dual-Agent Environment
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

class uart_env extends uvm_env;
  `uvm_component_utils(uart_env)
  apb_agent  apb_agt;
  uart_agent uart_agt;

  function new(string name, uvm_component parent); super.new(name, parent); endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    apb_agt  = apb_agent::type_id::create("apb_agt", this);
    uart_agt = uart_agent::type_id::create("uart_agt", this);
  endfunction
endclass


// 12. Sequences & TX/RX Smoke Test
class apb_base_seq extends uvm_sequence #(apb_seq_item);
  `uvm_object_utils(apb_base_seq)
  function new(string name = "apb_base_seq"); super.new(name); endfunction

  task do_apb(bit wr, bit [7:0] addr, bit [31:0] wdata, bit [3:0] strb,
              output logic [31:0] rdata, output logic slverr);
    req = apb_seq_item::type_id::create("req");
    start_item(req);
    req.pwrite = wr; req.paddr = addr; req.pwdata = wdata; req.pstrb = strb;
    finish_item(req);
    rdata = req.prdata; slverr = req.pslverr;
  endtask
endclass

// APB Sequence A: Configure UART (Even Parity, Div=16) & send 2 TX bytes
class apb_tx_smoke_seq extends apb_base_seq;
  `uvm_object_utils(apb_tx_smoke_seq)
  function new(string name = "apb_tx_smoke_seq"); super.new(name); endfunction

  virtual task body();
    logic [31:0] rdata; logic slverr;
    do_apb(1, 8'h04, 32'd16,          4'b0011, rdata, slverr); // BAUD_DIV = 16
    do_apb(1, 8'h00, 32'b0111,        4'b0001, rdata, slverr); // TX_EN=1, RX_EN=1, PAR_EN=1, EVEN
    do_apb(1, 8'h08, 32'h0000_00A5,   4'b0001, rdata, slverr); // TX byte 1: 0xA5
    do_apb(1, 8'h08, 32'h0000_005A,   4'b0001, rdata, slverr); // TX byte 2: 0x5A
  endtask
endclass

// UART Sequence: Inject 2 clean bytes into DUT's rx pin
class uart_rx_smoke_seq extends uvm_sequence #(uart_seq_item);
  `uvm_object_utils(uart_rx_smoke_seq)
  function new(string name = "uart_rx_smoke_seq"); super.new(name); endfunction

  virtual task body();
    bit [7:0] bytes[2] = '{8'h3C, 8'hC3};
    foreach (bytes[i]) begin
      req = uart_seq_item::type_id::create("req");
      start_item(req);
      req.data              = bytes[i];
      req.inject_parity_err = 1'b0;
      req.inject_frame_err  = 1'b0;
      finish_item(req);
    end
  endtask
endclass

// APB Sequence B: Read the 2 received bytes back from RX_DATA and verify
class apb_rx_check_seq extends apb_base_seq;
  `uvm_object_utils(apb_rx_check_seq)
  function new(string name = "apb_rx_check_seq"); super.new(name); endfunction

  virtual task body();
    logic [31:0] rdata; logic slverr;
    bit [7:0]    exp[2] = '{8'h3C, 8'hC3};
    foreach (exp[i]) begin
      do_apb(0, 8'h0C, 32'h0, 4'b0000, rdata, slverr);
      if (rdata[7:0] !== exp[i])
        `uvm_error("RX_CHK", $sformatf("Byte %0d mismatch! Exp=0x%02h Got=0x%02h", i, exp[i], rdata[7:0]))
      else
        `uvm_info("RX_CHK", $sformatf("Byte %0d MATCHED: 0x%02h", i, rdata[7:0]), UVM_LOW)
    end
        
    // Read STATUS (0x10) to check if PARITY_ERR [4] or FRAME_ERR [5] fired
    do_apb(0, 8'h10, 32'h0, 4'b0000, rdata, slverr);
    if (rdata[4] || rdata[5])
      `uvm_error("RX_CHK", $sformatf("UART RX error detected! STATUS=0x%08h (PAR_ERR=%0b FRM_ERR=%0b)",
                 rdata, rdata[4], rdata[5]))
  endtask
endclass

class uart_smoke_test extends uvm_test;
  `uvm_component_utils(uart_smoke_test)
  uart_env env;
  uart_cfg cfg;

  function new(string name, uvm_component parent); super.new(name, parent); endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    cfg = uart_cfg::type_id::create("cfg");
    cfg.baud_div   = 16;
    cfg.parity_en  = 1'b1;
    cfg.parity_odd = 1'b0; // Even parity
    uvm_config_db#(uart_cfg)::set(this, "*", "uart_cfg", cfg);

    env = uart_env::type_id::create("env", this);
  endfunction

  task run_phase(uvm_phase phase);
    apb_tx_smoke_seq  tx_seq;
    uart_rx_smoke_seq rx_seq;
    apb_rx_check_seq  rd_seq;

    phase.raise_objection(this);

    // Part A: Test TX Path (APB write -> DUT -> UART Monitor)
    tx_seq = apb_tx_smoke_seq::type_id::create("tx_seq");
    tx_seq.start(env.apb_agt.seqr);
    #4000; // Wait ~400 clocks for both 11-bit serial frames to finish on TX

    // Part B: Test RX Path (UART Driver -> DUT -> APB read)
    rx_seq = uart_rx_smoke_seq::type_id::create("rx_seq");
    rx_seq.start(env.uart_agt.seqr);

    rd_seq = apb_rx_check_seq::type_id::create("rd_seq");
    rd_seq.start(env.apb_agt.seqr);

    #50;
    phase.drop_objection(this);
  endtask
endclass


// Top-Level Module
module tb;
  logic pclk = 0;
  always #5 pclk = ~pclk;

  apb_if  apb (pclk);
  uart_if uif (pclk, apb.presetn);

  apb_uart dut (
    .pclk    (apb.pclk),
    .presetn (apb.presetn),
    .psel    (apb.psel),
    .penable (apb.penable),
    .pwrite  (apb.pwrite),
    .paddr   (apb.paddr),
    .pwdata  (apb.pwdata),
    .pstrb   (apb.pstrb),
    .prdata  (apb.prdata),
    .pready  (apb.pready),
    .pslverr (apb.pslverr),
    .tx      (uif.tx),
    .rx      (uif.rx)
  );

  initial begin
    apb.presetn = 0;
    apb.psel    = 0; apb.penable = 0; apb.pwrite = 0;
    apb.paddr   = 0; apb.pwdata  = 0; apb.pstrb  = 0;
    uif.rx      = 1'b1; // UART idle is HIGH
    repeat (3) @(posedge pclk);
    apb.presetn = 1;
  end

  initial begin
    uvm_config_db#(virtual apb_if)::set(null, "*", "apb_vif", apb);
    uvm_config_db#(virtual uart_if)::set(null, "*", "uart_vif", uif);
    run_test("uart_smoke_test");
  end
endmodule
