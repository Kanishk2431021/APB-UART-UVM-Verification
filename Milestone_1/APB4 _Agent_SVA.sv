// ============================================================
// testbench.sv — Milestone 1: APB4 Agent + SVA + Register Test
// ============================================================
import uvm_pkg::*;
`include "uvm_macros.svh"

// 1. AMBA APB4 Interface (with SVA Protocol Checks from vPlan)
interface apb_if (input logic pclk);
  logic        presetn;
  logic        psel;
  logic        penable;
  logic        pwrite;
  logic [7:0]  paddr;
  logic [31:0] pwdata;
  logic [3:0]  pstrb;
  logic [31:0] prdata;
  logic        pready;
  logic        pslverr;

  // SVA 1: PENABLE must never be HIGH when PSEL is LOW
  property p_penable_only_with_psel;
    @(posedge pclk) disable iff (!presetn)
    penable |-> psel;
  endproperty
  a_apb_penable_only_with_psel: assert property (p_penable_only_with_psel)
    else $error("[APB SVA] PENABLE asserted without PSEL!");

  // SVA 2: SETUP phase (PSEL && !PENABLE) must move to ACCESS next cycle
  property p_setup_to_access;
    @(posedge pclk) disable iff (!presetn)
    (psel && !penable) |=> (psel && penable);
  endproperty
  a_apb_setup_to_access: assert property (p_setup_to_access)
    else $error("[APB SVA] SETUP did not transition to ACCESS!");

  // SVA 3: Control/data signals stay stable while slave inserts wait states
  property p_stable_during_access;
    @(posedge pclk) disable iff (!presetn)
    (psel && penable && !pready) |=>
      ($stable(paddr) && $stable(pwrite) && $stable(pwdata) && $stable(pstrb));
  endproperty
  a_apb_stable_during_access: assert property (p_stable_during_access)
    else $error("[APB SVA] APB signals changed during wait state!");

  // SVA 4: No X/Z on control signals after reset
  property p_no_x_ctrl;
    @(posedge pclk) disable iff (!presetn)
    !$isunknown({psel, penable, pready, pslverr});
  endproperty
  a_apb_no_x_ctrl: assert property (p_no_x_ctrl)
    else $error("[APB SVA] X/Z detected on APB control signals!");
endinterface


// 2. APB4 Sequence Item
class apb_seq_item extends uvm_sequence_item;
  `uvm_object_utils(apb_seq_item)

  rand bit        pwrite;
  rand bit [7:0]  paddr;
  rand bit [31:0] pwdata;
  rand bit [3:0]  pstrb;

  // Response fields populated by Driver/Monitor
  logic [31:0] prdata;
  logic        pslverr;

  constraint c_strb {
    if (!pwrite) pstrb == 4'b0000;
    else         pstrb != 4'b0000;
  }

  function new(string name = "apb_seq_item");
    super.new(name);
  endfunction

  function string convert2string();
    return $sformatf("%s ADDR=0x%02h WDATA=0x%08h STRB=%04b | RDATA=0x%08h SLVERR=%0b",
                     (pwrite ? "WR" : "RD"), paddr, pwdata, pstrb, prdata, pslverr);
  endfunction
endclass


// 3. APB4 Driver (Implements IDLE -> SETUP -> ACCESS protocol)
class apb_driver extends uvm_driver #(apb_seq_item);
  `uvm_component_utils(apb_driver)

  virtual apb_if vif;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    if (!uvm_config_db#(virtual apb_if)::get(this, "", "apb_vif", vif))
      `uvm_fatal("APB_DRV", "Failed to get apb_vif!")
  endfunction

  task run_phase(uvm_phase phase);
    wait (vif.presetn === 1'b1);

    forever begin
      seq_item_port.get_next_item(req);

      // Phase 1: SETUP (1 cycle)
      @(posedge vif.pclk);
      vif.psel    <= 1'b1;
      vif.penable <= 1'b0;
      vif.pwrite  <= req.pwrite;
      vif.paddr   <= req.paddr;
      vif.pwdata  <= req.pwdata;
      vif.pstrb   <= req.pwrite ? req.pstrb : 4'b0000;

      // Phase 2: ACCESS (hold until PREADY == 1)
      @(posedge vif.pclk);
      vif.penable <= 1'b1;
      do @(posedge vif.pclk);
      while (!vif.pready);

      // Capture slave response back into req handle
      req.prdata  = vif.prdata;
      req.pslverr = vif.pslverr;

      // Return to IDLE
      vif.psel    <= 1'b0;
      vif.penable <= 1'b0;

      seq_item_port.item_done();
    end
  endtask
endclass


// 4. APB4 Monitor (Samples completed ACCESS transfers)
class apb_monitor extends uvm_monitor;
  `uvm_component_utils(apb_monitor)

  virtual apb_if                   vif;
  uvm_analysis_port #(apb_seq_item) ap;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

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
        t         = apb_seq_item::type_id::create("t");
        t.pwrite  = vif.pwrite;
        t.paddr   = vif.paddr;
        t.pwdata  = vif.pwdata;
        t.pstrb   = vif.pstrb;
        t.prdata  = vif.prdata;
        t.pslverr = vif.pslverr;

        `uvm_info("APB_MON", t.convert2string(), UVM_LOW)
        ap.write(t);
      end
    end
  endtask
endclass


// 5. APB4 Agent
class apb_agent extends uvm_agent;
  `uvm_component_utils(apb_agent)

  uvm_sequencer #(apb_seq_item) seqr;
  apb_driver                    drv;
  apb_monitor                   mon;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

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


// 6. Directed Register Verification Sequence (F1, F2, F3)
class apb_reg_seq extends uvm_sequence #(apb_seq_item);
  `uvm_object_utils(apb_reg_seq)

  function new(string name = "apb_reg_seq");
    super.new(name);
  endfunction

  // Reusable helper task for clean register reads/writes
  task do_apb(
    input  bit        wr,
    input  bit [7:0]  addr,
    input  bit [31:0] wdata,
    input  bit [3:0]  strb,
    output logic [31:0] rdata,
    output logic        slverr
  );
    req = apb_seq_item::type_id::create("req");
    start_item(req);
    req.pwrite = wr;
    req.paddr  = addr;
    req.pwdata = wdata;
    req.pstrb  = strb;
    finish_item(req);
    rdata  = req.prdata;
    slverr = req.pslverr;
  endtask

  virtual task body();
    logic [31:0] rdata;
    logic        slverr;

    // --- F1: Check Reset Defaults ---
    do_apb(0, 8'h00, 0, 4'h0, rdata, slverr);
    if (rdata !== 32'h0000_0000 || slverr !== 1'b0)
      `uvm_error("REG_SEQ", $sformatf("CTRL reset fail: 0x%08h", rdata))

    do_apb(0, 8'h04, 0, 4'h0, rdata, slverr);
    if (rdata !== 32'h0000_0010 || slverr !== 1'b0)
      `uvm_error("REG_SEQ", $sformatf("BAUD_DIV reset fail: 0x%08h", rdata))

    do_apb(0, 8'h10, 0, 4'h0, rdata, slverr);
    if (rdata !== 32'h0000_000A || slverr !== 1'b0)
      `uvm_error("REG_SEQ", $sformatf("STATUS reset fail: 0x%08h (exp 0x0A)", rdata))

    // --- F2a: CTRL R/W (Reserved bits [31:4] must read 0) ---
    do_apb(1, 8'h00, 32'hFFFF_FF0C, 4'b1111, rdata, slverr);
    do_apb(0, 8'h00, 0,             4'b0000, rdata, slverr);
    if (rdata !== 32'h0000_000C)
      `uvm_error("REG_SEQ", $sformatf("CTRL mask fail: got 0x%08h exp 0x0000000C", rdata))

    // --- F2b: BAUD_DIV Partial PSTRB Byte Masking ---
    do_apb(1, 8'h04, 32'h0000_1234, 4'b0001, rdata, slverr); // Only byte 0 -> 0x0034
    do_apb(0, 8'h04, 0,             4'b0000, rdata, slverr);
    if (rdata !== 32'h0000_0034)
      `uvm_error("REG_SEQ", $sformatf("PSTRB[0] fail: got 0x%08h exp 0x00000034", rdata))

    do_apb(1, 8'h04, 32'h0000_5678, 4'b0010, rdata, slverr); // Only byte 1 -> 0x5634
    do_apb(0, 8'h04, 0,             4'b0000, rdata, slverr);
    if (rdata !== 32'h0000_5634)
      `uvm_error("REG_SEQ", $sformatf("PSTRB[1] fail: got 0x%08h exp 0x00005634", rdata))

    // --- F3: Invalid Address -> PSLVERR Must Assert ---
    do_apb(0, 8'h18, 0,             4'b0000, rdata, slverr);
    if (slverr !== 1'b1 || rdata !== 32'h0)
      `uvm_error("REG_SEQ", $sformatf("Invalid RD fail: slverr=%0b rdata=0x%08h", slverr, rdata))

    do_apb(1, 8'h20, 32'hCAFE_BABE, 4'b1111, rdata, slverr);
    if (slverr !== 1'b1)
      `uvm_error("REG_SEQ", "Invalid WR did not assert PSLVERR!")

    `uvm_info("REG_SEQ", "All F1/F2/F3 register checks PASSED!", UVM_LOW)
  endtask
endclass


// 7. Test
class uart_reg_test extends uvm_test;
  `uvm_component_utils(uart_reg_test)

  apb_agent agent;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    agent = apb_agent::type_id::create("agent", this);
  endfunction

  task run_phase(uvm_phase phase);
    apb_reg_seq seq;
    phase.raise_objection(this);
    seq = apb_reg_seq::type_id::create("seq");
    seq.start(agent.seqr);
    #30;
    phase.drop_objection(this);
  endtask
endclass


// 8. Top-Level Module
module tb;
  logic pclk = 0;
  always #5 pclk = ~pclk;

  apb_if apb (pclk);
  logic  uart_tx;
  logic  uart_rx = 1'b1; // UART idle line is HIGH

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
    .tx      (uart_tx),
    .rx      (uart_rx)
  );

  initial begin
    apb.presetn = 0;
    apb.psel    = 0;
    apb.penable = 0;
    apb.pwrite  = 0;
    apb.paddr   = 0;
    apb.pwdata  = 0;
    apb.pstrb   = 0;
    repeat (3) @(posedge pclk);
    apb.presetn = 1;
  end

  initial begin
    uvm_config_db#(virtual apb_if)::set(null, "*", "apb_vif", apb);
    run_test("uart_reg_test");
  end
endmodule
