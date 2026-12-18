// ============================================================
// apb_uart.sv — AMBA APB4-Compliant Full-Duplex UART Controller
// ============================================================

// 1. First-Word-Fall-Through (FWFT) Synchronous FIFO
module uart_fifo #(
  parameter int WIDTH = 8,
  parameter int DEPTH = 8
) (
  input  logic             clk,
  input  logic             rst_n,
  input  logic             wr_en,
  input  logic             rd_en,
  input  logic [WIDTH-1:0] din,
  output logic [WIDTH-1:0] dout,
  output logic             full,
  output logic             empty
);
  localparam int PTR_W = $clog2(DEPTH);

  logic [WIDTH-1:0] mem [0:DEPTH-1];
  logic [PTR_W-1:0] wr_ptr, rd_ptr;
  logic [PTR_W:0]   count;

  logic write_ok, read_ok;
  assign full     = (count == DEPTH);
  assign empty    = (count == 0);
  assign write_ok = wr_en && !full;
  assign read_ok  = rd_en && !empty;
  assign dout     = empty ? '0 : mem[rd_ptr];

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      wr_ptr <= '0;
      rd_ptr <= '0;
      count  <= '0;
    end else begin
      if (write_ok) begin
        mem[wr_ptr] <= din;
        wr_ptr      <= wr_ptr + 1'b1;
      end
      if (read_ok) begin
        rd_ptr <= rd_ptr + 1'b1;
      end
      case ({write_ok, read_ok})
        2'b10:   count <= count + 1'b1;
        2'b01:   count <= count - 1'b1;
        default: count <= count;
      endcase
    end
  end
endmodule


// 2. Top-Level APB4-UART Controller
module apb_uart (
  // AMBA APB4 Slave Interface
  input  logic        pclk,
  input  logic        presetn,
  input  logic        psel,
  input  logic        penable,
  input  logic        pwrite,
  input  logic [7:0]  paddr,
  input  logic [31:0] pwdata,
  input  logic [3:0]  pstrb,
  output logic [31:0] prdata,
  output logic        pready,
  output logic        pslverr,

  // UART Serial Interface
  output logic        tx,
  input  logic        rx
);

  // Register Offsets
  localparam logic [7:0] ADDR_CTRL     = 8'h00;
  localparam logic [7:0] ADDR_BAUD_DIV = 8'h04;
  localparam logic [7:0] ADDR_TX_DATA  = 8'h08;
  localparam logic [7:0] ADDR_RX_DATA  = 8'h0C;
  localparam logic [7:0] ADDR_STATUS   = 8'h10;

  // Registers & Status Flags
  logic [3:0]  ctrl_reg;      // [0]TX_EN, [1]RX_EN, [2]PAR_EN, [3]PAR_ODD
  logic [15:0] baud_div;      // Clock cycles per UART bit (min clamped to 4)
  logic        err_parity;    // W1C [4]
  logic        err_frame;     // W1C [5]
  logic        err_overrun;   // W1C [6]

  logic        ctrl_tx_en, ctrl_rx_en, ctrl_par_en, ctrl_par_odd;
  assign ctrl_tx_en   = ctrl_reg[0];
  assign ctrl_rx_en   = ctrl_reg[1];
  assign ctrl_par_en  = ctrl_reg[2];
  assign ctrl_par_odd = ctrl_reg[3];

  logic [15:0] eff_div;
  assign eff_div = (baud_div < 16'd4) ? 16'd4 : baud_div;

  // APB4 Control Decode
  logic apb_access, apb_write, apb_read, addr_valid;
  assign pready     = 1'b1; // Zero wait-state slave
  assign apb_access = psel && penable;
  assign apb_write  = apb_access && pwrite && pready;
  assign apb_read   = apb_access && !pwrite && pready;

  always_comb begin
    case (paddr)
      ADDR_CTRL,
      ADDR_BAUD_DIV,
      ADDR_TX_DATA,
      ADDR_RX_DATA,
      ADDR_STATUS: addr_valid = 1'b1;
      default:     addr_valid = 1'b0;
    endcase
  end
  assign pslverr = apb_access && !addr_valid;

  // TX & RX FIFO Wires
  logic       tx_fifo_wr_en, tx_fifo_rd_en, tx_full, tx_empty;
  logic [7:0] tx_fifo_dout;

  logic       rx_fifo_wr_en, rx_fifo_rd_en, rx_full, rx_empty;
  logic [7:0] rx_fifo_din, rx_fifo_dout;

  assign tx_fifo_wr_en = apb_write && (paddr == ADDR_TX_DATA) && pstrb[0];
  assign rx_fifo_rd_en = apb_read  && (paddr == ADDR_RX_DATA);

  uart_fifo #(.WIDTH(8), .DEPTH(8)) u_tx_fifo (
    .clk   (pclk),
    .rst_n (presetn),
    .wr_en (tx_fifo_wr_en),
    .rd_en (tx_fifo_rd_en),
    .din   (pwdata[7:0]),
    .dout  (tx_fifo_dout),
    .full  (tx_full),
    .empty (tx_empty)
  );

  uart_fifo #(.WIDTH(8), .DEPTH(8)) u_rx_fifo (
    .clk   (pclk),
    .rst_n (presetn),
    .wr_en (rx_fifo_wr_en),
    .rd_en (rx_fifo_rd_en),
    .din   (rx_fifo_din),
    .dout  (rx_fifo_dout),
    .full  (rx_full),
    .empty (rx_empty)
  );

  // RX Error Pulses (driven by RX FSM)
  logic rx_parity_err_pulse;
  logic rx_frame_err_pulse;
  logic rx_overrun_err_pulse;

  // APB Register Writes + W1C Sticky Error Handling
  logic w1c_status_wr;
  assign w1c_status_wr = apb_write && (paddr == ADDR_STATUS) && pstrb[0];

  always_ff @(posedge pclk or negedge presetn) begin
    if (!presetn) begin
      ctrl_reg    <= 4'h0;
      baud_div    <= 16'd16;
      err_parity  <= 1'b0;
      err_frame   <= 1'b0;
      err_overrun <= 1'b0;
    end else begin
      // CTRL & BAUD_DIV writes (with APB4 PSTRB byte masking)
      if (apb_write) begin
        case (paddr)
          ADDR_CTRL: begin
            if (pstrb[0]) ctrl_reg <= pwdata[3:0];
          end
          ADDR_BAUD_DIV: begin
            if (pstrb[0]) baud_div[7:0]  <= pwdata[7:0];
            if (pstrb[1]) baud_div[15:8] <= pwdata[15:8];
          end
          default: ;
        endcase
      end

      // Sticky Error Flags: Hardware Set has priority over Software W1C
      if (rx_parity_err_pulse)
        err_parity <= 1'b1;
      else if (w1c_status_wr && pwdata[4])
        err_parity <= 1'b0;

      if (rx_frame_err_pulse)
        err_frame <= 1'b1;
      else if (w1c_status_wr && pwdata[5])
        err_frame <= 1'b0;

      if (rx_overrun_err_pulse)
        err_overrun <= 1'b1;
      else if (w1c_status_wr && pwdata[6])
        err_overrun <= 1'b0;
    end
  end

  // APB Read Mux
  always_comb begin
    prdata = 32'h0;
    if (apb_read && addr_valid) begin
      case (paddr)
        ADDR_CTRL:     prdata = {28'h0, ctrl_reg};
        ADDR_BAUD_DIV: prdata = {16'h0, baud_div};
        ADDR_TX_DATA:  prdata = 32'h0; // Write-Only
        ADDR_RX_DATA:  prdata = {24'h0, rx_fifo_dout};
        ADDR_STATUS:   prdata = {25'h0, err_overrun, err_frame, err_parity,
                                 rx_empty, rx_full, tx_empty, tx_full};
        default:       prdata = 32'h0;
      endcase
    end
  end

  // ============================================================
  // UART Transmitter FSM
  // ============================================================
  typedef enum logic [2:0] {
    TX_IDLE, TX_START, TX_DATA, TX_PARITY, TX_STOP
  } tx_state_e;

  tx_state_e   tx_state;
  logic [15:0] tx_cnt;
  logic [2:0]  tx_bit_idx;
  logic [7:0]  tx_shift;
  logic        tx_par_en_lat;
  logic        tx_par_bit;

  assign tx_fifo_rd_en = (tx_state == TX_IDLE) && ctrl_tx_en && !tx_empty;

  always_ff @(posedge pclk or negedge presetn) begin
    if (!presetn) begin
      tx_state      <= TX_IDLE;
      tx            <= 1'b1; // Idle line is HIGH
      tx_cnt        <= '0;
      tx_bit_idx    <= '0;
      tx_shift      <= '0;
      tx_par_en_lat <= 1'b0;
      tx_par_bit    <= 1'b0;
    end else begin
      case (tx_state)
        TX_IDLE: begin
          tx     <= 1'b1;
          tx_cnt <= '0;
          if (ctrl_tx_en && !tx_empty) begin
            tx_shift      <= tx_fifo_dout;
            tx_par_en_lat <= ctrl_par_en;
            tx_par_bit    <= ctrl_par_odd ? ~(^tx_fifo_dout) : (^tx_fifo_dout);
            tx_bit_idx    <= 3'd0;
            tx            <= 1'b0; // Start bit immediately
            tx_state      <= TX_START;
          end
        end

        TX_START: begin
          tx <= 1'b0;
          if (tx_cnt == eff_div - 16'd1) begin
            tx_cnt   <= '0;
            tx       <= tx_shift[0];
            tx_state <= TX_DATA;
          end else begin
            tx_cnt <= tx_cnt + 16'd1;
          end
        end

        TX_DATA: begin
          tx <= tx_shift[tx_bit_idx];
          if (tx_cnt == eff_div - 16'd1) begin
            tx_cnt <= '0;
            if (tx_bit_idx == 3'd7) begin
              if (tx_par_en_lat) begin
                tx       <= tx_par_bit;
                tx_state <= TX_PARITY;
              end else begin
                tx       <= 1'b1;
                tx_state <= TX_STOP;
              end
            end else begin
              tx_bit_idx <= tx_bit_idx + 3'd1;
              tx         <= tx_shift[tx_bit_idx + 3'd1];
            end
          end else begin
            tx_cnt <= tx_cnt + 16'd1;
          end
        end

        TX_PARITY: begin
          tx <= tx_par_bit;
          if (tx_cnt == eff_div - 16'd1) begin
            tx_cnt   <= '0;
            tx       <= 1'b1;
            tx_state <= TX_STOP;
          end else begin
            tx_cnt <= tx_cnt + 16'd1;
          end
        end

        TX_STOP: begin
          tx <= 1'b1;
          if (tx_cnt == eff_div - 16'd1) begin
            tx_cnt   <= '0;
            tx_state <= TX_IDLE;
          end else begin
            tx_cnt <= tx_cnt + 16'd1;
          end
        end

        default: tx_state <= TX_IDLE;
      endcase
    end
  end

  // ============================================================
  // UART Receiver FSM (with 2-FF Synchronizer)
  // ============================================================
  logic rx_sync1, rx_sync2, rx_prev;

  always_ff @(posedge pclk or negedge presetn) begin
    if (!presetn) begin
      rx_sync1 <= 1'b1;
      rx_sync2 <= 1'b1;
      rx_prev  <= 1'b1;
    end else begin
      rx_sync1 <= rx;
      rx_sync2 <= rx_sync1;
      rx_prev  <= rx_sync2;
    end
  end

  typedef enum logic [2:0] {
    RX_IDLE, RX_START, RX_DATA, RX_PARITY, RX_STOP
  } rx_state_e;

  rx_state_e   rx_state;
  logic [15:0] rx_cnt;
  logic [2:0]  rx_bit_idx;
  logic [7:0]  rx_shift;
  logic        rx_par_en_lat;
  logic        rx_par_odd_lat;

  logic rx_sample_tick, exp_rx_parity;
  assign rx_sample_tick = (rx_cnt == eff_div - 16'd1);
  assign exp_rx_parity  = rx_par_odd_lat ? ~(^rx_shift) : (^rx_shift);

  assign rx_parity_err_pulse  = (rx_state == RX_PARITY) && rx_sample_tick && (rx_sync2 != exp_rx_parity);
  assign rx_frame_err_pulse   = (rx_state == RX_STOP)   && rx_sample_tick && (rx_sync2 != 1'b1);
  assign rx_fifo_wr_en        = (rx_state == RX_STOP)   && rx_sample_tick && !rx_full;
  assign rx_overrun_err_pulse = (rx_state == RX_STOP)   && rx_sample_tick && rx_full;
  assign rx_fifo_din          = rx_shift;

  always_ff @(posedge pclk or negedge presetn) begin
    if (!presetn) begin
      rx_state       <= RX_IDLE;
      rx_cnt         <= '0;
      rx_bit_idx     <= '0;
      rx_shift       <= '0;
      rx_par_en_lat  <= 1'b0;
      rx_par_odd_lat <= 1'b0;
    end else begin
      case (rx_state)
        RX_IDLE: begin
          rx_cnt <= '0;
          // Falling edge start-bit detection
          if (ctrl_rx_en && rx_prev && !rx_sync2) begin
            rx_par_en_lat  <= ctrl_par_en;
            rx_par_odd_lat <= ctrl_par_odd;
            rx_state       <= RX_START;
          end
        end

        RX_START: begin
          // Sample at midpoint of start bit
          if (rx_cnt == (eff_div >> 1) - 16'd1) begin
            rx_cnt <= '0;
            if (!rx_sync2) begin
              rx_bit_idx <= 3'd0;
              rx_state   <= RX_DATA;
            end else begin
              rx_state   <= RX_IDLE; // False glitch
            end
          end else begin
            rx_cnt <= rx_cnt + 16'd1;
          end
        end

        RX_DATA: begin
          if (rx_sample_tick) begin
            rx_cnt               <= '0;
            rx_shift[rx_bit_idx] <= rx_sync2;
            if (rx_bit_idx == 3'd7) begin
              rx_state <= rx_par_en_lat ? RX_PARITY : RX_STOP;
            end else begin
              rx_bit_idx <= rx_bit_idx + 3'd1;
            end
          end else begin
            rx_cnt <= rx_cnt + 16'd1;
          end
        end

        RX_PARITY: begin
          if (rx_sample_tick) begin
            rx_cnt   <= '0;
            rx_state <= RX_STOP;
          end else begin
            rx_cnt <= rx_cnt + 16'd1;
          end
        end

        RX_STOP: begin
          if (rx_sample_tick) begin
            rx_cnt   <= '0;
            rx_state <= RX_IDLE;
          end else begin
            rx_cnt <= rx_cnt + 16'd1;
          end
        end

        default: rx_state <= RX_IDLE;
      endcase
    end
  end

endmodule
