`timescale 1ns / 1ps
//-----------------------------------------------------------------------------
// Asynchronous FIFO (Verilog-2001)
//
// Parameter restrictions:
//   DATA_WIDTH >= 1
//   FIFO_DEPTH must be a power of two and at least 4 (4, 8, 16, 32, ...)
//-----------------------------------------------------------------------------
module async_fifo #(
    parameter DATA_WIDTH = 8,
    parameter FIFO_DEPTH = 16
) (
    input  wire                  wr_clk,
    input  wire                  rd_clk,
    input  wire                  rst_n,     // common, active low
    input  wire                  wr_en,
    input  wire                  rd_en,
    input  wire [DATA_WIDTH-1:0] wr_data,
    output reg  [DATA_WIDTH-1:0] rd_data,
    output reg                   full,      // wr_clk domain
    output reg                   empty      // rd_clk domain
);

    // Ceiling of log2 ($clog2 is not part of Verilog-2001)
    function integer clog2;
        input integer value;
        integer temp;
        begin
            temp = value - 1;
            for (clog2 = 0; temp > 0; clog2 = clog2 + 1)
                temp = temp >> 1;
        end
    endfunction

    localparam ADDR_WIDTH = clog2(FIFO_DEPTH);  // memory address bits
    localparam PTR_WIDTH  = ADDR_WIDTH + 1;     // plus one wrap-around bit

    // synthesis translate_off
    initial begin
        if (FIFO_DEPTH < 4 || (FIFO_DEPTH & (FIFO_DEPTH - 1)) != 0) begin
            $display("ERROR: FIFO_DEPTH must be a power of two >= 4");
            $finish;
        end
    end
    // synthesis translate_on

    reg  [DATA_WIDTH-1:0] mem [0:FIFO_DEPTH-1];

    reg  [PTR_WIDTH-1:0]  wr_bin, wr_gray;      // write domain
    reg  [PTR_WIDTH-1:0]  rd_bin, rd_gray;      // read domain

    wire [PTR_WIDTH-1:0]  rd_gray_sync;         // rd_gray seen by wr_clk
    wire [PTR_WIDTH-1:0]  wr_gray_sync;         // wr_gray seen by rd_clk

    wire wr_rst_n;                              // reset for wr_clk domain
    wire rd_rst_n;                              // reset for rd_clk domain

    //-------------------------------------------------------------------------
    // Reset synchronizers: assert immediately, release on a clock edge
    //-------------------------------------------------------------------------
    reset_sync u_wr_reset (
        .clk       (wr_clk),
        .rst_n_in  (rst_n),
        .rst_n_out (wr_rst_n)
    );

    reset_sync u_rd_reset (
        .clk       (rd_clk),
        .rst_n_in  (rst_n),
        .rst_n_out (rd_rst_n)
    );

    //-------------------------------------------------------------------------
    // Pointer synchronizers (clock domain crossing)
    //-------------------------------------------------------------------------
    sync_2ff #(.WIDTH(PTR_WIDTH)) u_sync_rd2wr (
        .clk   (wr_clk),
        .rst_n (wr_rst_n),
        .d     (rd_gray),
        .q     (rd_gray_sync)
    );

    sync_2ff #(.WIDTH(PTR_WIDTH)) u_sync_wr2rd (
        .clk   (rd_clk),
        .rst_n (rd_rst_n),
        .d     (wr_gray),
        .q     (wr_gray_sync)
    );

    //-------------------------------------------------------------------------
    // Write domain
    //-------------------------------------------------------------------------
    wire                 wr_fire      = wr_en && !full;   // accepted write
    wire [PTR_WIDTH-1:0] wr_bin_next  = wr_bin + {{ADDR_WIDTH{1'b0}}, wr_fire};
    wire [PTR_WIDTH-1:0] wr_gray_next = (wr_bin_next >> 1) ^ wr_bin_next;

    // Full: write pointer is exactly FIFO_DEPTH ahead of the read pointer.
    // In Gray code: top two bits inverted, all other bits equal.
    wire full_next = (wr_gray_next ==
                      {~rd_gray_sync[PTR_WIDTH-1:PTR_WIDTH-2],
                        rd_gray_sync[PTR_WIDTH-3:0]});

    always @(posedge wr_clk or negedge wr_rst_n) begin
        if (!wr_rst_n) begin
            wr_bin  <= {PTR_WIDTH{1'b0}};
            wr_gray <= {PTR_WIDTH{1'b0}};
            full    <= 1'b1;            // refuse writes during reset
        end else begin
            wr_bin  <= wr_bin_next;
            wr_gray <= wr_gray_next;
            full    <= full_next;
        end
    end

    // Memory write (no reset, so Vivado can infer RAM)
    always @(posedge wr_clk) begin
        if (wr_fire)
            mem[wr_bin[ADDR_WIDTH-1:0]] <= wr_data;
    end

    //-------------------------------------------------------------------------
    // Read domain
    //-------------------------------------------------------------------------
    wire                 rd_fire      = rd_en && !empty;  // accepted read
    wire [PTR_WIDTH-1:0] rd_bin_next  = rd_bin + {{ADDR_WIDTH{1'b0}}, rd_fire};
    wire [PTR_WIDTH-1:0] rd_gray_next = (rd_bin_next >> 1) ^ rd_bin_next;

    // Empty: read pointer has caught up with the write pointer
    wire empty_next = (rd_gray_next == wr_gray_sync);

    always @(posedge rd_clk or negedge rd_rst_n) begin
        if (!rd_rst_n) begin
            rd_bin  <= {PTR_WIDTH{1'b0}};
            rd_gray <= {PTR_WIDTH{1'b0}};
            empty   <= 1'b1;
        end else begin
            rd_bin  <= rd_bin_next;
            rd_gray <= rd_gray_next;
            empty   <= empty_next;
        end
    end

    // Standard synchronous read: rd_data changes only on an accepted read
    always @(posedge rd_clk) begin
        if (rd_fire)
            rd_data <= mem[rd_bin[ADDR_WIDTH-1:0]];
    end

endmodule

//-----------------------------------------------------------------------------
// Two flip-flop synchronizer
//-----------------------------------------------------------------------------
module sync_2ff #(
    parameter WIDTH = 5
) (
    input  wire             clk,      // destination clock
    input  wire             rst_n,
    input  wire [WIDTH-1:0] d,
    output wire [WIDTH-1:0] q
);
    (* ASYNC_REG = "TRUE" *) reg [WIDTH-1:0] ff1;
    (* ASYNC_REG = "TRUE" *) reg [WIDTH-1:0] ff2;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ff1 <= {WIDTH{1'b0}};
            ff2 <= {WIDTH{1'b0}};
        end else begin
            ff1 <= d;                 // may go metastable
            ff2 <= ff1;               // has one cycle to settle
        end
    end

    assign q = ff2;
endmodule

//-----------------------------------------------------------------------------
// Reset synchronizer: asynchronous assert, synchronous release
//-----------------------------------------------------------------------------
module reset_sync (
    input  wire clk,
    input  wire rst_n_in,
    output wire rst_n_out
);
    (* ASYNC_REG = "TRUE" *) reg ff1;
    (* ASYNC_REG = "TRUE" *) reg ff2;

    always @(posedge clk or negedge rst_n_in) begin
        if (!rst_n_in) begin
            ff1 <= 1'b0;
            ff2 <= 1'b0;
        end else begin
            ff1 <= 1'b1;
            ff2 <= ff1;
        end
    end

    assign rst_n_out = ff2;
endmodule
