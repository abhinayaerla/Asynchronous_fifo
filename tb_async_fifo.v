`timescale 1ns / 1ps
//-----------------------------------------------------------------------------
// Self-checking testbench for async_fifo (Verilog-2001)
//
// Timing rules that avoid race conditions:
//   * Inputs are driven on the FALLING edge of their clock.
//   * Accepted transfers are recorded on the RISING edge, before the DUT's
//     non-blocking assignments take effect (same values the DUT samples).
//   * rd_data and flags are checked on the FALLING edge, after they settle.
//   * rst_n changes 0.3 ns after an edge, never on a clock edge.
//-----------------------------------------------------------------------------
module tb_async_fifo;

    parameter DATA_WIDTH = 8;
    parameter FIFO_DEPTH = 16;

    reg                   wr_clk, rd_clk, rst_n, wr_en, rd_en;
    reg  [DATA_WIDTH-1:0] wr_data;
    wire [DATA_WIDTH-1:0] rd_data;
    wire                  full, empty;

    async_fifo #(
        .DATA_WIDTH (DATA_WIDTH),
        .FIFO_DEPTH (FIFO_DEPTH)
    ) dut (
        .wr_clk  (wr_clk),
        .rd_clk  (rd_clk),
        .rst_n   (rst_n),
        .wr_en   (wr_en),
        .rd_en   (rd_en),
        .wr_data (wr_data),
        .rd_data (rd_data),
        .full    (full),
        .empty   (empty)
    );

    //-------------------------------------------------------------------------
    // Clocks (half periods in ns, changed by run_config)
    //-------------------------------------------------------------------------
    integer wr_half, rd_half;

    initial begin
        wr_clk  = 1'b0;
        wr_half = 5;
        forever #(wr_half) wr_clk = ~wr_clk;
    end

    initial begin
        rd_clk  = 1'b0;
        rd_half = 7;
        #2;                               // phase offset
        forever #(rd_half) rd_clk = ~rd_clk;
    end

    //-------------------------------------------------------------------------
    // Reference model and counters
    //-------------------------------------------------------------------------
    reg [DATA_WIDTH-1:0] ref_mem [0:FIFO_DEPTH-1];
    integer              wr_count, rd_count;        // accepted since reset
    integer              total_writes, total_reads;
    integer              errors, seed;
    reg [DATA_WIDTH-1:0] exp_data;                  // expected rd_data
    reg                  exp_valid;
    reg [DATA_WIDTH-1:0] next_data;
    reg                  checks_on;

    task fail;
        input [8*80-1:0] msg;
        begin
            errors = errors + 1;
            $display("ERROR at %0d ns (wr_half=%0d rd_half=%0d): %0s",
                     $time, wr_half, rd_half, msg);
            if (errors >= 20) begin
                $display("TEST RESULT: FAIL (stopped after 20 errors)");
                $finish;
            end
        end
    endtask

    task check;
        input            condition;
        input [8*80-1:0] msg;
        begin
            if (condition !== 1'b1)
                fail(msg);
        end
    endtask

    // Reset empties the model (rd_data keeps its old value, so keep exp_data)
    always @(negedge rst_n) begin
        wr_count = 0;
        rd_count = 0;
    end

    // Record accepted writes
    always @(posedge wr_clk) begin
        if (checks_on && wr_en && !full) begin
            if (wr_count - rd_count >= FIFO_DEPTH)
                fail("overflow: write accepted while FIFO holds FIFO_DEPTH words");
            ref_mem[wr_count % FIFO_DEPTH] = wr_data;
            wr_count     = wr_count + 1;
            total_writes = total_writes + 1;
        end
    end

    // Record accepted reads
    always @(posedge rd_clk) begin
        if (checks_on && rd_en && !empty) begin
            if (wr_count == rd_count)
                fail("underflow: read accepted while FIFO has no data");
            exp_data    = ref_mem[rd_count % FIFO_DEPTH];
            exp_valid   = 1'b1;
            rd_count    = rd_count + 1;
            total_reads = total_reads + 1;
        end
    end

    // Data ordering, data retention and empty flag
    always @(negedge rd_clk) begin
        if (checks_on) begin
            if (exp_valid && rd_data !== exp_data) begin
                $display("  expected rd_data=%h, got %h", exp_data, rd_data);
                fail("rd_data mismatch");
            end
            check(empty === 1'b0 || empty === 1'b1, "empty is unknown");
            if (wr_count == rd_count)
                check(empty === 1'b1, "empty is low but FIFO has no data");
        end
    end

    // Full flag
    always @(negedge wr_clk) begin
        if (checks_on) begin
            check(full === 1'b0 || full === 1'b1, "full is unknown");
            if (wr_count - rd_count == FIFO_DEPTH)
                check(full === 1'b1, "full is low but FIFO is full");
        end
    end

    //-------------------------------------------------------------------------
    // Stimulus tasks
    //-------------------------------------------------------------------------
    integer iw_burst, ir_burst, iw_rand, ir_rand;

    // Hold wr_en high for n write clocks
    task write_burst;
        input integer n;
        begin
            for (iw_burst = 0; iw_burst < n; iw_burst = iw_burst + 1) begin
                @(negedge wr_clk);
                wr_en     = 1'b1;
                wr_data   = next_data;
                next_data = next_data + 1;
            end
            @(negedge wr_clk);
            wr_en = 1'b0;
        end
    endtask

    // Hold rd_en high for n read clocks
    task read_burst;
        input integer n;
        begin
            for (ir_burst = 0; ir_burst < n; ir_burst = ir_burst + 1) begin
                @(negedge rd_clk);
                rd_en = 1'b1;
            end
            @(negedge rd_clk);
            rd_en = 1'b0;
        end
    endtask

    // Give both pointer synchronizers time to catch up
    task settle;
        begin
            repeat (5) @(negedge wr_clk);
            repeat (5) @(negedge rd_clk);
            repeat (5) @(negedge wr_clk);
        end
    endtask

    // After settling, occupancy and both flags must be exact
    task check_level;
        input integer level;
        begin
            settle;
            check(wr_count - rd_count == level, "unexpected number of words");
            check(full  === (level == FIFO_DEPTH), "wrong full flag");
            check(empty === (level == 0),          "wrong empty flag");
        end
    endtask

    task drain;
        begin
            settle;
            while (wr_count != rd_count)
                read_burst(1);
        end
    endtask

    task apply_reset;
        begin
            @(negedge wr_clk);
            #0.3;
            wr_en     = 1'b0;
            rd_en     = 1'b0;
            rst_n     = 1'b0;
            checks_on = 1'b1;
            #0.1;
            check(full === 1'b1 && empty === 1'b1, "flags wrong at reset assert");
            repeat (3) @(negedge wr_clk);
            repeat (3) @(negedge rd_clk);
            check(full === 1'b1 && empty === 1'b1, "flags wrong during reset");
            #0.3;
            rst_n = 1'b1;
            while (full !== 1'b0)
                @(negedge wr_clk);
            check_level(0);
        end
    endtask

    // Random reads and writes in parallel; percentages set the activity
    task random_traffic;
        input integer cycles;
        input integer wr_percent;
        input integer rd_percent;
        begin
            fork
                begin
                    for (iw_rand = 0; iw_rand < cycles; iw_rand = iw_rand + 1) begin
                        @(negedge wr_clk);
                        wr_en     = ({$random(seed)} % 100) < wr_percent;
                        wr_data   = next_data;
                        next_data = next_data + 1;
                    end
                    @(negedge wr_clk);
                    wr_en = 1'b0;
                end
                begin
                    for (ir_rand = 0; ir_rand < cycles; ir_rand = ir_rand + 1) begin
                        @(negedge rd_clk);
                        rd_en = ({$random(seed)} % 100) < rd_percent;
                    end
                    @(negedge rd_clk);
                    rd_en = 1'b0;
                end
            join
        end
    endtask

    //-------------------------------------------------------------------------
    // Test scenarios (numbers match the specification list)
    //-------------------------------------------------------------------------
    reg [31:0]           held_ptr;
    reg [DATA_WIDTH-1:0] held_data;
    integer              k, reads_before, writes_before;

    task run_tests;
        begin
            // 1: reset
            apply_reset;

            // 2: single write and read
            write_burst(1);
            check_level(1);
            read_burst(1);
            check_level(0);

            // 3 and 4: consecutive writes, then consecutive reads
            write_burst(FIFO_DEPTH/2);
            check_level(FIFO_DEPTH/2);
            read_burst(FIFO_DEPTH/2);
            check_level(0);

            // 6 and 7: full, then writes while full
            write_burst(FIFO_DEPTH);
            check_level(FIFO_DEPTH);
            held_ptr = dut.wr_bin;
            write_burst(4);
            check(dut.wr_bin == held_ptr, "write pointer moved while full");
            check_level(FIFO_DEPTH);

            // 8 and 9: empty, then reads while empty
            read_burst(FIFO_DEPTH);
            check_level(0);
            held_ptr  = dut.rd_bin;
            held_data = rd_data;
            read_burst(4);
            check(dut.rd_bin == held_ptr, "read pointer moved while empty");
            check(rd_data === held_data,  "rd_data changed on rejected read");

            // 12: boundaries (DEPTH-1, DEPTH, 1, 0) and pointer wrap-around
            write_burst(FIFO_DEPTH-1);
            check_level(FIFO_DEPTH-1);
            write_burst(1);
            check_level(FIFO_DEPTH);
            read_burst(1);
            check_level(FIFO_DEPTH-1);
            write_burst(1);
            check_level(FIFO_DEPTH);
            read_burst(FIFO_DEPTH-1);
            check_level(1);
            read_burst(1);
            check_level(0);
            for (k = 0; k < 3; k = k + 1) begin
                write_burst(FIFO_DEPTH);
                check_level(FIFO_DEPTH);
                read_burst(FIFO_DEPTH);
                check_level(0);
            end

            // 5: simultaneous read and write, starting half full
            write_burst(FIFO_DEPTH/2);
            settle;
            writes_before = total_writes;
            reads_before  = total_reads;
            fork
                write_burst(4*FIFO_DEPTH);
                read_burst(4*FIFO_DEPTH);
            join
            check(total_writes > writes_before && total_reads > reads_before,
                  "no progress during simultaneous read and write");
            drain;
            check_level(0);

            // 10: ordering under random traffic
            random_traffic(500, 80, 30);      // mostly filling
            random_traffic(500, 30, 80);      // mostly draining
            random_traffic(500, 60, 60);
            drain;
            check_level(0);

            // 13a: reset while traffic is running
            write_burst(FIFO_DEPTH/2);
            fork
                random_traffic(200, 70, 50);
                begin
                    repeat (40) @(negedge wr_clk);
                    #0.3 rst_n = 1'b0;
                    repeat (3) @(negedge rd_clk);
                    #0.3 rst_n = 1'b1;
                end
            join
            drain;
            check_level(0);

            // 13b: reset with data stored; old data must be discarded
            write_burst(5);
            check_level(5);
            apply_reset;
            write_burst(1);
            check_level(1);
            read_burst(1);
            check_level(0);
        end
    endtask

    // 11: run every scenario with a given pair of clock periods
    task run_config;
        input integer new_wr_half;
        input integer new_rd_half;
        begin
            wr_half = new_wr_half;
            rd_half = new_rd_half;
            settle;
            $display("Running: wr_clk period %0d ns, rd_clk period %0d ns",
                     2*wr_half, 2*rd_half);
            run_tests;
            $display("  done, errors so far: %0d", errors);
        end
    endtask

    //-------------------------------------------------------------------------
    // Main sequence
    //-------------------------------------------------------------------------
    initial begin
        rst_n        = 1'b1;
        wr_en        = 1'b0;
        rd_en        = 1'b0;
        wr_data      = {DATA_WIDTH{1'b0}};
        next_data    = 1;
        exp_valid    = 1'b0;
        checks_on    = 1'b0;
        wr_count     = 0;
        rd_count     = 0;
        total_writes = 0;
        total_reads  = 0;
        errors       = 0;
        seed         = 12345;
        #1;

        run_config(5, 7);       // similar frequencies
        run_config(5, 18);      // fast write, slow read
        run_config(17, 5);      // slow write, fast read
        run_config(5, 5);       // equal periods, phase shifted

        $display("Accepted writes: %0d, accepted reads: %0d",
                 total_writes, total_reads);
        if (errors == 0)
            $display("TEST RESULT: PASS");
        else
            $display("TEST RESULT: FAIL (%0d errors)", errors);
        $finish;
    end

    // Watchdog: catches a flag stuck high or low
    initial begin
        #5000000;
        $display("TEST RESULT: FAIL (timeout)");
        $finish;
    end

endmodule
