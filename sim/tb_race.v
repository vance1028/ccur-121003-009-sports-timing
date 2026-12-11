`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// Unit test bench for race_timer.  Every stimulus is a task call so the same
// bench can be driven from CSV capture files (see sim/run_csv.py) or replayed
// from a fixed scenario.
// ---------------------------------------------------------------------------
module tb_race;
    parameter integer DIV      = 5;
    parameter [31:0]  CLEAR_US = 32'd50000;
    parameter integer MAX_FAIL = 1;
    parameter [31:0]  COUNTER_START = 32'h0;

    reg clk = 0, rst = 1;
    always #1 clk = ~clk;

    reg tick = 0;
    reg start = 0;
    reg [3:0] beams = 0;
    reg calv = 0;
    reg [15:0] calg = 0;
    reg [1:0] callane = 0;
    reg [2:0] callo = 0, calhi = 0;
    reg csr_we = 0;
    reg [5:0] csr_addr = 0;
    reg [31:0] csr_wdata = 0;
    wire [31:0] csr_rdata;
    reg rd_ack = 0;

    wire rd_valid, rd_closed, rd_complete, rd_uncertain;
    wire [1:0] rd_slot;
    wire [15:0] rd_group;
    wire [3:0] rd_done_mask, rd_anom_mask;

    race_timer #(.CLEAR_US(CLEAR_US)) dut (
        .clk(clk), .rst(rst), .tick(tick), .start(start), .beams(beams),
        .cal_ref_valid(calv), .cal_ref_group(calg), .cal_ref_lane(callane),
        .cal_ref_lo(callo), .cal_ref_hi(calhi),
        .csr_we(csr_we), .csr_addr(csr_addr), .csr_wdata(csr_wdata),
        .csr_rdata(csr_rdata), .rd_ack(rd_ack),
        .rd_valid(rd_valid), .rd_slot(rd_slot), .rd_group(rd_group),
        .rd_closed(rd_closed), .rd_complete(rd_complete),
        .rd_uncertain(rd_uncertain), .rd_done_mask(rd_done_mask),
        .rd_anom_mask(rd_anom_mask)
    );

    integer fails = 0;
    integer divcnt = 0;
    reg [1023:0] trace_path;
    integer trace_fd;

    // ------------------------- timebase --------------------------------
    always @(posedge clk) begin
        divcnt <= divcnt + 1;
        if (divcnt == DIV - 1) begin
            divcnt <= 0;
            tick   <= 1'b1;
        end else begin
            tick   <= 1'b0;
        end
    end

    // ------------------------- host mini-driver ------------------------
    task csr_write(input [5:0] a, input [31:0] d);
        begin
            @(negedge clk);
            csr_addr = a; csr_wdata = d; csr_we = 1'b1;
            @(negedge clk);
            csr_we = 1'b0;
        end
    endtask

    task csr_read(input [5:0] a, output [31:0] d);
        begin
            @(negedge clk);
            csr_addr = a; csr_we = 1'b0;
            @(posedge clk); #0.5;
            d = csr_rdata;
        end
    endtask

    // Select and acknowledge one bank.  0=live, 1=newest snapshot, 2=older.
    task read_ack(input [1:0] bank);
        begin
            csr_write(6'h08, {30'd0, bank});
            csr_write(6'h0E, 32'd1);
            @(posedge clk);
            @(negedge clk);
        end
    endtask

    // Read all fields of a bank without acknowledging it (evidence import).
    task snapshot_bank(input [1:0] bank, input [15:0] grp);
        begin
            export_round(bank, grp);
        end
    endtask

    task set_cfg(input [15:0] grp, input [3:0] mask, input [31:0] win_us);
        begin
            csr_write(6'h02, {16'd0, grp});
            csr_write(6'h03, {28'd0, mask});
            csr_write(6'h04, win_us);
        end
    endtask

    // Calibration table entry: id 0..3, low/high propagation in microseconds.
    // Board layout: [0] enable, [10:8] delay lo, [14:12] delay hi.
    task set_cal(input [1:0] id, input en, input [2:0] lo, input [2:0] hi);
        begin
            csr_write(6'h06, {30'd0, id});
            csr_write(6'h07, {17'd0, hi, 1'b0, lo, 7'd0, en});
        end
    endtask

    // Lane calibration selectors are packed into one word; keep a shadow so
    // a single lane can be changed without disturbing the others.
    reg [2:0] lane_sel_shadow [0:3];
    task set_lane_cal(input [1:0] lane, input [1:0] id);
        begin
            lane_sel_shadow[lane] = {1'b0, id};
            csr_write(6'h05, {20'd0, lane_sel_shadow[3], lane_sel_shadow[2],
                              lane_sel_shadow[1], lane_sel_shadow[0]});
        end
    endtask

    // ------------------------- stimulus --------------------------------
    // Wait for a whole number of timebase ticks.
    task wait_ticks(input integer n);
        integer k;
        begin
            for (k = 0; k < n; k = k + 1) @(posedge tick);
        end
    endtask

    // Assert start for a couple of board clocks, then release.
    task pulse_start; begin
        @(negedge clk); start = 1'b1;
        repeat (2) @(negedge clk);
        start = 1'b0;
    end endtask

    task beam_rise(input integer lane); begin
        beams[lane] = 1'b1;
    end endtask

    task beam_fall(input integer lane); begin
        beams[lane] = 1'b0;
    end endtask

    // A reference pulse has to be longer than the two-stage synchroniser,
    // otherwise it never reaches the edge detector.
    task cal_pulse(input [15:0] grp, input [1:0] lane,
                   input [2:0] lo, input [2:0] hi);
        begin
            @(negedge clk); calg = grp; callane = lane; callo = lo; calhi = hi;
            calv = 1'b1;
            repeat (5) @(negedge clk);
            calv = 1'b0;
            repeat (2) @(negedge clk);
        end
    endtask

    task init;
        begin
            rst = 1;
            repeat (4) @(negedge clk);
            rst = 0;
            csr_write(6'h30, COUNTER_START);
            // defaults: cal 0 = short line (0..0), cal 1 = long line (0..7)
            set_cal(2'd0, 1'b1, 3'd0, 3'd0);
            set_cal(2'd1, 1'b1, 3'd0, 3'd7);
            set_cal(2'd2, 1'b0, 3'd0, 3'd0);
            set_cal(2'd3, 1'b0, 3'd0, 3'd0);
            set_lane_cal(2'd0, 2'd0);
            set_lane_cal(2'd1, 2'd0);
            set_lane_cal(2'd2, 2'd0);
            set_lane_cal(2'd3, 2'd0);
        end
    endtask

    // Record the visible state of every bank into a compact text trace, one
    // line per lane, then a round line.  Format matches sim/host.py.
    task export_round(input [1:0] bank, input [15:0] grp);
        reg [31:0] meta, pos, flags, info, raw, close_tick, win, starttick;
        integer    lane;
        begin
            csr_write(6'h08, {30'd0, bank});
            csr_read(6'h09, meta);
            csr_read(6'h0A, win);
            csr_read(6'h0B, starttick);
            csr_read(6'h0C, close_tick);
            for (lane = 0; lane < 4; lane = lane + 1) begin
                csr_write(6'h0D, {30'd0, lane});
                csr_read(6'h10, raw);
                csr_read(6'h11, pos);
                csr_read(6'h12, flags);
                csr_read(6'h13, info);
                if (flags[0] || flags[1] || flags[2]) begin
                    if (trace_fd) $fdisplay(trace_fd,
                        "01 %04x %1x %08x %1x %1x %1x %1x %1x %1x %1x %06x",
                        grp, lane, raw, info[2:0], info[5:3], info[8:6],
                        flags[1], flags[2], pos[31:29], pos[28:26],
                        pos[25:0]);
                end
            end
            if (trace_fd) $fdisplay(trace_fd,
                "04 %04x 0 %08x %08x %08x %1x %1x %1x %1x %1x %1x",
                grp, starttick, close_tick, win, meta[14], meta[7:4],
                meta[17], meta[18], meta[19], 1'b1);
        end
    endtask

    // ------------------------- checks ---------------------------------
    task fail(input [1023:0] msg);
        begin
            fails = fails + 1;
            $display("FAIL: %0s", msg);
            if (fails >= MAX_FAIL) begin
                $display("too many failures, aborting");
                $finish_and_return(1);
            end
        end
    endtask

    task expect_eq(input [63:0] got, input [63:0] want, input [1023:0] msg);
        begin
            if (got !== want) begin
                $display("FAIL: %0s got=%0d want=%0d", msg, got, want);
                fails = fails + 1;
                if (fails >= MAX_FAIL) $finish_and_return(1);
            end
        end
    endtask

    // Convenience queries used by scenarios.
    reg [31:0] q_meta, q_pos [0:3], q_flags [0:3], q_info [0:3];
    reg [31:0] q_raw [0:3];
    reg [15:0] q_grp;
    task read_lane(input [1:0] lane);
        begin
            csr_write(6'h0D, {30'd0, lane});
            csr_read(6'h10, q_raw[lane]);
            csr_read(6'h11, q_pos[lane]);
            csr_read(6'h12, q_flags[lane]);
            csr_read(6'h13, q_info[lane]);
        end
    endtask

    // Read back both lanes of a bank into the q_* arrays in one burst, so a
    // scenario never compares lane data from two different selections.
    task read_bank(input [1:0] bank);
        begin
            csr_write(6'h08, {30'd0, bank});
            read_lane(0);
            read_lane(1);
        end
    endtask
    task read_meta(input [1:0] bank);
        begin
            csr_write(6'h08, {30'd0, bank});
            csr_read(6'h09, q_meta);
            q_grp = rd_group;
        end
    endtask
    task read_counter(output [31:0] v);
        begin
            csr_read(6'h01, v);
        end
    endtask

    `include "sim/scenarios.vh"

    initial begin
        trace_fd = 0;
        if ($test$plusargs("VCD")) begin
            $dumpfile("build/race.vcd");
            $dumpvars(0, tb_race);
        end
        if ($value$plusargs("TRACE=%s", trace_path)) begin
            trace_fd = $fopen(trace_path, "w");
        end
        run_scenario;
        if (fails == 0) $display("PASS scenario=%0s", scenario_name);
        else            $display("FAILS=%0d scenario=%0s", fails, scenario_name);
        if (trace_fd) $fclose(trace_fd);
        $finish;
    end
endmodule
