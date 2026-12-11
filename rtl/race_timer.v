`timescale 1ns/1ps
// ============================================================================
// race_timer - four-lane stopwatch for a community fun-run timing board.
//
// Timebase: one board-wide 1 MHz tick (a one-clock pulse supplied by the
// board).  Every asynchronous start / beam input is sampled on a tick edge,
// so a captured edge is at most two ticks away from the physical edge
// (one tick quantisation plus the synchroniser latency).
//
// Round model
//   - The host configures group number, lane mask and window length, then
//     pulses `start`.  A start is accepted only when no group is active or
//     the active group has reached its window deadline / completed.
//   - Every lane may contribute exactly one raw finish edge per group.  Any
//     further edges in that cluster are aggregated (anomaly), never turned
//     into a second result.
//   - A beam line has to stay low for CLEAR_TICKS (the public 50 ms quiet
//     window) before a new rising edge is accepted as a fresh cluster.  A
//     lane that is still sitting in an old cluster is therefore withheld from
//     a following group until it recovers; the other, idle lanes join the
//     new group immediately.
//
// Evidence model
//   - live group + two committed snapshots = three rounds of evidence.
//     Raw first edges, the applicable calibration id, the applied delay
//     interval and the aggregate anomaly flag are kept per lane.  This is
//     12 lane records + 3 round records, well below the 32-record budget.
//   - Committing a round never rewrites an older snapshot.  A calibration
//     reference is only accepted for the live group, inside 64 clocks of its
//     first finish edge; anything else is rejected and counted.
// ============================================================================
module race_timer #(
    parameter integer CLK_REF_WINDOW = 64,     // clocks after first finish edge
    parameter [31:0]  CLEAR_US       = 32'd50_000, // public quiet window
    parameter [31:0]  PULSE_US       = 32'd5_000   // widest accepted cluster
)(
    input  wire        clk,
    input  wire        rst,          // synchronous, active high

    input  wire        tick,         // 1 MHz board timebase, one-clk pulse
    input  wire        start,        // public valid-start input
    input  wire [3:0]  beams,        // photoelectric lane levels

    // calibration observation channel (same board timebase)
    input  wire        cal_ref_valid,
    input  wire [15:0] cal_ref_group,
    input  wire [1:0]  cal_ref_lane,
    input  wire [2:0]  cal_ref_lo,   // propagation delay interval, microseconds
    input  wire [2:0]  cal_ref_hi,

    // host command / query port
    input  wire        csr_we,
    input  wire [5:0]  csr_addr,
    input  wire [31:0] csr_wdata,
    output reg  [31:0] csr_rdata,

    // explicit read-back handshake for the selected bank
    input  wire        rd_ack,

    output wire        rd_valid,
    output wire [1:0]  rd_slot,       // 0=live, 1=newest snapshot, 2=older
    output wire [15:0] rd_group,
    output wire        rd_closed,
    output wire        rd_complete,
    output wire        rd_uncertain,
    output wire [3:0]  rd_done_mask,
    output wire [3:0]  rd_anom_mask
);

    // ------------------------------------------------------------------
    // Constants
    // ------------------------------------------------------------------
    localparam [31:0] MAX_WIN      = 32'd30_000_000; // 30 s, hard limit
    localparam [31:0] CLEAR_TICKS  = CLEAR_US;      // public quiet window
    localparam [31:0] OFFSET       = 32'd1_000_000;  // keeps corrected times +ve
    localparam [31:0] MAGIC        = 32'h52544331;   // "RTC1"

    // ------------------------------------------------------------------
    // Synchronisers
    // ------------------------------------------------------------------
    reg tick_s1, tick_s2, tick_s3;
    reg start_s1, start_s2, start_s3;
    reg [3:0] beam_s1, beam_s2;
    reg calv_s1, calv_s2, calv_s3;

    always @(posedge clk) begin
        tick_s1  <= tick;
        tick_s2  <= tick_s1;
        tick_s3  <= tick_s2;
        start_s1 <= start;
        start_s2 <= start_s1;
        start_s3 <= start_s2;
        beam_s1  <= beams;
        beam_s2  <= beam_s1;
        calv_s1  <= cal_ref_valid;
        calv_s2  <= calv_s1;
        calv_s3  <= calv_s2;
    end

    wire tick_ev  = tick_s2 & ~tick_s3;
    wire start_ev = start_s2 & ~start_s3;
    reg  start_seen;   // a start edge seen since the last timebase tick
    wire calv_ev  = calv_s2 & ~calv_s3;

    // ------------------------------------------------------------------
    // Host configuration / calibration table
    // ------------------------------------------------------------------
    reg [15:0] cfg_group;
    reg [3:0]  cfg_mask;
    reg [31:0] cfg_win;

    reg [2:0]  cal_lo    [0:3];
    reg [2:0]  cal_hi    [0:3];
    reg [3:0]  cal_valid;
    reg [1:0]  cal_idx_wr;
    reg [2:0]  lane_cal_sel [0:3];

    reg [1:0]  sel_bank;
    reg [1:0]  sel_lane;

    // ------------------------------------------------------------------
    // Free running 1 MHz timebase
    // ------------------------------------------------------------------
    reg [31:0] tick_count;

    // ------------------------------------------------------------------
    // Physical line tracking (independent of the round in progress)
    // ------------------------------------------------------------------
    reg [3:0]  ph_high;
    reg [3:0]  ph_armed;               // a rise now starts a fresh cluster
    reg [31:0] ph_low_start [0:3];
    reg [31:0] ph_rise_tick [0:3];
    reg [3:0]  ph_wide;

    // ------------------------------------------------------------------
    // Live (current) group
    // ------------------------------------------------------------------
    reg        lv_valid, lv_closed, lv_complete, lv_acked;
    reg [15:0] lv_group;
    reg [3:0]  lv_mask;
    reg [31:0] lv_win;
    reg [31:0] lv_start_tick;
    reg [31:0] lv_anom_tick;
    reg [3:0]  lv_done, lv_live, lv_ref_used, lv_anom_mask, lv_cal_ok;
    reg [3:0]  lv_withheld;            // old cluster still owning the line
    reg [31:0] lv_raw [0:3];
    reg [2:0]  lv_lo  [0:3];
    reg [2:0]  lv_hi  [0:3];
    reg [2:0]  lv_calid [0:3];
    reg        lv_trig_done;
    reg [6:0]  ref_win;                // clocks left for reference observations

    // ------------------------------------------------------------------
    // Two committed snapshots.  slot 0 = newest, slot 1 = older.
    // Lane storage is flattened: index {slot, lane} -> 2*4 entries.
    // ------------------------------------------------------------------
    reg [31:0] sn_raw     [0:7];
    reg [31:0] sn_R       [0:7];
    reg [2:0]  sn_P       [0:7];
    reg [2:0]  sn_status  [0:7];
    reg [2:0]  sn_calid   [0:7];
    reg [2:0]  sn_lo      [0:7];
    reg [2:0]  sn_hi      [0:7];
    reg [3:0]  sn_done       [0:1];
    reg [3:0]  sn_live       [0:1];
    reg [3:0]  sn_ref_used   [0:1];
    reg [3:0]  sn_anom       [0:1];
    reg [3:0]  sn_cal_ok     [0:1];

    reg [15:0] sn_group      [0:1];
    reg [3:0]  sn_mask       [0:1];
    reg [3:0]  sn_anom_mask  [0:1];
    reg [31:0] sn_win        [0:1];
    reg [31:0] sn_start_tick [0:1];
    reg [31:0] sn_anom_tick  [0:1];
    reg        sn_valid      [0:1];
    reg        sn_closed     [0:1];
    reg        sn_complete   [0:1];
    reg        sn_acked      [0:1];
    reg        sn_superseded [0:1];
    reg        sn_unc_cal    [0:1];
    reg        sn_unc_ovl    [0:1];
    reg        sn_unc_live   [0:1];
    reg        sn_any_fin    [0:1];

    // ------------------------------------------------------------------
    // Counters (audit, not evidence records)
    // ------------------------------------------------------------------
    reg [31:0] cnt_start_acc;
    reg [31:0] cnt_start_busy;
    reg [31:0] cnt_start_cfg;
    reg [31:0] cnt_ev_drop;
    reg [31:0] cnt_ref_acc;
    reg [31:0] cnt_ref_rej_group;
    reg [31:0] cnt_ref_rej_late;
    reg [31:0] cnt_ref_rej_lane;
    reg [31:0] cnt_ref_rej_dup;
    reg [31:0] cnt_ref_rej_closed;
    reg [31:0] cnt_ref_rej_ambig;
    reg [31:0] cnt_tail [0:3];
    reg [31:0] cnt_jit  [0:3];
    reg [31:0] cnt_wide [0:3];

    // ------------------------------------------------------------------
    // Derived lane position (combinational, over the live group)
    //   corrected finish interval = raw_elapsed - propagation delay
    //   rel_lo uses the high delay, rel_hi uses the low delay.
    // ------------------------------------------------------------------
    reg [25:0] w_R      [0:3];
    reg [2:0]  w_P      [0:3];
    reg [2:0]  w_status [0:3];
    reg        w_unc_cal, w_unc_ovl, w_unc_live, w_any_fin;
    wire ok0 = lv_done[0] && lv_mask[0] && lv_cal_ok[0];
    wire ok1 = lv_done[1] && lv_mask[1] && lv_cal_ok[1];
    wire ok2 = lv_done[2] && lv_mask[2] && lv_cal_ok[2];
    wire ok3 = lv_done[3] && lv_mask[3] && lv_cal_ok[3];

    // Explicit per-lane comparators (4 lanes, 6 pairs) keep the design free
    // of inferred latches.  R is the corrected elapsed time in microseconds;
    // P is the number of lanes proven strictly faster.
    wire [31:0] el0 = lv_raw[0] - lv_start_tick;
    wire [31:0] el1 = lv_raw[1] - lv_start_tick;
    wire [31:0] el2 = lv_raw[2] - lv_start_tick;
    wire [31:0] el3 = lv_raw[3] - lv_start_tick;

    // Interval in the domain of the raw finish tick.  el is small, so the
    // subtraction must not put a larger delay "ahead" of a later edge.
    wire [31:0] rlo_t0 = (el0 > {29'd0, lv_hi[0]}) ? el0 - {29'd0, lv_hi[0]} : 32'd0;
    wire [31:0] rlo_t1 = (el1 > {29'd0, lv_hi[1]}) ? el1 - {29'd0, lv_hi[1]} : 32'd0;
    wire [31:0] rlo_t2 = (el2 > {29'd0, lv_hi[2]}) ? el2 - {29'd0, lv_hi[2]} : 32'd0;
    wire [31:0] rlo_t3 = (el3 > {29'd0, lv_hi[3]}) ? el3 - {29'd0, lv_hi[3]} : 32'd0;
    wire [31:0] rhi_t0 = el0;   // early end of the interval (delay = lo)
    wire [31:0] rhi_t1 = el1;
    wire [31:0] rhi_t2 = el2;
    wire [31:0] rhi_t3 = el3;

    wire [31:0] rlo0 = rlo_t0 + OFFSET;
    wire [31:0] rlo1 = rlo_t1 + OFFSET;
    wire [31:0] rlo2 = rlo_t2 + OFFSET;
    wire [31:0] rlo3 = rlo_t3 + OFFSET;
    wire [31:0] rhi0 = rhi_t0 + OFFSET;
    wire [31:0] rhi1 = rhi_t1 + OFFSET;
    wire [31:0] rhi2 = rhi_t2 + OFFSET;
    wire [31:0] rhi3 = rhi_t3 + OFFSET;

    // beat_ij: lane i's whole corrected interval ends before lane j's begins.
    // Both lanes have to be finished and calibrated for a proof.
    wire p01 = ok0 && ok1 && (rhi0 < rlo1);
    wire p10 = ok0 && ok1 && (rhi1 < rlo0);
    wire p02 = ok0 && ok2 && (rhi0 < rlo2);
    wire p20 = ok0 && ok2 && (rhi2 < rlo0);
    wire p03 = ok0 && ok3 && (rhi0 < rlo3);
    wire p30 = ok0 && ok3 && (rhi3 < rlo0);
    wire p12 = ok1 && ok2 && (rhi1 < rlo2);
    wire p21 = ok1 && ok2 && (rhi2 < rlo1);
    wire p13 = ok1 && ok3 && (rhi1 < rlo3);
    wire p31 = ok1 && ok3 && (rhi3 < rlo1);
    wire p23 = ok2 && ok3 && (rhi2 < rlo3);
    wire p32 = ok2 && ok3 && (rhi3 < rlo2);
    // interval overlap (neither order proven)
    wire v01 = ok0 && ok1 && !p01 && !p10;
    wire v02 = ok0 && ok2 && !p02 && !p20;
    wire v03 = ok0 && ok3 && !p03 && !p30;
    wire v12 = ok1 && ok2 && !p12 && !p21;
    wire v13 = ok1 && ok3 && !p13 && !p31;
    wire v23 = ok2 && ok3 && !p23 && !p32;

    // P counts the lanes PROVEN to be faster than this lane, so 0 is first.
    wire [2:0] pc0 = {2'd0, p10} + {2'd0, p20} + {2'd0, p30};
    wire [2:0] pc1 = {2'd0, p01} + {2'd0, p21} + {2'd0, p31};
    wire [2:0] pc2 = {2'd0, p02} + {2'd0, p12} + {2'd0, p32};
    wire [2:0] pc3 = {2'd0, p03} + {2'd0, p13} + {2'd0, p23};

    wire o0 = v01 | v02 | v03;
    wire o1 = v01 | v12 | v13;
    wire o2 = v02 | v12 | v23;
    wire o3 = v03 | v13 | v23;

    wire [25:0] c0 = (rlo0[25:0] + rhi0[25:0]) >> 1;
    wire [25:0] c1 = (rlo1[25:0] + rhi1[25:0]) >> 1;
    wire [25:0] c2 = (rlo2[25:0] + rhi2[25:0]) >> 1;
    wire [25:0] c3 = (rlo3[25:0] + rhi3[25:0]) >> 1;

    always @* begin : lane_comb
        w_P[0] = pc0; w_P[1] = pc1; w_P[2] = pc2; w_P[3] = pc3;
        // Centres below the offset (delay longer than elapsed) saturate to
        // zero; they are still ordered by their intervals.
        w_R[0] = (c0 > OFFSET[25:0]) ? c0 - OFFSET[25:0] : 26'd0;
        w_R[1] = (c1 > OFFSET[25:0]) ? c1 - OFFSET[25:0] : 26'd0;
        w_R[2] = (c2 > OFFSET[25:0]) ? c2 - OFFSET[25:0] : 26'd0;
        w_R[3] = (c3 > OFFSET[25:0]) ? c3 - OFFSET[25:0] : 26'd0;

        w_status[0] = !lv_cal_ok[0] ? 3'd7 : o0 ? 3'd1 : 3'd0;
        w_status[1] = !lv_cal_ok[1] ? 3'd7 : o1 ? 3'd1 : 3'd0;
        w_status[2] = !lv_cal_ok[2] ? 3'd7 : o2 ? 3'd1 : 3'd0;
        w_status[3] = !lv_cal_ok[3] ? 3'd7 : o3 ? 3'd1 : 3'd0;
        w_unc_cal  = (lv_done[0] && lv_mask[0] && !lv_cal_ok[0]) ||
                     (lv_done[1] && lv_mask[1] && !lv_cal_ok[1]) ||
                     (lv_done[2] && lv_mask[2] && !lv_cal_ok[2]) ||
                     (lv_done[3] && lv_mask[3] && !lv_cal_ok[3]);
        w_unc_ovl  = (o0 && lv_done[0] && lv_mask[0]) ||
                     (o1 && lv_done[1] && lv_mask[1]) ||
                     (o2 && lv_done[2] && lv_mask[2]) ||
                     (o3 && lv_done[3] && lv_mask[3]);
        w_any_fin  = |(lv_done & lv_mask);
        w_unc_live = |(lv_live & lv_mask);
    end

    // A line that is high and has not recovered is still tied up by a
    // cluster.  Such a line is an aggregate anomaly for the round that owns
    // the cluster and is withheld from the next round until it recovers.

    wire [3:0] busy_now  = beams_now & ~ph_armed;
    wire [3:0] anom_next = lv_anom_mask | busy_now;

    // ------------------------------------------------------------------
    // Helpers
    // ------------------------------------------------------------------
    function [31:0] clamp_win;
        input [31:0] v;
        begin
            if (v == 32'd0)          clamp_win = 32'd1;
            else if (v > MAX_WIN)    clamp_win = MAX_WIN;
            else                     clamp_win = v;
        end
    endfunction

    // Pack the live group into snapshot slot 0, shifting slot 0 to slot 1.
    task commit_live;
        integer k;
        begin
            if (sn_valid[0]) begin
                if (sn_valid[1] && !sn_acked[1] && !sn_superseded[1])
                    cnt_ev_drop <= cnt_ev_drop + 32'd1;
                sn_valid[1]      <= 1'b1;
                sn_group[1]      <= sn_group[0];
                sn_mask[1]       <= sn_mask[0];
                sn_anom_mask[1]  <= sn_anom_mask[0];
                sn_win[1]        <= sn_win[0];
                sn_start_tick[1] <= sn_start_tick[0];
                sn_anom_tick[1]  <= sn_anom_tick[0];
                sn_closed[1]     <= sn_closed[0];
                sn_complete[1]   <= sn_complete[0];
                sn_acked[1]      <= sn_acked[0];
                sn_superseded[1] <= sn_superseded[0];
                sn_unc_cal[1]    <= sn_unc_cal[0];
                sn_unc_ovl[1]    <= sn_unc_ovl[0];
                sn_unc_live[1]   <= sn_unc_live[0];
                sn_any_fin[1]    <= sn_any_fin[0];
                sn_done[1]       <= sn_done[0];
                sn_live[1]       <= sn_live[0];
                sn_ref_used[1]   <= sn_ref_used[0];
                sn_anom[1]       <= sn_anom[0];
                sn_cal_ok[1]     <= sn_cal_ok[0];
                for (k = 0; k < 4; k = k + 1) begin
                    sn_raw[4+k]     <= sn_raw[k];
                    sn_R[4+k]       <= sn_R[k];
                    sn_P[4+k]       <= sn_P[k];
                    sn_status[4+k]  <= sn_status[k];
                    sn_calid[4+k]   <= sn_calid[k];
                    sn_lo[4+k]      <= sn_lo[k];
                    sn_hi[4+k]      <= sn_hi[k];
                end
            end
            sn_valid[0]      <= 1'b1;
            sn_group[0]      <= lv_group;
            sn_mask[0]       <= lv_mask;
            sn_anom_mask[0]  <= lv_anom_mask | lv_live;
            sn_win[0]        <= lv_win;
            sn_start_tick[0] <= lv_start_tick;
            sn_anom_tick[0]  <= lv_anom_tick;
            sn_closed[0]     <= lv_closed;
            sn_complete[0]   <= lv_complete;
            sn_acked[0]      <= lv_acked;
            sn_superseded[0] <= 1'b0;
            sn_unc_cal[0]    <= w_unc_cal;
            sn_unc_ovl[0]    <= w_unc_ovl;
            sn_unc_live[0]   <= w_unc_live;
            sn_any_fin[0]    <= w_any_fin;
            sn_done[0]       <= lv_done;
            sn_live[0]       <= lv_live;
            sn_ref_used[0]   <= lv_ref_used;
            sn_anom[0]       <= lv_anom_mask | busy_now;
            sn_cal_ok[0]     <= lv_cal_ok;
            for (k = 0; k < 4; k = k + 1) begin
                sn_raw[k]    <= lv_raw[k];
                sn_R[k]      <= w_R[k];
                sn_P[k]      <= w_P[k];
                sn_status[k] <= w_status[k];
                sn_calid[k]  <= lv_calid[k];
                sn_lo[k]     <= lv_lo[k];
                sn_hi[k]     <= lv_hi[k];
            end
        end
    endtask

    // ------------------------------------------------------------------
    // Main sequential logic
    // ------------------------------------------------------------------
    reg [3:0]  done_next;
    reg        ack_pulse;
    reg        start_now;       // a start is being consumed on this tick
    reg [3:0]  beams_now;       // synchronised beam levels for this tick
    integer    i;

    always @(posedge clk) begin
        if (rst) begin
            tick_count     <= 32'd0;
            cfg_group      <= 16'd0;
            cfg_mask       <= 4'hF;
            cfg_win        <= MAX_WIN;
            cal_idx_wr     <= 2'd0;
            sel_bank       <= 2'd0;
            sel_lane       <= 2'd0;
            cal_valid      <= 4'b0011;      // entries 0 and 1 calibrated
            cnt_start_acc  <= 32'd0;
            cnt_start_busy <= 32'd0;
            cnt_start_cfg  <= 32'd0;
            cnt_ev_drop    <= 32'd0;
            cnt_ref_acc    <= 32'd0;
            cnt_ref_rej_group <= 32'd0;
            cnt_ref_rej_late  <= 32'd0;
            cnt_ref_rej_lane  <= 32'd0;
            cnt_ref_rej_dup   <= 32'd0;
            cnt_ref_rej_closed<= 32'd0;
            cnt_ref_rej_ambig <= 32'd0;

            lv_valid      <= 1'b0;
            lv_closed     <= 1'b0;
            lv_complete   <= 1'b0;
            lv_acked      <= 1'b0;
            lv_group      <= 16'd0;
            lv_mask       <= 4'd0;
            lv_win        <= MAX_WIN;
            lv_start_tick <= 32'd0;
            lv_anom_tick  <= 32'd0;
            lv_done       <= 4'd0;
            lv_live       <= 4'd0;
            lv_ref_used   <= 4'd0;
            lv_anom_mask  <= 4'd0;
            lv_withheld   <= 4'd0;
            lv_cal_ok     <= 4'd0;
            lv_trig_done  <= 1'b0;
            ref_win       <= 7'd0;

            ph_high       <= 4'd0;
            ph_wide       <= 4'd0;
            ph_armed      <= 4'hF;          // assume idle lines at reset
            start_seen    <= 1'b0;

            sn_valid[0]      <= 1'b0;
            sn_valid[1]      <= 1'b0;
            sn_acked[0]      <= 1'b0;
            sn_acked[1]      <= 1'b0;
            sn_superseded[0] <= 1'b0;
            sn_superseded[1] <= 1'b0;
            sn_done[0]       <= 4'd0;
            sn_done[1]       <= 4'd0;
            sn_live[0]       <= 4'd0;
            sn_live[1]       <= 4'd0;
            sn_ref_used[0]   <= 4'd0;
            sn_ref_used[1]   <= 4'd0;
            sn_anom[0]       <= 4'd0;
            sn_anom[1]       <= 4'd0;
            sn_cal_ok[0]     <= 4'd0;
            sn_cal_ok[1]     <= 4'd0;
            sn_unc_cal[0]    <= 1'b0;
            sn_unc_cal[1]    <= 1'b0;
            sn_unc_ovl[0]    <= 1'b0;
            sn_unc_ovl[1]    <= 1'b0;
            sn_unc_live[0]   <= 1'b0;
            sn_unc_live[1]   <= 1'b0;
            sn_any_fin[0]    <= 1'b0;
            sn_any_fin[1]    <= 1'b0;

            for (i = 0; i < 4; i = i + 1) begin
                lv_raw[i]       <= 32'd0;
                lv_lo[i]        <= 3'd0;
                lv_hi[i]        <= 3'd0;
                lv_calid[i]     <= 3'd0;
                cal_lo[i]       <= 3'd0;
                cal_hi[i]       <= (i == 1) ? 3'd7 : 3'd0;
                lane_cal_sel[i] <= 3'd0;
                ph_low_start[i] <= 32'd0;
                ph_rise_tick[i] <= 32'd0;
                cnt_tail[i]     <= 32'd0;
                cnt_jit[i]      <= 32'd0;
                cnt_wide[i]     <= 32'd0;
                sn_raw[i]       <= 32'd0;
                sn_R[i]         <= 32'd0;
                sn_P[i]         <= 3'd0;
                sn_status[i]    <= 3'd0;
                sn_calid[i]     <= 3'd0;
                sn_lo[i]        <= 3'd0;
                sn_hi[i]        <= 3'd0;
                sn_raw[4+i]     <= 32'd0;
                sn_R[4+i]       <= 32'd0;
                sn_P[4+i]       <= 3'd0;
                sn_status[4+i]  <= 3'd0;
                sn_calid[4+i]   <= 3'd0;
                sn_lo[4+i]      <= 3'd0;
                sn_hi[4+i]      <= 3'd0;
            end
        end else begin
            // ----------------------------------------------------------
            // Reference window and host writes
            // ----------------------------------------------------------
            // The observation window opens only on the finish itself and
            // counts board clocks from that finish.
            if (ref_win != 7'd0) ref_win <= ref_win - 7'd1;

            // A start pulse may be shorter or longer than a tick; latch it and
            // consume it at the next timebase edge.
            if (start_ev) start_seen <= 1'b1;

            ack_pulse = 1'b0;
            if (csr_we) begin
                case (csr_addr)
                    6'h02: cfg_group <= csr_wdata[15:0];
                    6'h03: cfg_mask  <= csr_wdata[3:0];
                    6'h04: cfg_win   <= clamp_win(csr_wdata);
                    6'h05: begin
                        lane_cal_sel[0] <= csr_wdata[2:0];
                        lane_cal_sel[1] <= csr_wdata[5:3];
                        lane_cal_sel[2] <= csr_wdata[8:6];
                        lane_cal_sel[3] <= csr_wdata[11:9];
                    end
                    6'h06: cal_idx_wr <= csr_wdata[1:0];
                    6'h07: begin
                        cal_valid[cal_idx_wr] <= csr_wdata[0];
                        cal_lo[cal_idx_wr]    <= csr_wdata[10:8];
                        cal_hi[cal_idx_wr]    <= csr_wdata[14:12];
                    end
                    6'h08: sel_bank <= csr_wdata[1:0];
                    6'h0D: sel_lane <= csr_wdata[1:0];
                    6'h0E: ack_pulse = 1'b1;
                    6'h30: tick_count <= csr_wdata;
                    default: ;
                endcase
            end
            if (rd_ack) ack_pulse = 1'b1;
            if (ack_pulse) begin
                if (sel_bank == 2'd0)
                    lv_acked <= 1'b1;
                else if (sel_bank == 2'd1)
                    sn_acked[0] <= 1'b1;
                else if (sel_bank == 2'd2)
                    sn_acked[1] <= 1'b1;
            end

            // ----------------------------------------------------------
            // Calibration reference observation
            // ----------------------------------------------------------
            if (calv_ev) begin
                if (!lv_valid) begin
                    cnt_ref_rej_closed <= cnt_ref_rej_closed + 32'd1;
                end else if (cal_ref_group != lv_group) begin
                    cnt_ref_rej_group <= cnt_ref_rej_group + 32'd1;
                end else if ((sn_valid[0] && (sn_group[0] == cal_ref_group)) ||
                             (sn_valid[1] && (sn_group[1] == cal_ref_group))) begin
                    // same group id already published: never rewrite it
                    cnt_ref_rej_ambig <= cnt_ref_rej_ambig + 32'd1;
                end else if (!lv_mask[cal_ref_lane] || !lv_done[cal_ref_lane]) begin
                    cnt_ref_rej_lane <= cnt_ref_rej_lane + 32'd1;
                end else if (ref_win == 7'd0) begin
                    cnt_ref_rej_late <= cnt_ref_rej_late + 32'd1;
                end else if (lv_ref_used[cal_ref_lane]) begin
                    cnt_ref_rej_dup <= cnt_ref_rej_dup + 32'd1;
                end else begin
                    lv_lo[cal_ref_lane]      <= cal_ref_lo;
                    lv_hi[cal_ref_lane]      <= cal_ref_hi;
                    lv_ref_used[cal_ref_lane]<= 1'b1;
                    lv_cal_ok[cal_ref_lane]  <= 1'b1;
                    cnt_ref_acc <= cnt_ref_acc + 32'd1;
                end
            end

            // ----------------------------------------------------------
            // 1 MHz tick: deadline, start, beam sampling
            // ----------------------------------------------------------
            if (tick_ev) begin
                beams_now = beam_s2;
                // current group state before this tick's start handling
                if (lv_valid && !lv_closed) begin
                    if ((tick_count - lv_start_tick) >= lv_win) begin
                        lv_closed    <= 1'b1;
                        // A line that is still high at the deadline is an
                        // uncleared cluster, not a clean finish.
                        lv_anom_mask <= anom_next;
                        if (|anom_next) lv_anom_tick <= tick_count;
                    end
                end

                // ---- start ------------------------------------------
                // A start consumed on the same tick as a finish must not
                // disturb that finish; start_now blocks this tick's edges.
                start_now = 1'b0;
                if (start_seen) begin
                    start_seen <= 1'b0;
                    if (!lv_valid || lv_closed) begin
                        if (cfg_mask == 4'd0 || cfg_win == 32'd0) begin
                            cnt_start_cfg <= cnt_start_cfg + 32'd1;
                        end else begin
                            if (lv_valid) commit_live;
                            lv_valid      <= 1'b1;
                            lv_closed     <= 1'b0;
                            lv_complete   <= 1'b0;
                            lv_acked      <= 1'b0;
                            lv_group      <= cfg_group;
                            lv_mask       <= cfg_mask;
                            lv_win        <= clamp_win(cfg_win);
                            lv_start_tick <= tick_count;
                            lv_anom_tick  <= 32'd0;
                            lv_done       <= 4'd0;
                            lv_raw[0]     <= 32'd0;
                            lv_raw[1]     <= 32'd0;
                            lv_raw[2]     <= 32'd0;
                            lv_raw[3]     <= 32'd0;
                            lv_lo[0]      <= 3'd0;
                            lv_lo[1]      <= 3'd0;
                            lv_lo[2]      <= 3'd0;
                            lv_lo[3]      <= 3'd0;
                            lv_hi[0]      <= 3'd0;
                            lv_hi[1]      <= 3'd0;
                            lv_hi[2]      <= 3'd0;
                            lv_hi[3]      <= 3'd0;
                            lv_calid[0]   <= 3'd0;
                            lv_calid[1]   <= 3'd0;
                            lv_calid[2]   <= 3'd0;
                            lv_calid[3]   <= 3'd0;
                            lv_live       <= 4'd0;
                            lv_ref_used   <= 4'd0;
                            lv_anom_mask  <= 4'd0;
                            lv_withheld   <= busy_now;
                            lv_cal_ok     <= 4'd0;
                            lv_trig_done  <= 1'b0;
                            ref_win       <= 7'd0;
                            cnt_start_acc <= cnt_start_acc + 32'd1;
                            start_now = 1'b1;
                        end
                    end else begin
                        cnt_start_busy <= cnt_start_busy + 32'd1;
                    end
                end

                // ---- beams ------------------------------------------
                // An edge sampled on the same tick as an accepted start
                // belongs to the new group and is ignored; a start into a
                // busy group leaves the old group's edges intact.
                beams_now = beam_s2;     // common timing base for this tick
                // A start accepted on this tick begins with no finishes.
                done_next = 4'd0;
                if (!start_now) done_next = lv_done;
                // A cluster that stays high past the published maximum is
                // recorded as one aggregate anomaly (not one per tick).  Its
                // first edge remains the lane's raw evidence, but the lane is
                // marked so the host can treat the result as provisional.
                for (i = 0; i < 4; i = i + 1)
                    if (beams_now[i] && !ph_wide[i] &&
                        ((tick_count - ph_rise_tick[i]) > PULSE_US)) begin
                        ph_wide[i]  <= 1'b1;
                        cnt_wide[i] <= cnt_wide[i] + 32'd1;
                        if (lv_valid && lv_mask[i]) begin
                            lv_anom_mask[i] <= 1'b1;
                            lv_anom_tick    <= tick_count;
                        end
                    end
                for (i = 0; i < 4; i = i + 1) begin
                    if (beams_now[i] && !ph_high[i]) begin
                        // rising edge sampled at this tick
                        if (lv_valid && !lv_closed && !start_now &&
                            lv_mask[i] && !lv_done[i]) begin
                            if (ph_armed[i]) begin
                                lv_done[i]      <= 1'b1;
                                lv_live[i]      <= 1'b1;
                                lv_raw[i]       <= tick_count;
                                lv_lo[i]        <= cal_lo[lane_cal_sel[i]];
                                lv_hi[i]        <= cal_hi[lane_cal_sel[i]];
                                lv_calid[i]     <= lane_cal_sel[i];
                                lv_cal_ok[i]    <= cal_valid[lane_cal_sel[i]];
                                done_next[i]    = 1'b1;
                                if (!lv_trig_done)
                                    ref_win <= CLK_REF_WINDOW + 7'd1;
                                lv_trig_done    <= 1'b1;
                                lv_anom_mask[i] <= 1'b0;   // fresh cluster
                            end else begin
                                // tail of an uncleared old cluster
                                cnt_tail[i] <= cnt_tail[i] + 32'd1;
                            end
                        end else if (lv_valid && !lv_closed && !start_now &&
                                     lv_mask[i] && lv_done[i] &&
                                     lv_live[i]) begin
                            // jitter inside the recorded cluster
                            lv_anom_mask[i] <= 1'b1;
                            lv_anom_tick    <= tick_count;
                            cnt_jit[i]      <= cnt_jit[i] + 32'd1;
                        end else begin
                            cnt_tail[i] <= cnt_tail[i] + 32'd1;
                        end
                        ph_high[i]  <= 1'b1;
                        ph_rise_tick[i] <= tick_count;
                        ph_armed[i] <= 1'b0;
                    end
                    if (!beams_now[i]) begin
                        ph_wide[i] <= 1'b0;
                        if (ph_high[i]) begin
                            ph_low_start[i] <= tick_count;
                        end
                        else if (!ph_armed[i] &&
                                 ((tick_count - ph_low_start[i]) >= CLEAR_TICKS)) begin
                            ph_armed[i] <= 1'b1;
                            lv_withheld[i] <= 1'b0;
                            if (lv_valid && lv_mask[i] && lv_done[i])
                                lv_live[i] <= 1'b0;
                        end
                        ph_high[i] <= 1'b0;
                    end
                end

                // group completes as soon as every selected lane has a raw
                if ((done_next | ~lv_mask) == 4'hF) begin
                    if (lv_valid && !lv_closed) begin
                        lv_closed   <= 1'b1;
                        lv_complete <= 1'b1;
                        // A line still high (or not yet recovered) at
                        // completion is an uncleared cluster.
                        lv_anom_mask <= anom_next;
                        if (|anom_next) lv_anom_tick <= tick_count;
                    end
                end

                tick_count <= tick_count + 32'd1;
            end
        end
    end

    // ------------------------------------------------------------------
    // Read-back selection
    // ------------------------------------------------------------------
    reg        q_valid, q_closed, q_complete;
    reg [15:0] q_group;
    reg [3:0]  q_mask, q_done, q_anom;
    reg [31:0] q_win, q_start_tick, q_anom_tick;
    reg        q_acked, q_superseded, q_unc_cal, q_unc_ovl, q_unc_live, q_any_fin;
    reg        q_withheld;
    reg [31:0] q_raw, q_pos, q_flags, q_info;


    always @* begin : read_mux
        q_valid = 1'b0; q_closed = 1'b0; q_complete = 1'b0;
        q_group = 16'd0; q_mask = 4'd0; q_done = 4'd0; q_anom = 4'd0;
        q_win = 32'd0; q_start_tick = 32'd0; q_anom_tick = 32'd0;
        q_acked = 1'b0; q_superseded = 1'b0;
        q_unc_cal = 1'b0; q_unc_ovl = 1'b0; q_unc_live = 1'b0;
        q_any_fin = 1'b0;
        q_withheld = 1'b0;
        q_raw = 32'd0; q_pos = 32'd0; q_flags = 32'd0; q_info = 32'd0;

        if (sel_bank == 2'd0) begin
            q_valid      = lv_valid;
            q_closed     = lv_closed;
            q_complete   = lv_complete;
            q_group      = lv_group;
            q_mask       = lv_mask;
            q_done       = lv_done & lv_mask;
            q_anom       = lv_anom_mask | lv_live;
            q_win        = lv_win;
            q_start_tick = lv_start_tick;
            q_anom_tick  = lv_anom_tick;
            q_acked      = lv_acked;
            q_superseded = 1'b0;
            q_unc_cal    = w_unc_cal;
            q_unc_ovl    = w_unc_ovl;
            q_unc_live   = w_unc_live;
            q_any_fin    = w_any_fin;
            q_withheld   = |lv_withheld;
            q_raw        = lv_raw[sel_lane];
            q_pos        = {{w_status[sel_lane]}, {w_P[sel_lane]},
                            {w_R[sel_lane]}};
            q_flags      = {26'd0, lv_withheld[sel_lane], lv_cal_ok[sel_lane],
                            lv_ref_used[sel_lane], lv_live[sel_lane],
                            lv_anom_mask[sel_lane], lv_done[sel_lane]};
            q_info       = {23'd0, lv_hi[sel_lane], lv_lo[sel_lane],
                            lv_calid[sel_lane]};
        end else if (sel_bank == 2'd1 || sel_bank == 2'd2) begin
            if (sel_bank == 2'd1) begin
                q_valid      = sn_valid[0];
                q_closed     = sn_closed[0];
                q_complete   = sn_complete[0];
                q_group      = sn_group[0];
                q_mask       = sn_mask[0];
                q_done       = sn_done[0] & sn_mask[0];
                q_anom       = sn_anom_mask[0] | sn_live[0];
                q_win        = sn_win[0];
                q_start_tick = sn_start_tick[0];
                q_anom_tick  = sn_anom_tick[0];
                q_acked      = sn_acked[0];
                q_superseded = sn_superseded[0];
                q_unc_cal    = sn_unc_cal[0];
                q_unc_ovl    = sn_unc_ovl[0];
                q_unc_live   = sn_unc_live[0];
                q_any_fin    = sn_any_fin[0];
                q_raw        = sn_raw[sel_lane];
                q_pos        = {{sn_status[sel_lane]}, {sn_P[sel_lane]},
                                sn_R[sel_lane][25:0]};
                q_flags      = {27'd0, sn_cal_ok[0][sel_lane],
                                sn_ref_used[0][sel_lane], sn_live[0][sel_lane],
                                sn_anom[0][sel_lane], sn_done[0][sel_lane]};
                q_info       = {23'd0, sn_hi[sel_lane], sn_lo[sel_lane],
                                sn_calid[sel_lane]};
            end else begin
                q_valid      = sn_valid[1];
                q_closed     = sn_closed[1];
                q_complete   = sn_complete[1];
                q_group      = sn_group[1];
                q_mask       = sn_mask[1];
                q_done       = sn_done[1] & sn_mask[1];
                q_anom       = sn_anom_mask[1] | sn_live[1];
                q_win        = sn_win[1];
                q_start_tick = sn_start_tick[1];
                q_anom_tick  = sn_anom_tick[1];
                q_acked      = sn_acked[1];
                q_superseded = sn_superseded[1];
                q_unc_cal    = sn_unc_cal[1];
                q_unc_ovl    = sn_unc_ovl[1];
                q_unc_live   = sn_unc_live[1];
                q_any_fin    = sn_any_fin[1];
                q_raw        = sn_raw[4+sel_lane];
                q_pos        = {{sn_status[4+sel_lane]}, {sn_P[4+sel_lane]},
                                sn_R[4+sel_lane][25:0]};
                q_flags      = {27'd0, sn_cal_ok[1][sel_lane],
                                sn_ref_used[1][sel_lane], sn_live[1][sel_lane],
                                sn_anom[1][sel_lane], sn_done[1][sel_lane]};
                q_info       = {23'd0, sn_hi[4+sel_lane], sn_lo[4+sel_lane],
                                sn_calid[4+sel_lane]};
            end
        end
    end

    assign rd_valid     = q_valid;
    assign rd_slot      = sel_bank;
    assign rd_group     = q_group;
    assign rd_closed    = q_closed;
    assign rd_complete  = q_complete;
    assign rd_uncertain = q_unc_cal | q_unc_ovl;
    assign rd_done_mask = q_done;
    assign rd_anom_mask = q_anom;

    // ------------------------------------------------------------------
    // Host query mux
    //   Meta0 : [3:0] done, [7:4] mask, [11:8] anom, [12] valid,
    //           [13] closed, [14] complete, [15] acked, [16] superseded,
    //           [17] unc_cal, [18] unc_overlap, [19] unc_live, [20] any_fin
    //   Pos   : [31:29] status, [28:26] rank, [25:0] corrected time (us)
    //   Flags : [0] done [1] anom [2] live [3] ref_used [4] cal_ok
    //   Info  : [2:0] cal id, [5:3] delay lo, [8:6] delay hi
    // ------------------------------------------------------------------
    always @* begin
        csr_rdata = 32'd0;
        case (csr_addr)
            6'h00: csr_rdata = MAGIC;
            6'h01: csr_rdata = tick_count;
            6'h02: csr_rdata = {16'd0, cfg_group};
            6'h03: csr_rdata = {28'd0, cfg_mask};
            6'h04: csr_rdata = cfg_win;
            6'h05: csr_rdata = {20'd0,
                                lane_cal_sel[3], lane_cal_sel[2],
                                lane_cal_sel[1], lane_cal_sel[0]};
            6'h06: csr_rdata = {30'd0, cal_idx_wr};
            6'h07: csr_rdata = {17'd0,
                                cal_hi[cal_idx_wr], 1'b0,
                                cal_lo[cal_idx_wr], 7'd0,
                                cal_valid[cal_idx_wr]};
            6'h08: csr_rdata = {30'd0, sel_bank};
            6'h09: csr_rdata = {10'd0, q_withheld, q_any_fin, q_unc_live,
                                q_unc_ovl, q_unc_cal, q_superseded, q_acked,
                                q_complete, q_closed, q_valid, q_anom, q_mask,
                                q_done};
            6'h0A: csr_rdata = q_win;
            6'h0B: csr_rdata = q_start_tick;
            6'h0C: csr_rdata = q_anom_tick;
            6'h0D: csr_rdata = {30'd0, sel_lane};
            6'h0E: csr_rdata = 32'd0;      // ack is write-only
            6'h10: csr_rdata = q_raw;
            6'h11: csr_rdata = q_pos;
            6'h12: csr_rdata = q_flags;
            6'h13: csr_rdata = q_info;
            6'h14: csr_rdata = {28'd0, lv_withheld};
            6'h20: csr_rdata = cnt_tail[0];
            6'h21: csr_rdata = cnt_tail[1];
            6'h22: csr_rdata = cnt_tail[2];
            6'h23: csr_rdata = cnt_tail[3];
            6'h24: csr_rdata = cnt_jit[0];
            6'h25: csr_rdata = cnt_jit[1];
            6'h26: csr_rdata = cnt_jit[2];
            6'h27: csr_rdata = cnt_jit[3];
            6'h34: csr_rdata = cnt_wide[0];
            6'h35: csr_rdata = cnt_wide[1];
            6'h36: csr_rdata = cnt_wide[2];
            6'h37: csr_rdata = cnt_wide[3];
            6'h28: csr_rdata = cnt_start_acc;
            6'h29: csr_rdata = cnt_start_busy;
            6'h2A: csr_rdata = cnt_start_cfg;
            6'h2B: csr_rdata = cnt_ev_drop;
            6'h2C: csr_rdata = cnt_ref_acc;
            6'h2D: csr_rdata = cnt_ref_rej_group;
            6'h2E: csr_rdata = cnt_ref_rej_late;
            6'h2F: csr_rdata = cnt_ref_rej_lane;
            6'h31: csr_rdata = cnt_ref_rej_dup;
            6'h32: csr_rdata = cnt_ref_rej_closed;
            6'h33: csr_rdata = cnt_ref_rej_ambig;
            default: csr_rdata = 32'd0;
        endcase
    end

endmodule
