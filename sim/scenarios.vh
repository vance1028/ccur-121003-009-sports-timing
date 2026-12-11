// Scenario body included by tb_race.  One plusarg selects the case:
//   +SCENARIO=normal | overlap | wrap | start_guard | ref_late | stale_lane
//   +SCENARIO=ref_window | ack | ledger
//   +SCENARIO=csv +CSV=<path>  (capture file replay, see sim/run_csv.py)

reg [1023:0] scenario_name;
reg [1023:0] csv_path;

task drive_csv;
    integer fd;
    integer code;
    integer n;
    reg [8*64-1:0] line;
    integer delay_ns;
    integer kind;
    integer arg_a;
    integer arg_b;
    begin
        fd = $fopen(csv_path, "r");
        if (!fd) begin
            $display("FAIL: cannot open CSV %0s", csv_path);
            $finish_and_return(2);
        end
        // skip header
        code = $fgets(line, fd);
        while (!$feof(fd)) begin
            n = $fscanf(fd, "%d,%d,%d,%d,%d\n", delay_ns, kind, arg_a, arg_b);
            if (n == 5) begin
                #(delay_ns);
                case (kind)
                    1: set_cfg(arg_a[15:0], arg_b[3:0], arg_b[31:0]);
                    2: pulse_start;
                    3: beam_rise(arg_a);
                    4: beam_fall(arg_a);
                    5: ;
                    6: reset_counter;
                    7: ;
                    default: ;
                endcase
            end
        end
        $fclose(fd);
    end
endtask

// kind 5 is the host's own accounting of the group deadline; the board closes
// the round itself from the configured window, so nothing is driven here.

// kind 6 wraps the 1 MHz counter near its limit.
task reset_counter;
    begin
        csr_write(6'h30, 32'hfffffff0);
    end
endtask

// kind 7 is the host announcing a read stall; the capture script models the
// actual pause, so the board itself sees nothing.

task run_scenario;
    reg [31:0] v;
    reg [31:0] phys;
    begin
        if (!$value$plusargs("SCENARIO=%s", scenario_name))
            scenario_name = "normal";
        if (scenario_name == "csv") begin
            if (!$value$plusargs("CSV=%s", csv_path)) begin
                $display("FAIL: CSV scenario needs +CSV=");
                $finish_and_return(2);
            end
            init;
            drive_csv;
        end else if (scenario_name == "normal") begin
            init;
            // One calibration entry with a 0..1 us interval for both lanes.
            set_cal(2'd0, 1'b1, 3'd0, 3'd1);
            set_lane_cal(2'd0, 2'd0);
            set_lane_cal(2'd1, 2'd0);
            set_cfg(16'd11, 4'b0011, 32'd20000);
            pulse_start;
            wait_ticks(2);
            beam_rise(0);
            wait_ticks(4);
            beam_rise(1);
            wait_ticks(2);
            beam_fall(0); beam_fall(1);
            wait_ticks(4);
            read_meta(2'd0);
            read_lane(0); read_lane(1);
            if (!q_flags[0][0] || !q_flags[1][0]) fail("normal: both lanes done");
            if (q_pos[0][31:29] != 3'd0 || q_pos[1][31:29] != 3'd0)
                fail("normal: disjoint intervals are proven");
            if (q_meta[17] || q_meta[18]) fail("normal: no uncertainty");
            // corrected centre = raw elapsed - mean delay
            // centre = elapsed - midpoint of (lo,hi), rounded down on the sum
            if (q_pos[0][25:0] != 32'd0) fail("normal: lane 0 centre");
            if (q_pos[1][25:0] != 32'd4) fail("normal: lane 1 centre");
            if (q_pos[0][28:26] != 3'd0) fail("normal: lane 0 rank 0");
            if (q_pos[1][28:26] != 3'd1) fail("normal: lane 1 rank 1");
            // a matching reference inside the window refines lane 1 to 0..0
            cal_pulse(16'd11, 2'd1, 3'd0, 3'd0);
            @(negedge clk); @(negedge clk);
            read_lane(1);
            if (!q_flags[1][3]) fail("normal: reference recorded");
            if (q_info[1][2:0] != 3'd0) fail("normal: cal id preserved");
            // narrowing moves the centre to elapsed - 0 us
            if (q_pos[1][25:0] != 32'd5) fail("normal: narrowed lane 1 centre");
            if (q_pos[1][28:26] != 3'd1) fail("normal: order unchanged");
            snapshot_bank(2'd0, 16'd11);
            if (q_meta[20] != 1'b1) fail("normal: finishes recorded");
            if (q_meta[17] || q_meta[18]) fail("normal: no uncertainty after ref");
        end else if (scenario_name == "overlap") begin
            init;
            // Both lanes on a 0..6 us interval.  A 2 us raw gap cannot prove
            // the order, so the round must report overlap; a later reference
            // narrowing lane 1 settles it.
            set_cal(2'd0, 1'b1, 3'd0, 3'd6);
            set_lane_cal(2'd0, 2'd0);
            set_lane_cal(2'd1, 2'd0);
            set_cfg(16'd12, 4'b0011, 32'd20000);
            pulse_start;
            wait_ticks(2);
            beam_rise(0);
            wait_ticks(2);
            beam_rise(1);
            wait_ticks(2);
            beam_fall(0); beam_fall(1);
            wait_ticks(4);
            read_meta(2'd0);
            read_lane(0); read_lane(1);
            if (q_pos[0][31:29] != 3'd1 || q_pos[1][31:29] != 3'd1)
                fail("overlap: intervals must be flagged overlapping");
            if (!q_meta[18]) fail("overlap: round uncertainty flagged");
            if (q_meta[17]) fail("overlap: calibration is known");
            if (!q_flags[0][4]) fail("overlap: calibration valid bit");
            // the host must still be able to read the raw edges
            if (q_raw[0] == 32'd0 || q_raw[1] == 32'd0)
                fail("overlap: raw edges exportable");
            if (q_info[0][2:0] != 3'd0 || q_info[1][2:0] != 3'd0)
                fail("overlap: applicable cal id recorded");
            // narrow lane 1 with a matching reference inside the window
            cal_pulse(16'd12, 2'd1, 3'd0, 3'd1);
            @(negedge clk); @(negedge clk);
            read_lane(0); read_lane(1);
            if (q_pos[0][31:29] != 3'd0 || q_pos[1][31:29] != 3'd0)
                fail("overlap: narrowed lane 1 should prove the order");
            if (!q_flags[1][3]) fail("overlap: lane 1 reference recorded");
            if (q_info[1][2:0] != 3'd0) fail("overlap: lane 1 keeps cal id 0");
            if (q_info[1][5:3] != 3'd0 || q_info[1][8:6] != 3'd1)
                fail("overlap: narrowed interval stored");
            snapshot_bank(2'd0, 16'd12);
        end else if (scenario_name == "ref_uncertain") begin
            init;
            // Reference narrows too little to separate the lanes.
            set_cal(2'd0, 1'b1, 3'd0, 3'd6);
            set_lane_cal(2'd0, 2'd0);
            set_lane_cal(2'd1, 2'd0);
            set_cfg(16'd17, 4'b0011, 32'd20000);
            pulse_start;
            wait_ticks(2);
            beam_rise(0);
            wait_ticks(2);
            beam_rise(1);
            wait_ticks(2);
            beam_fall(0); beam_fall(1);
            wait_ticks(3);
            cal_pulse(16'd17, 2'd1, 3'd0, 3'd4);
            @(negedge clk); @(negedge clk);
            read_meta(2'd0);
            read_lane(0); read_lane(1);
            if (q_pos[0][31:29] != 3'd1 || q_pos[1][31:29] != 3'd1)
                fail("ref_uncertain: 0..4 vs 0..6 overlap must stay unproven");
            if (!q_meta[18]) fail("ref_uncertain: round still uncertain");
            snapshot_bank(2'd0, 16'd17);
        end else if (scenario_name == "sampling") begin
            init;
            // Edges are placed at several offsets from the timebase tick; each
            // captured time must be within two ticks of the physical edge.
            set_cal(2'd0, 1'b1, 3'd0, 3'd0);
            set_lane_cal(2'd0, 2'd0);
            set_cfg(16'd91, 4'b0001, 32'd20000);
            pulse_start;
            wait_ticks(2);
            // phase A: assert immediately after a tick
            @(posedge tick); #0.2;
            phys = dut.tick_count; beam_rise(0);
            wait_ticks(2);
            beam_fall(0);
            wait_ticks(2);
            read_lane(0);
            if (q_raw[0] < phys || q_raw[0] > phys + 32'd2)
                fail("sampling: phase A captured outside two ticks");
            if (q_raw[0] - dut.lv_start_tick > 32'd8)
                fail("sampling: phase A elapsed unreasonable");
            // phase B: a fresh group on an unused line, edge in the second
            // half of a tick
            set_cfg(16'd92, 4'b0010, 32'd20000);
            pulse_start;
            wait_ticks(2);
            @(posedge tick); #4.5;
            phys = dut.tick_count; beam_rise(1);
            wait_ticks(2);
            beam_fall(1);
            wait_ticks(2);
            read_lane(1);
            if (q_raw[1] < phys || q_raw[1] > phys + 32'd2)
                fail("sampling: phase B captured outside two ticks");
            read_meta(2'd0);
            if (q_grp !== 16'd92 || !q_flags[1][0])
                fail("sampling: second group finish recorded");
            snapshot_bank(2'd0, 16'd92);
        end else if (scenario_name == "wide_pulse") begin
            init;
            set_cal(2'd0, 1'b1, 3'd0, 3'd0);
            set_lane_cal(2'd0, 2'd0);
            set_lane_cal(2'd1, 2'd0);
            set_cfg(16'd81, 4'b0011, 32'd20000);
            pulse_start;
            wait_ticks(2);
            // Both lanes finish cleanly; lane 1 then holds its line high far
            // longer than the published 5 ms maximum, so its cluster is
            // flagged.  The first edge stays as the raw evidence.
            pulse_start;
            wait_ticks(2);
            beam_rise(0); beam_rise(1);
            wait_ticks(2);
            beam_fall(0);
            wait_ticks(7000);
            beam_fall(1);
            wait_ticks(3);
            read_meta(2'd0);
            read_lane(0); read_lane(1);
            if (!q_flags[1][0]) fail("wide_pulse: first edge still recorded");
            if (!q_flags[1][1]) fail("wide_pulse: over-wide cluster flagged");
            if (q_flags[0][1]) fail("wide_pulse: normal lane not flagged");
            if (q_meta[11:8] != 4'b0011) fail("wide_pulse: both lanes finished");
            csr_read(6'h35, v);
            if (v === 32'd0) fail("wide_pulse: over-wide cluster counted");
            // Lane 0 still returned a clean finish for the round.
            read_bank(2'd0);
            if (!q_flags[0][0]) fail("wide_pulse: normal lane recorded");
            snapshot_bank(2'd0, 16'd81);
        end else if (scenario_name == "wrap") begin
            init;
            if (COUNTER_START != 32'hfffffff0) begin
                // counter was loaded by init; move it close to the wrap
                csr_write(6'h30, 32'hfffffff0);
            end
            set_cal(2'd0, 1'b1, 3'd0, 3'd0);
            set_lane_cal(2'd0, 2'd0);
            set_cfg(16'd13, 4'b0001, 32'd20000);
            pulse_start;
            wait_ticks(2);
            beam_rise(0);
            wait_ticks(4);
            beam_fall(0);
            wait_ticks(2);
            read_lane(0);
            // elapsed must remain small even though the counter wrapped
            if (q_pos[0][25:0] > 32'd100)
                fail("wrap: elapsed time must not explode over the wrap");
            if (q_pos[0][31:29] != 3'd0) fail("wrap: single lane proven");
            if (q_pos[0][28:26] != 3'd0) fail("wrap: single lane ranked first");
            snapshot_bank(2'd0, 16'd13);
            // second round after the wrap, distinct group
            set_cfg(16'd14, 4'b0001, 32'd20000);
            pulse_start;
            wait_ticks(2);
            beam_rise(0);
            wait_ticks(2);
            beam_fall(0);
            wait_ticks(2);
            read_meta(2'd1);
            read_lane(0);
            if (q_meta[12] != 1'b1) fail("wrap: newest snapshot present");
            snapshot_bank(2'd1, 16'd13);
        end else if (scenario_name == "start_guard") begin
            init;
            set_cal(2'd0, 1'b1, 3'd0, 3'd0);
            set_lane_cal(2'd0, 2'd0);
            set_lane_cal(2'd1, 2'd0);
            // Lane 1 is selected but never finishes, so the round stays open.
            set_cfg(16'd21, 4'b0011, 32'd20000);
            pulse_start;
            wait_ticks(2);
            read_meta(2'd0);
            if (!q_meta[12]) fail("start_guard: group accepted");
            beam_rise(0);
            wait_ticks(2);
            beam_fall(0);
            wait_ticks(3);
            read_lane(0);
            if (!q_flags[0][0]) fail("start_guard: first finish accepted");
            // A second start while the group is still open must be ignored.
            set_cfg(16'd22, 4'b0011, 32'd20000);
            pulse_start;
            wait_ticks(2);
            csr_read(6'h28, v);
            if (v !== 32'd1) fail("start_guard: only one accepted start");
            read_meta(2'd0);
            if (q_meta[12] != 1'b1) fail("start_guard: group stays live");
            if (q_grp !== 16'd21) fail("start_guard: busy start did not replace group");
            // Lane 0 must not take a second finish from another edge.
            beam_rise(0);
            wait_ticks(2);
            beam_fall(0);
            wait_ticks(3);
            read_lane(0);
            if (q_pos[0][28:26] != 3'd0) fail("start_guard: rank stable");
            // Once the window has elapsed the next start is accepted.
            wait_ticks(25000);
            pulse_start;
            wait_ticks(2);
            read_meta(2'd0);
            if (q_grp !== 16'd22) fail("start_guard: closed group may be replaced");
            csr_read(6'h28, v);
            if (v !== 32'd2) fail("start_guard: two accepted starts");
        end else if (scenario_name == "ref_late") begin        end else if (scenario_name == "ref_late") begin        end else if (scenario_name == "ref_late") begin
            init;
            set_cal(2'd0, 1'b1, 3'd0, 3'd6);
            set_lane_cal(2'd0, 2'd0);
            set_lane_cal(2'd1, 2'd0);
            set_cfg(16'd31, 4'b0011, 32'd20000);
            pulse_start;
            wait_ticks(2);
            beam_rise(0);
            wait_ticks(2);
            beam_rise(1);
            wait_ticks(2);
            beam_fall(0); beam_fall(1);
            // wait well past the 64-clock reference window
            repeat (200) @(negedge clk);
            read_meta(2'd0);
            if (!q_meta[18]) fail("ref_late: still unresolved before ref");
            cal_pulse(16'd31, 2'd1, 3'd0, 3'd1);
            @(negedge clk); @(negedge clk);
            read_lane(0); read_lane(1);
            if (q_pos[0][31:29] != 3'd1 || q_pos[1][31:29] != 3'd1)
                fail("ref_late: late reference must not change the order");
            csr_read(6'h2E, v);
            if (v[7:0] == 8'd0) fail("ref_late: rejection counted");
            // raw times remain exportable
            if (q_raw[0] == 32'd0 || q_raw[1] == 32'd0)
                fail("ref_late: raw times present");
            snapshot_bank(2'd0, 16'd31);
        end else if (scenario_name == "stale_lane") begin
            init;
            set_cal(2'd0, 1'b1, 3'd0, 3'd0);
            set_lane_cal(2'd0, 2'd0);
            set_lane_cal(2'd1, 2'd0);
            set_cfg(16'd41, 4'b0011, 32'd200);
            pulse_start;
            wait_ticks(2);
            // Both lanes fire; lane 1 is never released, so it stays busy.
            beam_rise(0); beam_rise(1);
            wait_ticks(2);
            beam_fall(0);
            wait_ticks(300);
            read_meta(2'd0);
            if (q_meta[13] != 1'b1) fail("stale_lane: expired group closed");
            // Lane 0 goes idle once the public quiet window has elapsed; lane
            // 1 never does.
            wait_ticks(CLEAR_US + 10);
            // New group starts while lane 1 is still in its old cluster.  Its
            // window has to outlast the public quiet window, otherwise the
            // round closes before the stale lane can recover.
            set_cfg(16'd42, 4'b0011, 32'd120000);
            pulse_start;
            wait_ticks(4);
            beam_rise(0);
            wait_ticks(2);
            beam_fall(0);
            wait_ticks(2);
            read_meta(2'd0);
            if (!q_meta[20]) fail("stale_lane: round reports a withheld lane");
            read_lane(0);
            if (!q_flags[0][0]) fail("stale_lane: idle lane joins new group");
            if (q_flags[0][5]) fail("stale_lane: idle lane not withheld");
            read_lane(1);
            if (q_flags[1][0]) fail("stale_lane: unsettled lane withheld");
            if (!q_flags[1][5]) fail("stale_lane: withheld bit set");
            // The committed round keeps the uncleared-line record.
            read_meta(2'd1);
            read_lane(1);
            if (!q_flags[1][1]) fail("stale_lane: committed anomaly recorded");
            if (q_grp !== 16'd41) fail("stale_lane: committed group is 41");
            read_bank(2'd1);
            if (q_info[1][8:6] != 3'd0) fail("stale_lane: committed interval");
            // Lane 1 finally recovers; a fresh edge in the new group may
            // become its finish, the old cluster's own edges never did.
            beam_fall(1);
            wait_ticks(CLEAR_US + 50);
            beam_rise(1);
            wait_ticks(2);
            beam_fall(1);
            wait_ticks(3);
            read_meta(2'd0);
            read_lane(1);
            if (q_grp !== 16'd42) fail("stale_lane: new group still live");
            if (!q_flags[1][0]) fail("stale_lane: recovered lane can finish");
            read_meta(2'd0);
            if (q_meta[7:4] != 4'b0011) fail("stale_lane: mask kept");
        end else if (scenario_name == "ref_window") begin        end else if (scenario_name == "ref_window") begin        end else if (scenario_name == "ref_window") begin        end else if (scenario_name == "ref_window") begin
            init;
            set_cal(2'd0, 1'b1, 3'd0, 3'd6);
            set_lane_cal(2'd0, 2'd0);
            set_lane_cal(2'd1, 2'd0);
            set_cfg(16'd51, 4'b0011, 32'd20000);
            pulse_start;
            wait_ticks(2);
            beam_rise(0);
            wait_ticks(2);
            beam_rise(1);
            wait_ticks(2);
            beam_fall(0); beam_fall(1);
            // reference for lane 0 arrives just inside the window
            repeat (40) @(negedge clk);
            cal_pulse(16'd51, 2'd0, 3'd0, 3'd1);
            @(negedge clk); @(negedge clk);
            read_lane(0);
            if (!q_flags[0][3]) fail("ref_window: early reference accepted");
            read_lane(1);
            // reference for lane 1 too late now
            repeat (80) @(negedge clk);
            cal_pulse(16'd51, 2'd1, 3'd0, 3'd1);
            @(negedge clk); @(negedge clk);
            read_lane(1);
            if (q_flags[1][3]) fail("ref_window: late reference rejected");
            csr_read(6'h2C, v);
            if (v[7:0] !== 8'd1) fail("ref_window: exactly one acceptance");
        end else if (scenario_name == "ack") begin
            init;
            set_cal(2'd0, 1'b1, 3'd0, 3'd0);
            set_lane_cal(2'd0, 2'd0);
            set_cfg(16'd61, 4'b0001, 32'd20000);
            pulse_start;
            wait_ticks(2);
            beam_rise(0);
            wait_ticks(2);
            beam_fall(0);
            wait_ticks(2);
            read_meta(2'd0);
            if (q_meta[15]) fail("ack: live bank starts unacknowledged");
            // long host stall, shorter than 100 ms, then a full read-back
            read_ack(2'd0);
            read_meta(2'd0);
            if (!q_meta[15]) fail("ack: live bank acknowledged");
            // commit and vouch for the snapshot too
            set_cfg(16'd62, 4'b0001, 32'd20000);
            pulse_start;
            wait_ticks(2);
            read_meta(2'd1);
            if (!q_meta[12]) fail("ack: committed snapshot visible");
            read_ack(2'd1);
            read_meta(2'd1);
            if (!q_meta[15]) fail("ack: snapshot acknowledged");
            if (q_meta[12] && q_meta[16]) fail("ack: not superseded");
            snapshot_bank(2'd1, 16'd61);
        end else if (scenario_name == "ledger") begin
            init;
            set_cal(2'd0, 1'b1, 3'd0, 3'd6);
            set_lane_cal(2'd0, 2'd0);
            set_lane_cal(2'd1, 2'd0);
            // Group 71: lane 0 at t, lane 1 two ticks later.  A 1 us gap on a
            // 0..6 us interval is not provable; the raw order is kept in the
            // readout, the published rank stays unassigned.
            set_cfg(16'd71, 4'b0011, 32'd200);
            pulse_start;
            wait_ticks(2);
            beam_rise(0);
            wait_ticks(2);
            beam_rise(1);
            wait_ticks(2);
            beam_fall(0); beam_fall(1);
            wait_ticks(300);
            read_meta(2'd0);
            read_lane(0); read_lane(1);
            if (!q_meta[18]) fail("ledger: overlapping intervals unproven");
            if (q_pos[0][31:29] != 3'd1 || q_pos[1][31:29] != 3'd1)
                fail("ledger: both lanes unproven");
            if (q_raw[0] == q_raw[1]) fail("ledger: raw edges kept separately");
            if (q_info[0][2:0] != 3'd0 || q_info[1][2:0] != 3'd0)
                fail("ledger: applicable cal id recorded");
            snapshot_bank(2'd0, 16'd71);
            // Group 72 commits 71 into the newest snapshot.
            set_cfg(16'd72, 4'b0001, 32'd200);
            pulse_start;
            wait_ticks(2);
            beam_rise(0);
            wait_ticks(2);
            beam_fall(0);
            wait_ticks(300);
            read_meta(2'd1);
            if (!q_meta[12]) fail("ledger: newest snapshot present");
            if (q_grp !== 16'd71) fail("ledger: newest snapshot is group 71");
            if (q_meta[18] != 1'b1) fail("ledger: snapshot keeps uncertainty");
            read_bank(2'd1);

            if (q_pos[0][31:29] != 3'd1 || q_pos[1][31:29] != 3'd1)
                fail("ledger: published order stays unproven");
            if (q_info[1][5:3] != 3'd0) fail("ledger: original lo preserved");
            if (q_info[1][8:6] != 3'd6 || q_info[0][8:6] != 3'd6 ||
                q_info[1][2:0] != 3'd0)
                fail("ledger: original interval and cal id preserved");
            if (q_flags[1][3]) fail("ledger: snapshot keeps original evidence");
            if (q_raw[1] == 32'd0) fail("ledger: snapshot keeps raw edge");
            snapshot_bank(2'd1, 16'd71);
            // A reference carrying group 71 now belongs to an unrelated
            // group; it must be counted and must not touch the snapshot.
            cal_pulse(16'd71, 2'd1, 3'd0, 3'd1);
            @(negedge clk); @(negedge clk);
            csr_read(6'h2D, v);
            if (v === 32'd0) fail("ledger: stray reference counted as foreign");
            read_meta(2'd1);
            read_bank(2'd1);
            if (q_pos[1][31:29] != 3'd1) fail("ledger: snapshot order unchanged");
            if (q_info[1][5:3] != 3'd0 || q_info[1][8:6] != 3'd6)
                fail("ledger: snapshot interval unchanged");
            // Group 73 pushes 71 into the older slot; it must be identical.
            set_cfg(16'd73, 4'b0001, 32'd200);
            pulse_start;
            wait_ticks(2);
            beam_rise(0);
            wait_ticks(2);
            beam_fall(0);
            wait_ticks(300);
            // Starting 74 commits 73, which shifts 72 to the older slot and
            // drops 71 only after one more round.
            // Starting 74 commits 73: newest = 73, older = 72.
            set_cfg(16'd74, 4'b0001, 32'd200);
            pulse_start;
            wait_ticks(2);
            read_meta(2'd1);
            if (q_grp !== 16'd73) fail("ledger: newest should be group 73");
            read_meta(2'd2);
            if (!q_meta[12]) fail("ledger: older snapshot present");
            if (q_grp !== 16'd72) fail("ledger: older snapshot is group 72");
            // The live group is 74, which is still running.
            read_meta(2'd0);
            if (q_grp !== 16'd74) fail("ledger: live is the running group");
            // Group 71 evidence is no longer resident; the host already
            // exported it (snapshot_bank above), so nothing is lost silently.
            snapshot_bank(2'd2, 16'd72);
        end else begin
            $display("FAIL: unknown scenario %0s", scenario_name);
            $finish_and_return(2);
        end
    end
endtask
