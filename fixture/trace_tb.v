`timescale 1ns/1ps
module trace_tb;
    parameter FILE = "samples/normal.hex";
    reg [4:0] address = 0;
    wire [47:0] word;
    reg [7:0] kind = 0;
    reg [15:0] arg_a = 0, arg_b = 0;
    reg sample_valid = 0;
    integer i, count;
    trace_rom #(.FILE(FILE)) source(address, word);
    initial begin
        $dumpfile("build/input.vcd");
        $dumpvars(0, trace_tb);
        count = 0;
        for (i = 0; i < 32; i = i + 1) begin
            address = i;
            #1;
            if (^word === 1'bx) $finish_and_return(2);
            if (word[39:32] != 0) begin
                #(word[47:40]);
                kind = word[39:32];
                arg_a = word[31:16];
                arg_b = word[15:0];
                sample_valid = 1;
                $display("time=%0t type=%0d A=%0d B=%0d", $time, kind, arg_a, arg_b);
                #1;
                sample_valid = 0;
                count = count + 1;
            end
        end
        if (count == 0) $finish_and_return(3);
        $display("input_records=%0d", count);
        $finish;
    end
endmodule
