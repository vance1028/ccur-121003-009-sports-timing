`timescale 1ns/1ps
// 外部板卡约束的独立线路刺激。
module environment_tb;
parameter BOUNDARY=0;
initial begin
    $dumpfile("build/environment.vcd");
    $dumpvars(0,environment_tb);
end
reg clk=0, start=0;
reg [3:0] beams=0;
reg [31:0] counter=0;
reg [15:0] reference_group=0;
reg reference_valid=0, read_ready=1;
integer stamp=0;
always #500 clk=~clk;
always @(posedge clk) begin
    stamp=stamp+1;
    if(stamp==4||stamp==8||stamp==11||stamp==15)
        $display("RACE_PINS stamp=%0d tick=%h beams=%b ref=%b group=%0d host=%b",stamp,counter,beams,reference_valid,reference_group,read_ready);
    counter<=counter+1;
end
initial begin
    if(BOUNDARY)begin counter=32'hfffffff9;read_ready=0;end
    #900 start=1; #3900 start=0;
    #2000 beams=BOUNDARY?4'b0110:4'b0010;
    #3900 beams=0;reference_valid=1;reference_group=BOUNDARY?6:7;
    #3500 reference_group=7;read_ready=1;
    #4000 reference_valid=0;$finish;
end
endmodule
