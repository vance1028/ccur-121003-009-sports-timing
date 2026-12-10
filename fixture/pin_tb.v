`timescale 1ns/1ps
// 独立的外设或引脚刺激，供查看来件的实际时序。
module pin_tb;
parameter BOUNDARY=0;
initial begin
    $dumpfile("build/pins.vcd");
    $dumpvars(0,pin_tb);
end
reg sysclk=0,start=0;
reg [3:0] beam=0;
reg [31:0] reference=0;
always #500 sysclk=~sysclk;
always @(posedge sysclk) begin
    $display("CAPTURE_EDGE t=%0t tick=%h start=%b beam=%b",$time,reference,start,beam);
    reference<=reference+1;
end
initial begin
    if(BOUNDARY) reference=32'hfffffff9;
    #1300 start=1;#3200 start=0;
    #1600 beam[0]=1;
    if(BOUNDARY) begin #150 beam[1]=1;#3600 beam=0;#1300 beam[0]=1;#3400 beam=0;end
    else begin #3600 beam=0;#1800 beam[1]=1;#3600 beam=0;end
    #3000;$finish;
end
endmodule
