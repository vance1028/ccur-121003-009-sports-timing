// 只读合成刺激数据，供仿真和板级调试使用。
module trace_rom #(
    parameter FILE = "samples/normal.hex"
)(
    input wire [4:0] address,
    output wire [47:0] word
);
    reg [47:0] memory [0:31];
    initial $readmemh(FILE, memory);
    assign word = memory[address];
endmodule
