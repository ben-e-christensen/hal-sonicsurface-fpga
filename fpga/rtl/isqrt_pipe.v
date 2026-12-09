// isqrt_pipe.v -- pipelined integer square root, one result bit per stage.
//
// root = floor(sqrt(radicand)), radicand is 2*OUT_W bits wide.
// Digit-by-digit (restoring) method: each stage brings down the next two
// radicand bits, tries to subtract (4*root + 1), and appends a 1 if it fits.
// Adders, comparators and shifts only; no multipliers.
// Latency = OUT_W clocks, throughput = 1 result per clock.
// A TAG_W-bit tag (channel index, flags, valid) travels alongside the data.
//
// Plain Verilog-2001: stage-to-stage signals are slices of flat buses so the
// file builds unchanged in Quartus II 13.x and Icarus.

module isqrt_pipe #(
    parameter OUT_W = 16,
    parameter TAG_W = 10
) (
    input  wire                 clk,
    input  wire [2*OUT_W-1:0]   radicand,
    input  wire [TAG_W-1:0]     tag_in,
    output wire [OUT_W-1:0]     root,
    output wire [TAG_W-1:0]     tag_out
);
    localparam IN_W  = 2 * OUT_W;
    localparam REM_W = OUT_W + 2;   // remainder stays below 2*root + 2

    // slice s = input of stage s; slice OUT_W = pipeline output
    wire [(OUT_W+1)*IN_W-1:0]  rad_b;
    wire [(OUT_W+1)*OUT_W-1:0] root_b;
    wire [(OUT_W+1)*REM_W-1:0] rem_b;
    wire [(OUT_W+1)*TAG_W-1:0] tag_b;

    assign rad_b [0 +: IN_W]  = radicand;
    assign root_b[0 +: OUT_W] = {OUT_W{1'b0}};
    assign rem_b [0 +: REM_W] = {REM_W{1'b0}};
    assign tag_b [0 +: TAG_W] = tag_in;

    genvar s;
    generate
        for (s = 0; s < OUT_W; s = s + 1) begin : stage
            wire [IN_W-1:0]  rad_i  = rad_b [s*IN_W  +: IN_W];
            wire [OUT_W-1:0] root_i = root_b[s*OUT_W +: OUT_W];
            wire [REM_W-1:0] rem_i  = rem_b [s*REM_W +: REM_W];

            // bring down two radicand bits, try to subtract 4*root + 1
            wire [REM_W+1:0] cur   = {rem_i, rad_i[IN_W-1 -: 2]};
            wire [REM_W+1:0] trial = {root_i, 2'b01};
            wire             fits  = (cur >= trial);
            wire [REM_W+1:0] diff  = cur - trial;

            reg [IN_W-1:0]  rad_q;
            reg [OUT_W-1:0] root_q;
            reg [REM_W-1:0] rem_q;
            reg [TAG_W-1:0] tag_q = {TAG_W{1'b0}};
            always @(posedge clk) begin
                rad_q  <= rad_i << 2;
                root_q <= {root_i[OUT_W-2:0], fits};
                rem_q  <= fits ? diff[REM_W-1:0] : cur[REM_W-1:0];
                tag_q  <= tag_b[s*TAG_W +: TAG_W];
            end

            assign rad_b [(s+1)*IN_W  +: IN_W]  = rad_q;
            assign root_b[(s+1)*OUT_W +: OUT_W] = root_q;
            assign rem_b [(s+1)*REM_W +: REM_W] = rem_q;
            assign tag_b [(s+1)*TAG_W +: TAG_W] = tag_q;
        end
    endgenerate

    assign root    = root_b[OUT_W*OUT_W +: OUT_W];
    assign tag_out = tag_b [OUT_W*TAG_W +: TAG_W];
endmodule
