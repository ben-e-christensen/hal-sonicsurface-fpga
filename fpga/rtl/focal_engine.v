// focal_engine.v -- HAL Focal Point Engine
//
// Given a focal point (px, py, pz) computes the 5-bit drive phase of all 256
// emitters of a SonicSurface board, one emitter per clock, and writes them
// through the same interface the stock Distribute block uses
// (set_out / address / data_out, then swap_out).
//
// Units: positions in 1/16 mm. Frame: origin at the centre of the emitter
// grid on the array face, +Y out of the array, X/Z lateral (= hal-control).
//
//   dx = ex - px,  dz = ez - pz              (emitters lie in the plane y = 0)
//   d2 = dx^2 + dz^2 + py^2                  (1/16 mm)^2, 26 bits
//   D  = isqrt(d2 << 6)                      distance in 1/128 mm, 16 bits
//   P  = D * k                               k = round(2^20 / (4 lambda_mm))
//   phase = ((2^19 - P) >> 20) + sig + cal   mod 32 (5-bit wrap)
//
// Pipeline (one emitter enters per clock):
//   S1  channel map -> emitter (x, z); dx, dz; twin side bit
//   S2  dx^2, dz^2                (embedded multipliers)
//   S3  d2 = dx^2 + dz^2 + py^2
//   S4..S19  16-stage square root (isqrt_pipe)
//   S20 P = D * k; calibration RAM read
//   S21 phase + signature + calibration -> set_out/address/data_out
// Latency 21 clocks; a full pass is about 256 + 21 + 2 clocks.
//
// Bit-exact model: model/golden.py fixed_phases().

module focal_engine #(
    parameter CAL_FILE   = "cal_zero.hex",  // 256 x 5-bit, one hex value per line
    parameter WORD_ORDER = 0                // 0: channels 0..255 in order
                                            // 1: channel = {cnt[4:0], cnt[7:5]}, so each run of 32
                                            //    results fills one shared_gen RAM word
) (
    input  wire               clk,
    input  wire               rst,          // synchronous, active high

    // parameters, sampled when go = 1 and the engine is idle
    input  wire               go,
    input  wire signed [11:0] px,           // +-128 mm
    input  wire        [11:0] py,           // 0..255.9 mm (out of the array)
    input  wire signed [11:0] pz,           // +-128 mm
    input  wire               twin,         // 1 = twin trap (+16 steps where dx > 0)
    input  wire        [15:0] k,            // 2^20 / (4 lambda_mm), 30306 at 25 C

    // calibration RAM write port (load over serial later)
    input  wire               cal_we,
    input  wire        [7:0]  cal_addr,
    input  wire        [4:0]  cal_data,

    // to AllChannels, same timing as Distribute
    output reg                set_out = 1'b0,
    output reg         [7:0]  address,
    output reg         [7:0]  data_out,
    output reg                swap_out = 1'b0,

    output wire               busy,
    output reg                done = 1'b0   // one-clock pulse with swap_out
);
    // ------------------------------------------------------------ sequencer
    localparam IDLE = 2'd0, RUN = 2'd1, DRAIN = 2'd2, SWAP = 2'd3;
    reg [1:0] state = 2'd0;                 // power-up value (also used when rst is tied off)
    reg [7:0] cnt   = 8'd0;

    reg signed [11:0] px_r, pz_r;
    reg        [11:0] py_r;
    reg               twin_r;
    reg        [15:0] k_r;

    wire last_out;                          // last emitter leaves the pipe

    always @(posedge clk) begin
        if (rst) begin
            state <= IDLE;
            cnt   <= 8'd0;
        end else begin
            case (state)
                IDLE: if (go) begin
                    px_r <= px;  py_r <= py;  pz_r <= pz;
                    twin_r <= twin;  k_r <= k;
                    cnt   <= 8'd0;
                    state <= RUN;
                end
                RUN: begin
                    cnt <= cnt + 8'd1;
                    if (cnt == 8'd255) state <= DRAIN;
                end
                DRAIN: if (last_out) state <= SWAP;
                SWAP:  state <= IDLE;
            endcase
        end
    end

    assign busy = (state != IDLE);
    wire   issue = (state == RUN);
    wire [7:0] ch = WORD_ORDER ? {cnt[4:0], cnt[7:5]} : cnt;

    // ------------------------------------------------------------ S1: channel map
    // FPGA channel -> grid column (X) and row (Z). Blocks of 64 channels cover
    // 4 columns; groups of 8 cover 2 rows; the last 3 bits follow the PCB order.
    reg [1:0] dc;  reg dr;
    always @(*) begin
        case (ch[2:0])
            3'd0: begin dc = 2'd0; dr = 1'b0; end
            3'd1: begin dc = 2'd2; dr = 1'b0; end
            3'd2: begin dc = 2'd3; dr = 1'b0; end
            3'd3: begin dc = 2'd1; dr = 1'b1; end
            3'd4: begin dc = 2'd0; dr = 1'b1; end
            3'd5: begin dc = 2'd3; dr = 1'b1; end
            3'd6: begin dc = 2'd2; dr = 1'b1; end
            default: begin dc = 2'd1; dr = 1'b0; end
        endcase
    end
    wire [3:0] col = {ch[7:6], dc};
    wire [3:0] row = 4'd15 - {ch[5:3], 1'b0} - {3'd0, dr};

    // emitter position = index * 168 - 1260   (10.5 mm pitch, centred)
    wire signed [13:0] ex = $signed({2'b0, col, 7'b0} + {4'b0, col, 5'b0} + {6'b0, col, 3'b0}) - 14'sd1260;
    wire signed [13:0] ez = $signed({2'b0, row, 7'b0} + {4'b0, row, 5'b0} + {6'b0, row, 3'b0}) - 14'sd1260;

    reg signed [13:0] dx1, dz1;
    reg        [9:0]  tag1 = 10'd0;          // {valid, twin side, channel}
    always @(posedge clk) begin
        dx1  <= ex - px_r;
        dz1  <= ez - pz_r;
        tag1 <= {issue, twin_r & ((ex - px_r) > 14'sd0), ch};
    end

    // ------------------------------------------------------------ S2: squares
    reg [23:0] dx2, dz2, py2;
    reg [9:0]  tag2 = 10'd0;
    always @(posedge clk) begin
        dx2  <= dx1 * dx1;
        dz2  <= dz1 * dz1;
        py2  <= py_r * py_r;                 // constant during a pass
        tag2 <= tag1;
    end

    // ------------------------------------------------------------ S3: sum
    reg [25:0] d2;
    reg [9:0]  tag3 = 10'd0;
    always @(posedge clk) begin
        d2   <= dx2 + dz2 + py2;
        tag3 <= tag2;
    end

    // ------------------------------------------------------------ S4..S19: sqrt
    wire [15:0] dist;
    wire [9:0]  tag19;
    isqrt_pipe #(.OUT_W(16), .TAG_W(10)) u_sqrt (
        .clk(clk), .radicand({d2, 6'b0}), .tag_in(tag3),
        .root(dist), .tag_out(tag19));

    // ------------------------------------------------------------ S20: scale + cal read
    reg [4:0] cal_mem [0:255];
    initial $readmemh(CAL_FILE, cal_mem);
    always @(posedge clk)
        if (cal_we) cal_mem[cal_addr] <= cal_data;

    reg [31:0] prod;
    reg [4:0]  cal20;
    reg [9:0]  tag20 = 10'd0;
    always @(posedge clk) begin
        prod  <= dist * k_r;
        cal20 <= cal_mem[tag19[7:0]];
        tag20 <= tag19;
    end

    // ------------------------------------------------------------ S21: phase out
    // round-half-up of -(32 d / lambda): floor((2^19 - P) / 2^20), low 5 bits
    wire [24:0] t    = 25'd524288 - prod[24:0];
    wire [4:0]  base = t[24:20];
    wire [4:0]  ph   = base + {tag20[8], 4'b0} + cal20;

    always @(posedge clk) begin
        if (rst) begin
            set_out <= 1'b0;
        end else begin
            set_out  <= tag20[9];
            address  <= tag20[7:0];
            data_out <= {3'b0, ph};
        end
    end

    assign last_out = tag20[9] && (tag20[7:0] == 8'd255);

    // swap one clock after the last write (PhaseLine latches on set's edge)
    always @(posedge clk) begin
        swap_out <= (state == SWAP);
        done     <= (state == SWAP);
    end
endmodule
