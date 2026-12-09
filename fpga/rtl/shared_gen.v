// shared_gen.v -- 32 shared phase generators replacing the stock bank of
// 256 PhaseLines (AllChannels).
//
// The board serialises 8 channels onto each of 32 wires: on every 10.24 MHz
// clock, wire w carries channel w*8 + counter[2:0]. So instead of 256
// always-running generators, one generator per wire evaluates "is this
// channel's output high now?" for its 8 channels in turn.
//
// Phases live in block RAM, organised to match that access pattern:
//   word j (0..7) = phases of channels {w*8 + j : w = 0..31}, 32 lanes x 6 bits
//   two banks (active / pending) -> 16 words x 192 bits
// Every clock one whole word is read, giving all 32 generators their phase.
//
// Steady-state output is identical to the stock design (tb_gen_equiv.v):
// a channel with phase p (0..31) is high for the 16 phase steps after step p;
// phases 32..63 are off. The stock generators also keep a per-channel pulse
// counter, so for less than one period after a swap the two can differ; this
// design switches cleanly to the new phase instead.
//
// Writes go to the pending bank:
//   word port: a whole 192-bit word in one clock (from the focal engine)
//   lane port: one channel (from the UART stream path); read-modify-write,
//              so lane writes must be at least 2 clocks apart
// swap exchanges the banks at the next phase-step boundary of the stock
// PhaseLine clock (counter[2:0] going 3 -> 4), like the stock double buffer.

module shared_gen (
    input  wire         clk,          // 10.24 MHz system clock
    input  wire [7:0]   counter,      // stock free-running counter

    input  wire         word_we,
    input  wire [2:0]   word_addr,
    input  wire [191:0] word_data,

    input  wire         lane_we,
    input  wire [7:0]   lane_ch,
    input  wire [5:0]   lane_phase,

    input  wire         swap,
    output reg  [31:0]  data_out
);
    // ------------------------------------------------------------ phase RAM
    reg [191:0] mem [0:15];
    integer n;
    initial begin
        for (n = 0; n < 16; n = n + 1) mem[n] = 192'd0;   // power-up: all on, phase 0 (as stock)
        data_out = 32'd0;
    end

    reg active = 1'b0;        // bank the generators read
    reg swap_req = 1'b0;

    // port A: generator read, one word ahead of the counter
    wire [2:0] rd_j = counter[2:0] + 3'd1;
    reg  [191:0] qa;
    always @(posedge clk) qa <= mem[{active, rd_j}];

    // port B: word write, or lane read-modify-write, into the pending bank
    reg        rmw = 1'b0;
    reg [7:0]  rmw_ch;
    reg [5:0]  rmw_phase;
    reg [191:0] qb;

    wire [3:0] addr_b = rmw     ? {~active, rmw_ch[2:0]} :
                        word_we ? {~active, word_addr}   :
                                  {~active, lane_ch[2:0]};
    reg [191:0] merged;
    always @(*) begin
        merged = qb;
        merged[rmw_ch[7:3]*6 +: 6] = rmw_phase;
    end
    wire         we_b = rmw | word_we;
    wire [191:0] d_b  = rmw ? merged : word_data;

    always @(posedge clk) begin
        if (we_b) mem[addr_b] <= d_b;
        qb <= mem[addr_b];
    end

    always @(posedge clk) begin
        rmw <= lane_we & ~rmw;
        if (lane_we) begin rmw_ch <= lane_ch; rmw_phase <= lane_phase; end
    end

    // bank swap at the stock PhaseLine clock edge
    always @(posedge clk) begin
        if (swap) swap_req <= 1'b1;
        if ((swap_req | swap) && counter[2:0] == 3'd3) begin
            active   <= ~active;
            swap_req <= 1'b0;
        end
    end

    // ------------------------------------------------------------ generators
    // step of the most recent PhaseLine clock edge (edges at counter[2:0] = 4)
    wire [4:0] m = counter[7:3] - {4'd0, (counter[2:0] < 3'd4)};

    genvar w;
    generate
        for (w = 0; w < 32; w = w + 1) begin : gens
            wire [5:0] p = qa[w*6 +: 6];
            wire [4:0] d = m - p[4:0] - 5'd1;      // steps since the pulse started
            always @(posedge clk) data_out[w] <= ~p[5] & ~d[4];
        end
    endgenerate
endmodule
