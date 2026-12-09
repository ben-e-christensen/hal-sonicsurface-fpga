// AllChannels_shared.v -- drop-in replacement for the stock src/AllChannels.vhd.
//
// Same entity name and ports, so the stock schematic (QuadrupleBuffer.bdf)
// binds to it unchanged: remove AllChannels.vhd from the project, add this
// file and its dependencies (shared_gen.v; focal_engine.v and isqrt_pipe.v
// when USE_ENGINE = 1).
//
// Inside:
//   * shared_gen: phases in block RAM + 32 shared generators on the 10.24 MHz
//     clock, replacing 256 PhaseLines on the derived 1.28 MHz clock.
//   * stream path (Ultraino / hal-control phase frames, unchanged upstream):
//     the stock Distribute's set/swap are edge-detected on the system clock
//     and become lane writes / swaps.
//   * USE_ENGINE = 1: the Focal Point Engine
//       - computes the power-up focal point (parameters below) about 6.4 ms
//         after configuration and swaps it in;
//       - computes every live focal point sent over UART (252 command, see
//         Distribute_hal.v). Distribute passes the 7 payload bytes on the
//         phase/address bus tagged with phase[7:6] = 2'b11; they are
//         collected here and, on the last one, the engine is started.
//     Streaming phase frames from the PC still works at any time.

module AllChannels #(
    parameter NBLOCKS    = 256,            // kept for compatibility with the .bdf symbol
`ifdef HAL_ENGINE
    parameter USE_ENGINE = 1,              // Quartus: VERILOG_MACRO "HAL_ENGINE=1" in the .qsf
`else
    parameter USE_ENGINE = 0,
`endif
    // power-up focal point, 1/16 mm (y = out from the array face).
    // Set from the build with VERILOG_MACRO HAL_FX=..., HAL_FY=..., HAL_FZ=..., HAL_TWIN=...
`ifdef HAL_FX
    parameter FX = `HAL_FX,
`else
    parameter FX = 0,
`endif
`ifdef HAL_FY
    parameter FY = `HAL_FY,
`else
    parameter FY = 1280,                   // 80 mm
`endif
`ifdef HAL_FZ
    parameter FZ = `HAL_FZ,
`else
    parameter FZ = 0,
`endif
`ifdef HAL_TWIN
    parameter TWIN = `HAL_TWIN,
`else
    parameter TWIN = 1,
`endif
    parameter K    = 30306,                // 2^20 / (4 * 8.65 mm)
    parameter CAL_FILE = "hal_cal.hex"     // board calibration, in the Quartus project folder
) (
    input  wire        clk8,               // 10.24 MHz system clock
    input  wire        clk,                // stock 1.28 MHz derived clock: no longer used
    input  wire [7:0]  counter,
    input  wire        swap,
    input  wire [7:0]  phase,
    input  wire        set,
    input  wire [7:0]  address,
    output wire [31:0] data_out
);
    // ------------------------------------------------ stream path (from Distribute)
    reg set_d = 1'b0, swap_d = 1'b0;
    always @(posedge clk8) begin
        set_d  <= set;
        swap_d <= swap;
    end
    wire set_edge    = set  & ~set_d;
    wire tunnel      = (phase[7:6] == 2'b11);   // focal point payload, not a phase
    wire stream_we   = set_edge & ~tunnel;
    wire pt_byte     = set_edge &  tunnel;
    wire stream_swap = swap & ~swap_d;

    // ------------------------------------------------ engine path
    wire         word_we;
    wire [2:0]   word_addr;
    wire [191:0] word_data;
    wire         eng_swap;

    generate
        if (USE_ENGINE) begin : eng
            // ---- focal point registers: power-up value, then live points
            reg [11:0] fx = FX[11:0], fy = FY[11:0], fz = FZ[11:0];
            reg        ftw = TWIN[0];
            reg [5:0]  b0, b1, b2, b3, b4;          // payload bytes 0..4 (5 is used directly)
            reg [5:0]  b5;
            reg        pend = 1'b0;                 // a point waits for the engine

            // one-shot start after power-up (2^16 clocks = 6.4 ms)
            reg [16:0] boot = 17'd0;
            always @(posedge clk8) if (!boot[16]) boot <= boot + 17'd1;

            wire e_busy;
            wire go = pend & ~e_busy;

            always @(posedge clk8) begin
                if (boot == 17'h0FFFF) pend <= 1'b1;
                if (pt_byte) begin
                    case (address[2:0])
                        3'd0: b0 <= phase[5:0];
                        3'd1: b1 <= phase[5:0];
                        3'd2: b2 <= phase[5:0];
                        3'd3: b3 <= phase[5:0];
                        3'd4: b4 <= phase[5:0];
                        3'd5: b5 <= phase[5:0];
                        3'd6: begin
                            fx   <= {b0, b1};
                            fy   <= {b2, b3};
                            fz   <= {b4, b5};
                            ftw  <= phase[0];
                            pend <= 1'b1;
                        end
                        default: ;
                    endcase
                end
                if (go && !(pt_byte && address[2:0] == 3'd6)) pend <= 1'b0;
            end

            wire       e_set, e_swap, e_done;
            wire [7:0] e_addr, e_data;
            focal_engine #(.CAL_FILE(CAL_FILE), .WORD_ORDER(1)) u_engine (
                .clk(clk8), .rst(1'b0), .go(go),
                .px(fx), .py(fy), .pz(fz),
                .twin(ftw), .k(K[15:0]),
                .cal_we(1'b0), .cal_addr(8'd0), .cal_data(5'd0),
                .set_out(e_set), .address(e_addr), .data_out(e_data),
                .swap_out(e_swap), .busy(e_busy), .done(e_done));

            // word assembler: in WORD_ORDER the engine emits word j's 32 lanes
            // (channel = lane*8 + j) on consecutive clocks, lane 0 first
            reg [185:0] acc;
            always @(posedge clk8) if (e_set) acc <= {e_data[5:0], acc[185:6]};
            assign word_we   = e_set && (e_addr[7:3] == 5'd31);
            assign word_addr = e_addr[2:0];
            assign word_data = {e_data[5:0], acc};
            assign eng_swap  = e_swap;
        end else begin : no_eng
            assign word_we   = 1'b0;
            assign word_addr = 3'd0;
            assign word_data = 192'd0;
            assign eng_swap  = 1'b0;
        end
    endgenerate

    shared_gen u_gen (
        .clk(clk8), .counter(counter),
        .word_we(word_we), .word_addr(word_addr), .word_data(word_data),
        .lane_we(stream_we), .lane_ch(address), .lane_phase(phase[5:0]),
        .swap(stream_swap | eng_swap),
        .data_out(data_out));
endmodule
