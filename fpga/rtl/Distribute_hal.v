// Distribute_hal.v -- drop-in replacement for the stock src/Distribute.vhd,
// adding a "focal point" command next to the stock phase stream.
//
// Same entity name and ports as the stock block, so QuadrupleBuffer.bdf binds
// to it unchanged (build_hal.sh removes src/Distribute.vhd from the project).
//
// Stock behaviour, byte for byte (UART bytes in, one per byte_in pulse):
//   254         start of a phase frame (board enabled only): byte counter = 0
//   253         swap: commit the pending phases
//   150 / 151   debug: shift clocks off / on
//   192 / 193   board primary (enable) / secondary (disable)
//   other       phase for channel = byte counter (counter++); 32 = off,
//               otherwise (byte + calibration[channel]) mod 32
// Calibration now comes from CAL_FILE (hal_cal.hex, made by build_hal.sh from
// the calibrated stock Distribute.vhd) instead of a VHDL constant.
//
// New: focal point command, 8 bytes:
//   252, x_hi, x_lo, y_hi, y_lo, z_hi, z_lo, flags
//   x, y, z are 12-bit values in 1/16 mm (x, z two's complement), sent as two
//   6-bit halves so every payload byte is < 64 and can never be mistaken for a
//   stock control byte. flags bit 0 = twin trap.
// Each payload byte is passed to AllChannels over the existing phase/address
// bus with data_out[7:6] = 2'b11, address = payload index (0..6). Stock phase
// data never has those bits set (it is masked to 5 bits, or 32), so
// AllChannels can tell them apart without any change to the schematic.
// A byte >= 64 in the middle of a point command aborts it and is handled as a
// normal stock byte, so a lost byte cannot leave the decoder stuck.

module Distribute #(
    parameter CAL_FILE = "hal_cal.hex"
) (
    input  wire       CLK,
    input  wire       byte_in,
    input  wire [7:0] q_in,
    output wire       swap_out,
    output wire       set_out,
    output wire       multiplex_out,
    output wire [7:0] data_out,
    output wire [7:0] address,
    output wire       debug_swap,
    output wire       debug_reset,
    output wire       debug_onShiftClocks
);
    // Power-up values live on internal registers, not on the port declarations:
    // Quartus II 13.1 ignores "output reg x = 1" initialisers, and
    // debug_onShiftClocks gates the transducer shift clocks in the schematic,
    // so it MUST power up high (as the stock VHDL does).
    reg       swap_r = 1'b0, set_r = 1'b0, dswap_r = 1'b0, shift_on = 1'b1;
    reg [7:0] data_r = 8'd0, addr_r = 8'd0;
    assign swap_out            = swap_r;
    assign set_out             = set_r;
    assign data_out            = data_r;
    assign address             = addr_r;
    assign debug_swap          = dswap_r;
    assign debug_onShiftClocks = shift_on;

    reg [4:0] cal [0:255];
    initial $readmemh(CAL_FILE, cal);

    reg       board_enable = 1'b1;
    reg [8:0] byte_counter = 9'd0;        // stock: integer range 0 to 256
    reg       pt_mode = 1'b0;             // inside a focal point command
    reg [2:0] pt_idx  = 3'd0;

    assign multiplex_out = 1'b0;          // never driven in the stock design
    assign debug_reset   = board_enable;

    wire [7:0] ch = byte_counter[7:0];

    always @(posedge CLK) begin
        if (byte_in) begin
            if (pt_mode && q_in < 8'd64) begin
                // focal point payload byte -> tunnel to AllChannels
                set_r    <= 1'b1;
                swap_r   <= 1'b0;
                addr_r   <= {5'd0, pt_idx};
                data_r   <= {2'b11, q_in[5:0]};
                pt_idx   <= pt_idx + 3'd1;
                if (pt_idx == 3'd6) pt_mode <= 1'b0;
            end else begin
                pt_mode <= 1'b0;
                if (q_in == 8'd254 && board_enable) begin          // start phases
                    byte_counter <= 9'd0;
                    swap_r   <= 1'b0;
                    set_r    <= 1'b0;
                end else if (q_in == 8'd253) begin                 // swap
                    dswap_r <= ~dswap_r;
                    set_r    <= 1'b0;
                    swap_r   <= 1'b1;
                    byte_counter <= 9'd0;
                end else if (q_in == 8'd150) begin
                    shift_on <= 1'b0;
                end else if (q_in == 8'd151) begin
                    shift_on <= 1'b1;
                end else if (q_in == 8'd192) begin
                    board_enable <= 1'b1;
                end else if (q_in == 8'd193) begin
                    board_enable <= 1'b0;
                end else if (q_in == 8'd252 && board_enable) begin // new: focal point
                    pt_mode  <= 1'b1;
                    pt_idx   <= 3'd0;
                    set_r    <= 1'b0;
                    swap_r   <= 1'b0;
                end else if (board_enable) begin                   // phase for the delay lines
                    addr_r   <= ch;
                    swap_r   <= 1'b0;
                    set_r    <= 1'b1;
                    byte_counter <= byte_counter + 9'd1;
                    if (q_in == 8'd32)
                        data_r   <= q_in;                          // 32 = off, no correction
                    else
                        data_r   <= (q_in + {3'd0, cal[ch]}) & 8'h1F;
                end
            end
        end else begin
            swap_r   <= 1'b0;
            set_r    <= 1'b0;
        end
    end
endmodule
