
module uart_baud_gen #(
    parameter int unsigned CLK_FREQ = 50_000_000,
    parameter int unsigned BAUD_RATE = 115_200,
    parameter int unsigned OVERSAMPLE_RATE = 16
) (
    input logic clk,
    input logic rst_n,

    output logic baud_tick,
    output logic oversample_tick
);

    timeunit 1ns; timeprecision 1ps;

    // timing parameters
    localparam int unsigned BAUD_PHASE_CLKS = (CLK_FREQ + BAUD_RATE / 2) / BAUD_RATE;
    localparam int unsigned OVERSAMPLE_FREQ = BAUD_RATE * OVERSAMPLE_RATE;
    
    // counters for baud phase and varying oversample phase
    logic [$clog2(BAUD_PHASE_CLKS)-1:0] baud_phase_counter;
    logic [$clog2(CLK_FREQ)-1:0] oversample_phase_counter;

    // ------------------------------------------------------------
    // baud tick generation

    // count the clocks within each baud period
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            baud_phase_counter <= '0;
        else if (baud_phase_counter == $bits(baud_phase_counter)'(BAUD_PHASE_CLKS - 1))
            baud_phase_counter <= '0;
        else
            baud_phase_counter <= baud_phase_counter + 1'b1;
    end

    // tick high at the end of each baud period
    assign baud_tick = (baud_phase_counter == $bits(baud_phase_counter)'(BAUD_PHASE_CLKS - 1));

    // ------------------------------------------------------------
    // oversample tick generation

    // accumulate phase but keep the remainder after each tick
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            oversample_phase_counter <= '0;
        else if (oversample_tick)
            oversample_phase_counter <= $bits(oversample_phase_counter)'(int'(oversample_phase_counter) + OVERSAMPLE_FREQ - CLK_FREQ);
        else
            oversample_phase_counter <= $bits(oversample_phase_counter)'(oversample_phase_counter + OVERSAMPLE_FREQ);
    end

    // tick when the next addition reaches the clock frequency
    assign oversample_tick = (oversample_phase_counter >= $bits(oversample_phase_counter)'(CLK_FREQ - OVERSAMPLE_FREQ));

endmodule
