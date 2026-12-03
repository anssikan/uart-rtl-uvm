
interface uart_reset_if (
    input logic PCLK
);

    // ------------------------------------------------------------
    // setup

    timeunit 1ns; timeprecision 1ps;

    // reset control
    logic initial_reset_released = 1'b0;
    logic reset_requested = 1'b0;

    // keep reset low until startup is complete or while a test requests it
    wire PRESETn = initial_reset_released && !reset_requested;

    // ------------------------------------------------------------
    // initial reset

    initial begin

        repeat (2) @(negedge PCLK);
        initial_reset_released = 1'b1;

    end

    // ------------------------------------------------------------
    // reset during operation

    task automatic pulse_reset(input int unsigned clock_cycles = 3);

        @(negedge PCLK);
        reset_requested = 1'b1;

        repeat (clock_cycles) @(negedge PCLK);
        reset_requested = 1'b0;

    endtask

endinterface
