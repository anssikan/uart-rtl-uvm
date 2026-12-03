
interface uart_serial_if (
    input logic PCLK,
    input logic PRESETn
);

    // ------------------------------------------------------------
    // setup

    timeunit 1ns; timeprecision 1ps;

    // UART serial pins
    logic serial_in = 1'b1;
    logic serial_out;

endinterface
