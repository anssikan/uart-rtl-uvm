
interface uart_apb_if (
    input logic PCLK,
    input logic PRESETn
);

    // ------------------------------------------------------------
    // setup

    timeunit 1ns; timeprecision 1ps;

    // APB master signals
    logic [7:0] PADDR;
    logic PSEL;
    logic PENABLE;
    logic PWRITE;
    logic [31:0] PWDATA;

    // APB slave signals
    logic [31:0] PRDATA;
    logic PREADY;
    logic PSLVERR;

    // interrupt output
    logic irq;

    // ------------------------------------------------------------
    // APB sampling

    // sample the bus just before the rising edge
    clocking sample_cb @(posedge PCLK);
        default input #1step;
        input PRESETn, PADDR, PSEL, PENABLE, PWRITE, PWDATA;
        input PRDATA, PREADY, PSLVERR, irq;
    endclocking

endinterface
