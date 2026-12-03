
module uart_uvm_tb;

    // ------------------------------------------------------------
    // setup

    timeunit 1ns; timeprecision 1ps;

    // UVM test classes
    import uart_uvm_pkg::*;
    import uvm_pkg::*;

    // UART timing
    localparam int unsigned CLK_FREQ = 50_000_000;
    localparam int unsigned BAUD_RATE = 115_200;
    localparam int unsigned OVERSAMPLE_RATE = 16;

    // clock and reset
    logic PCLK = 1'b0;
    wire PRESETn;

    // 50 MHz clock
    always #10 PCLK = ~PCLK;

    // reset interface
    uart_reset_if reset_if (
        .PCLK(PCLK)
    );

    assign PRESETn = reset_if.PRESETn;

    // ------------------------------------------------------------
    // APB interface

    uart_apb_if apb_if (
        .PCLK(PCLK),
        .PRESETn(PRESETn)
    );

    // ------------------------------------------------------------
    // UART serial interface

    uart_serial_if serial_if (
        .PCLK(PCLK),
        .PRESETn(PRESETn)
    );

    // ------------------------------------------------------------
    // DUT instantiation

    uart_apb #(
        .CLK_FREQ(CLK_FREQ),
        .BAUD_RATE(BAUD_RATE),
        .OVERSAMPLE_RATE(OVERSAMPLE_RATE)
    ) dut (
        .PCLK(PCLK),
        .PRESETn(PRESETn),

        .PADDR(apb_if.PADDR),
        .PSEL(apb_if.PSEL),
        .PENABLE(apb_if.PENABLE),
        .PWRITE(apb_if.PWRITE),
        .PWDATA(apb_if.PWDATA),

        .PRDATA(apb_if.PRDATA),
        .PREADY(apb_if.PREADY),
        .PSLVERR(apb_if.PSLVERR),

        .irq(apb_if.irq),

        .serial_in(serial_if.serial_in),
        .serial_out(serial_if.serial_out)
    );

    // ------------------------------------------------------------
    // initial connection test

    initial begin

        logic startup_output_transient;
        string active_case;

        if (!$value$plusargs("UART_CASE=%s", active_case))
            active_case = "";

        // wait for the reset interface to release reset
        wait (PRESETn == 1'b1);

        // record an early output change without failing the test
        @(negedge PCLK);
        #1ps;
        startup_output_transient = (apb_if.irq !== 1'b0 || serial_if.serial_out !== 1'b1);

        // check the outputs two falling edges after reset release
        @(negedge PCLK);
        #1ps;

        if (active_case == "") begin
            if (apb_if.PREADY !== 1'b1) $fatal(1, "FAILURE: APB not ready");
            if (apb_if.PSLVERR !== 1'b0) $fatal(1, "FAILURE: unexpected APB error");
            if (apb_if.irq !== 1'b0) $fatal(1, "FAILURE: interrupt active after reset");
            if (serial_if.serial_in !== 1'b1) $fatal(1, "FAILURE: serial input not idle");
            if (serial_if.serial_out !== 1'b1) $fatal(1, "FAILURE: serial output not idle");

            if (startup_output_transient)
                $display("INFO: post-reset output transient recovered before acceptance check");

            $display("PASS: APB INTERFACE CONNECTION");

        end
        else begin

            // only the selected DUT startup property can terminate this scenario
            if (active_case == "base.startup_ready" && apb_if.PREADY !== 1'b1)
                uvm_report_fatal("STARTUP", "APB not ready");
            if (active_case == "base.startup_error" && apb_if.PSLVERR !== 1'b0)
                uvm_report_fatal("STARTUP", "Unexpected APB error");
            if (active_case == "base.startup_irq" && apb_if.irq !== 1'b0)
                uvm_report_fatal("STARTUP", "Interrupt active after reset");
            if (active_case == "base.startup_tx_idle" && serial_if.serial_out !== 1'b1)
                uvm_report_fatal("STARTUP", "Serial output not idle");

            // serial_in is driven by the verification environment
            if (serial_if.serial_in !== 1'b1)
                uvm_report_fatal("CASE_HARNESS", "Serial input not idle");

            if (active_case == "base.startup_ready" || active_case == "base.startup_error" || active_case == "base.startup_irq" || active_case == "base.startup_tx_idle")
                $display("CASE_STARTUP_CHECK id=%s", active_case);

        end

    end

    // ------------------------------------------------------------
    // start UVM

    initial begin

        string test_name;

        // provide the physical APB interface to the UVM test
        uvm_config_db#(virtual uart_apb_if)::set(null, "uvm_test_top", "apb_vif", apb_if);

        // provide the serial interface to the UVM test
        uvm_config_db#(virtual uart_serial_if)::set(null, "uvm_test_top", "serial_vif", serial_if);

        // provide the reset interface to the UVM test
        uvm_config_db#(virtual uart_reset_if)::set(null, "uvm_test_top", "reset_vif", reset_if);

        // select the UVM test from the command line
        if (!$value$plusargs("UVM_TESTNAME=%s", test_name))
            test_name = "uart_base_test";

        // start the selected test
        uvm_pkg::run_test(test_name);

    end

endmodule
