
module uart_uvm_smoke_tb;

    // ------------------------------------------------------------
    // setup

    timeunit 1ns; timeprecision 1ps;

    // import UVM classes and macros
    import uvm_pkg::*;
    `include "uvm_macros.svh"

    // ------------------------------------------------------------
    // UVM smoke test

    class uart_uvm_smoke_test extends uvm_test;

        `uvm_component_utils(uart_uvm_smoke_test)

        // constructor
        function new(string name = "uart_uvm_smoke_test", uvm_component parent = null);
            super.new(name, parent);
        endfunction

        // main test execution
        task run_phase(uvm_phase phase);

            phase.raise_objection(this);

            `uvm_info("UART_SMOKE", "UVM test started", UVM_LOW)

            #20;

            `uvm_info("UART_SMOKE", "UVM test completed", UVM_LOW)

            phase.drop_objection(this);

        endtask

    endclass

    // ------------------------------------------------------------
    // start UVM

    initial begin
        run_test("uart_uvm_smoke_test");
    end

endmodule
