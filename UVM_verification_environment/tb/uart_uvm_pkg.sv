
package uart_uvm_pkg;

    // ------------------------------------------------------------
    // setup

    timeunit 1ns; timeprecision 1ps;

    import uvm_pkg::*;
    `include "uvm_macros.svh"

    // separate callbacks for decoded TX and RX frames
    `uvm_analysis_imp_decl(_uart_tx)
    `uvm_analysis_imp_decl(_uart_rx)

    // transaction types
    `include "uart_apb_transaction.svh"
    `include "uart_serial_transaction.svh"

    // UART serial components
    `include "uart_serial_sequencer.svh"
    `include "uart_serial_rx_driver.svh"
    `include "uart_serial_tx_monitor.svh"
    `include "uart_serial_rx_monitor.svh"
    `include "uart_serial_agent.svh"
    `include "uart_serial_rx_sequence.svh"

    // APB components
    `include "uart_apb_sequencer.svh"
    `include "uart_apb_driver.svh"
    `include "uart_apb_monitor.svh"
    `include "uart_apb_agent.svh"

    // scoreboard, coverage and environment
    `include "uart_apb_scoreboard.svh"
    `include "uart_functional_coverage.svh"
    `include "uart_environment.svh"

    // APB sequences
    `include "uart_apb_ctrl_sequence.svh"
    `include "uart_apb_access_sequence.svh"
    `include "uart_apb_rx_read_sequence.svh"
    `include "uart_apb_tx_sequence.svh"

    // ------------------------------------------------------------
    // base UVM test

    class uart_base_test extends uvm_test;

        `uvm_component_utils(uart_base_test)

        // APB interface handle
        virtual uart_apb_if apb_vif;

        // UART serial interface handle
        virtual uart_serial_if serial_vif;

        // reset interface handle
        virtual uart_reset_if reset_vif;

        // UART environment
        uart_environment uart_env;

        // one independently selected scenario, or the complete regression
        string active_case = "";
        int unsigned selected_case_count = 0;

        // ------------------------------------------------------------
        // scenario selection

        function bit case_selected(input string case_name);

            if (active_case == "")
                return 1;

            if (active_case == case_name) begin
                selected_case_count++;
                return 1;
            end

            return 0;

        endfunction

        function void begin_case();

            if (active_case != "")
                $display("CASE_BEGIN id=%s", active_case);

        endfunction

        function void finish_case();

            if (active_case != "") begin
                if (selected_case_count != 1)
                    `uvm_fatal("CASE_SELECTION", $sformatf("Expected one selected scenario: id=%s count=%0d", active_case, selected_case_count))

                $display("CASE_END id=%s", active_case);
            end

        endfunction

        // constructor
        function new(string name = "uart_base_test", uvm_component parent = null);
            super.new(name, parent);
        endfunction

        // ------------------------------------------------------------
        // build phase

        function void build_phase(uvm_phase phase);

            super.build_phase(phase);

            // read the optional scenario selector
            if (!$value$plusargs("UART_CASE=%s", active_case))
                active_case = "";

            if (!uvm_config_db#(virtual uart_apb_if)::get(this, "", "apb_vif", apb_vif))
                `uvm_fatal("NO_APB_VIF", "APB virtual interface was not provided")

            if (!uvm_config_db#(virtual uart_serial_if)::get(this, "", "serial_vif", serial_vif) || serial_vif == null)
                `uvm_fatal("NO_SERIAL_VIF", "UART serial interface was not provided")

            if (!uvm_config_db#(virtual uart_reset_if)::get(this, "", "reset_vif", reset_vif) || reset_vif == null)
                `uvm_fatal("NO_RESET_VIF", "UART reset interface was not provided")

            // provide the interface to the UART environment
            uvm_config_db#(virtual uart_apb_if)::set(this, "uart_env", "apb_vif", apb_vif);

            // provide the serial interface to the UART environment
            uvm_config_db#(virtual uart_serial_if)::set(this, "uart_env", "serial_vif", serial_vif);

            // create the UART environment
            uart_env = uart_environment::type_id::create("uart_env", this);

        endfunction

        // ------------------------------------------------------------
        // run phase

        task run_phase(uvm_phase phase);

            uart_apb_transaction transaction;
            uart_serial_transaction serial_transaction;
            uart_apb_ctrl_sequence ctrl_sequence;
            uart_serial_rx_sequence serial_rx_sequence;
            uart_apb_rx_read_sequence rx_read_sequence;
            uart_apb_tx_sequence tx_sequence;

            phase.raise_objection(this);
            begin_case();

            //////////////////////////////////////////////////
            //////////////// APB TRANSACTION /////////////////
            //////////////////////////////////////////////////

            // create one APB write transaction
            transaction = uart_apb_transaction::type_id::create("transaction");

            transaction.address = 8'h00;
            transaction.is_write = 1'b1;
            transaction.write_data = 32'b00000000_00000000_00000000_00000101;

            // check the transaction fields
            if (transaction.address !== 8'h00 || transaction.is_write !== 1'b1 ||
                transaction.write_data !== 32'b00000000_00000000_00000000_00000101)
                `uvm_fatal("APB_TRANSACTION", "Transaction fields incorrect")

            `uvm_info("APB_TRANSACTION", "APB transaction created successfully", UVM_LOW)

            //////////////////////////////////////////////////
            /////////////// SERIAL TRANSACTION ///////////////
            //////////////////////////////////////////////////

            // create one UART serial transaction
            serial_transaction = uart_serial_transaction::type_id::create("serial_transaction");

            serial_transaction.data = 8'b10100101;
            serial_transaction.parity_enable = 1'b1;
            serial_transaction.parity_odd = 1'b0;
            serial_transaction.two_stop_bits = 1'b1;

            // check the UART frame fields
            if (serial_transaction.data !== 8'b10100101 || serial_transaction.parity_enable !== 1'b1 ||
                serial_transaction.parity_odd !== 1'b0 || serial_transaction.two_stop_bits !== 1'b1)
                `uvm_fatal("SERIAL_TRANSACTION", "UART serial transaction fields incorrect")

            `uvm_info("SERIAL_TRANSACTION", "UART serial transaction created successfully", UVM_LOW)

            `uvm_info("UART_BASE", "UVM test started", UVM_LOW)

            //////////////////////////////////////////////////
            ////////////// INTERFACE CONNECTION //////////////
            //////////////////////////////////////////////////

            // wait for reset to be released
            wait (apb_vif.PRESETn == 1'b1);

            // wait until the testbench connection check has completed
            repeat (3) @(negedge apb_vif.PCLK);
            if (active_case == "") begin

                // check DUT outputs through the virtual interface
                if (apb_vif.PREADY !== 1'b1) `uvm_fatal("APB_VIF", "APB not ready after reset")
                if (apb_vif.irq !== 1'b0) `uvm_fatal("APB_VIF", "Unexpected interrupt after reset")

                `uvm_info("APB_VIF", "APB virtual interface connected", UVM_LOW)

                // check the UART serial idle state
                if (serial_vif.serial_in !== 1'b1)
                    `uvm_fatal("SERIAL_VIF", "UART serial input is not idle")

                if (serial_vif.serial_out !== 1'b1)
                    `uvm_fatal("SERIAL_VIF", "UART serial output is not idle")

                `uvm_info("SERIAL_VIF", "UART serial virtual interface connected", UVM_LOW)
            end
            else begin
                // startup outputs are also sampled in the top-level testbench
                if (case_selected("base.startup_ready")) begin
                    if (apb_vif.PREADY !== 1'b1)
                        `uvm_fatal("APB_VIF", "APB not ready after reset")
                end
                if (case_selected("base.startup_error"))
                    `uvm_info("STARTUP", "PSLVERR startup sample checked by top-level testbench", UVM_LOW)
                if (case_selected("base.startup_irq")) begin
                    if (apb_vif.irq !== 1'b0)
                        `uvm_fatal("APB_VIF", "Unexpected interrupt after reset")
                end
                if (case_selected("base.startup_tx_idle")) begin
                    if (serial_vif.serial_out !== 1'b1)
                        `uvm_fatal("SERIAL_VIF", "UART serial output is not idle")
                end
            end

            //////////////////////////////////////////////////
            ///////////////// CTRL REGISTER //////////////////
            //////////////////////////////////////////////////

            if (case_selected("base.ctrl")) begin

                // create and start the CTRL register sequence
                ctrl_sequence = uart_apb_ctrl_sequence::type_id::create("ctrl_sequence");
                ctrl_sequence.start(uart_env.apb_agent.apb_sequencer);

                // confirm both CTRL accesses reached the scoreboard
                if (uart_env.apb_scoreboard.ctrl_write_count != 1 || uart_env.apb_scoreboard.ctrl_read_count != 1)
                    `uvm_fatal("APB_SCOREBOARD", "Expected one CTRL write and one CTRL read")

                `uvm_info("APB_SCOREBOARD", "CTRL scoreboard transaction counts passed", UVM_LOW)

            end

            //////////////////////////////////////////////////
            ///////////////// UART RECEPTION /////////////////
            //////////////////////////////////////////////////

            if (case_selected("base.rx")) begin

                if (active_case != "") begin
                    ctrl_sequence = uart_apb_ctrl_sequence::type_id::create("ctrl_sequence");
                    ctrl_sequence.start(uart_env.apb_agent.apb_sequencer);
                end

                // create and start the UART RX sequence
                serial_rx_sequence = uart_serial_rx_sequence::type_id::create("serial_rx_sequence");

                serial_rx_sequence.start(uart_env.serial_agent.serial_sequencer);

                // check the serial input returns to idle
                if (serial_vif.serial_in !== 1'b1)
                    `uvm_fatal("SERIAL_RX", "UART serial input did not return to idle")

                `uvm_info("SERIAL_RX", "UART serial input returned to idle", UVM_LOW)

                // read and verify the received UART byte
                rx_read_sequence = uart_apb_rx_read_sequence::type_id::create("rx_read_sequence");

                rx_read_sequence.start(uart_env.apb_agent.apb_sequencer);

                // verify the independently observed RX frame
                if (uart_env.apb_scoreboard.rx_checked_count != 1 || uart_env.apb_scoreboard.expected_rx_queue.size() != 0)
                    `uvm_fatal("RX_SCOREBOARD", "RX scoreboard transaction counts incorrect")

                `uvm_info("RX_SCOREBOARD", "RX scoreboard transaction counts passed", UVM_LOW)

            end

            //////////////////////////////////////////////////
            /////////////// UART TRANSMISSION ////////////////
            //////////////////////////////////////////////////

            if (case_selected("base.tx")) begin

                if (active_case != "") begin
                    ctrl_sequence = uart_apb_ctrl_sequence::type_id::create("ctrl_sequence");
                    ctrl_sequence.start(uart_env.apb_agent.apb_sequencer);
                end

                // submit one TXDATA write
                tx_sequence = uart_apb_tx_sequence::type_id::create("tx_sequence");

                tx_sequence.start(uart_env.apb_agent.apb_sequencer);

                // wait for the scoreboard to verify the transmitted frame
                fork
                    begin
                        wait (uart_env.apb_scoreboard.tx_checked_count == 1);
                    end

                    begin
                        #200us;
                        `uvm_fatal("UART_TX", "Timed out waiting for TX frame verification")
                    end
                join_any

                disable fork;

                // confirm that all expected frames were consumed
                if (uart_env.apb_scoreboard.expected_tx_queue.size() != 0)
                    `uvm_fatal("UART_TX", "Expected TX frames remain unchecked")

                `uvm_info("UART_TX", "UART transmission verified successfully", UVM_LOW)

            end

            if (active_case == "")
                `uvm_info("UART_BASE", "UVM test completed", UVM_LOW)

            finish_case();

            phase.drop_objection(this);

        endtask

    endclass

    // ------------------------------------------------------------
    // regression tests

    `include "uart_modes_test.svh"
    `include "uart_fifo_test.svh"
    `include "uart_error_irq_test.svh"
    `include "uart_reset_test.svh"
    `include "uart_timing_test.svh"

endpackage
