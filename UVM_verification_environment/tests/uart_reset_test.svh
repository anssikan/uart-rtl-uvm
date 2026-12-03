
class uart_reset_test extends uart_base_test;

    `uvm_component_utils(uart_reset_test)

    // UART timing
    localparam int unsigned CLK_FREQ = 50_000_000;
    localparam int unsigned BAUD_RATE = 115_200;
    localparam int unsigned BAUD_PHASE_CLKS = (CLK_FREQ + BAUD_RATE / 2) / BAUD_RATE;

    // ------------------------------------------------------------
    // constructor

    function new(string name = "uart_reset_test", uvm_component parent = null);
        super.new(name, parent);
    endfunction

    // ------------------------------------------------------------
    // APB register write

    task automatic write_register(input logic [7:0] address, input logic [31:0] data);

        uart_apb_access_sequence request;

        request = uart_apb_access_sequence::type_id::create("write_request");

        request.address = address;
        request.is_write = 1'b1;
        request.write_data = data;

        request.start(uart_env.apb_agent.apb_sequencer);

        if (request.slave_error !== 1'b0)
            `uvm_fatal("RESET_APB", $sformatf("APB write failed: address=%02h", address))

    endtask

    // ------------------------------------------------------------
    // APB register read

    task automatic read_register(input logic [7:0] address, input logic [31:0] expected_data, input logic expected_error = 1'b0);

        uart_apb_access_sequence request;

        request = uart_apb_access_sequence::type_id::create("read_request");

        request.address = address;
        request.is_write = 1'b0;
        request.write_data = '0;

        request.start(uart_env.apb_agent.apb_sequencer);

        if (request.slave_error !== expected_error)
            `uvm_fatal("RESET_APB", $sformatf("APB read error mismatch: address=%02h", address))

        if (!expected_error && request.read_data !== expected_data)
            `uvm_fatal("RESET_APB", $sformatf("APB read mismatch: address=%02h expected=%032b actual=%032b", address, expected_data, request.read_data))

    endtask

    // ------------------------------------------------------------
    // configure UART

    task automatic configure_uart(input logic [2:0] frame_config);

        uart_apb_ctrl_sequence request;

        request = uart_apb_ctrl_sequence::type_id::create("ctrl_request");

        request.ctrl_value = frame_config;
        request.start(uart_env.apb_agent.apb_sequencer);

    endtask

    // ------------------------------------------------------------
    // send UART input frame

    task automatic send_rx_frame(input logic [7:0] data, input logic [2:0] frame_config, input logic framing_fault = 1'b0);

        uart_serial_rx_sequence request;

        request = uart_serial_rx_sequence::type_id::create("rx_request");

        request.frame_data = data;
        request.frame_config = frame_config;
        request.parity_fault = 1'b0;
        request.framing_fault = framing_fault;

        request.start(uart_env.serial_agent.serial_sequencer);

    endtask

    // ------------------------------------------------------------
    // verify complete reset state

    task automatic check_reset_state();

        // no pending expectations or checked transactions may remain
        if (uart_env.apb_scoreboard.expected_ctrl !== 3'b000 ||
            uart_env.apb_scoreboard.expected_tx_queue.size() != 0 ||
            uart_env.apb_scoreboard.expected_rx_queue.size() != 0 ||
            uart_env.apb_scoreboard.ctrl_write_count != 0 ||
            uart_env.apb_scoreboard.ctrl_read_count != 0 ||
            uart_env.apb_scoreboard.tx_checked_count != 0 ||
            uart_env.apb_scoreboard.rx_checked_count != 0 ||
            uart_env.apb_scoreboard.tx_rejected_count != 0 ||
            uart_env.apb_scoreboard.rx_empty_read_count != 0 ||
            uart_env.apb_scoreboard.rx_overflow_count != 0)
            `uvm_fatal("RESET_SCOREBOARD", "Scoreboard state not cleared by reset")

        // serial output and input must be idle
        if (serial_vif.serial_out !== 1'b1 || serial_vif.serial_in !== 1'b1)
            `uvm_fatal("RESET_SERIAL", "UART serial pins not idle after reset")

        // interrupt and APB response must be inactive
        if (apb_vif.irq !== 1'b0 ||
            apb_vif.PREADY !== 1'b1 ||
            apb_vif.PSLVERR !== 1'b0)
            `uvm_fatal("RESET_APB", "APB or IRQ reset state incorrect")

        // register reset values
        read_register(8'h00, 32'b0);
        read_register(8'h0C, 32'b1);
        read_register(8'h10, 32'b0);
        read_register(8'h14, 32'b0);
        read_register(8'h18, 32'b10);

        // the RX FIFO must reject a read after reset
        if (active_case == "")
            read_register(8'h08, 32'b0, 1'b1);

        if (active_case == "")
            `uvm_info("UART_RESET", "UART reset state verified", UVM_LOW)
        else
            `uvm_info("UART_RESET", "UART reset registers and idle state verified", UVM_LOW)

    endtask

    // ------------------------------------------------------------
    // run phase

    task run_phase(uvm_phase phase);

        bit run_active_reset;
        bit run_active_reset_error;

        phase.raise_objection(this);

        begin_case();

        wait (apb_vif.PRESETn == 1'b1);
        repeat (3) @(negedge apb_vif.PCLK);

        if (active_case != "" && case_selected("reset.defaults")) begin
            check_reset_state();
        end

        if (active_case != "" && case_selected("reset.empty_read")) begin
            read_register(8'h08, 32'b0, 1'b1);
        end

        //////////////////////////////////////////////////
        //////// RESET WITH ACTIVE TX AND RX DATA ////////
        //////////////////////////////////////////////////

        run_active_reset = case_selected("reset.active_tx_queued_rx");
        run_active_reset_error = case_selected("reset.active_tx_queued_rx_error");
        if (run_active_reset || run_active_reset_error) begin

            configure_uart(3'b101);

            // test sticky error clearing separately from clearing valid traffic
            if (run_active_reset_error) begin
                // create a sticky framing error
                send_rx_frame(8'b01011010, 3'b101, 1'b1);
                read_register(8'h10, 32'b1);
            end

            // receive a valid byte without reading RXDATA
            send_rx_frame(8'b10100101, 3'b101);

            read_register(8'h0C, 32'b11);

            // enable the RX-ready interrupt
            write_register(8'h14, 32'b1);

            if (apb_vif.irq !== 1'b1)
                `uvm_fatal("UART_RESET", "RX-ready interrupt did not assert")

            // queue both frames while the first start-edge watcher is armed
            fork
                begin
                    write_register(8'h04, {24'b0, 8'b11001010});
                    write_register(8'h04, {24'b0, 8'b00110101});
                end
                begin
                    fork
                        begin
                            @(negedge serial_vif.serial_out);
                        end
                        begin
                            #200us;
                            `uvm_fatal("UART_RESET", "Timed out waiting for TX start bit")
                        end
                    join_any
                    disable fork;

                    // reset several bits into the TX frame
                    repeat (3 * BAUD_PHASE_CLKS) @(posedge serial_vif.PCLK);
                end
            join

            if (uart_env.apb_scoreboard.tx_checked_count != 0 || uart_env.apb_scoreboard.expected_tx_queue.size() != 2 || uart_env.apb_scoreboard.expected_rx_queue.size() != 1)
                `uvm_fatal("UART_RESET", "Pre-reset TX or RX state incorrect")

            reset_vif.pulse_reset(3);
            #1ps;

            check_reset_state();

            // record the verified active TX reset
            uart_env.coverage_collector.record_scenario(1);

            `uvm_info("UART_RESET", "Reset during active TX and queued RX passed", UVM_LOW)

            // ensure discarded TX frames do not restart
            repeat (13 * BAUD_PHASE_CLKS) @(posedge serial_vif.PCLK);

            if (serial_vif.serial_out !== 1'b1 || uart_env.apb_scoreboard.tx_checked_count != 0 || uart_env.apb_scoreboard.expected_tx_queue.size() != 0)
                `uvm_fatal("UART_RESET", "Old TX data reappeared after reset")

        end

        //////////////////////////////////////////////////
        ////// RESET DURING AN INCOMING UART FRAME ///////
        //////////////////////////////////////////////////

        if (case_selected("reset.active_rx")) begin

            configure_uart(3'b101);

            fork
                begin
                    // start a frame that will be interrupted
                    send_rx_frame(8'b11010010, 3'b101);
                end

                begin
                    // detect the input start bit
                    @(negedge serial_vif.serial_in);

                    // assert reset while the data bits are being sent
                    repeat (3 * BAUD_PHASE_CLKS) @(posedge serial_vif.PCLK);

                    reset_vif.pulse_reset(3);
                end
            join

            #1ps;

            check_reset_state();

            // record the verified active RX reset
            uart_env.coverage_collector.record_scenario(2);

            `uvm_info("UART_RESET", "Reset during active RX passed", UVM_LOW)

            // ensure the aborted RX frame never appears later
            repeat (13 * BAUD_PHASE_CLKS) @(posedge serial_vif.PCLK);

            read_register(8'h0C, 32'b1);

            if (uart_env.apb_scoreboard.expected_rx_queue.size() != 0)
                `uvm_fatal("UART_RESET", "Aborted RX frame appeared after reset")

        end

        //////////////////////////////////////////////////
        /////////// RESET DURING RX START BIT ////////////
        //////////////////////////////////////////////////

        if (case_selected("reset.rx_start")) begin

            configure_uart(3'b101);

            fork
                begin
                    send_rx_frame(8'b01100101, 3'b101);
                end

                begin
                    // reset before the start-bit center
                    @(negedge serial_vif.serial_in);
                    repeat (BAUD_PHASE_CLKS / 4) @(posedge serial_vif.PCLK);

                    reset_vif.pulse_reset(3);
                end
            join

            #1ps;
            check_reset_state();

            // the interrupted frame must never appear
            repeat (13 * BAUD_PHASE_CLKS) @(posedge serial_vif.PCLK);
            read_register(8'h0C, 32'b1);

            if (uart_env.apb_scoreboard.expected_rx_queue.size() != 0)
                `uvm_fatal("RESET_RX", "Start-bit reset left pending RX data")

            `uvm_info("UART_RESET", "Reset during RX start bit passed", UVM_LOW)

        end

        //////////////////////////////////////////////////
        /////////// RESET DURING RX PARITY BIT ///////////
        //////////////////////////////////////////////////

        if (case_selected("reset.rx_parity")) begin

            configure_uart(3'b101);

            fork
                begin
                    send_rx_frame(8'b10010110, 3'b101);
                end

                begin
                    // reset inside the parity interval of an 8E2 frame
                    @(negedge serial_vif.serial_in);
                    repeat (9 * BAUD_PHASE_CLKS + BAUD_PHASE_CLKS / 4) @(posedge serial_vif.PCLK);

                    reset_vif.pulse_reset(3);
                end
            join

            #1ps;
            check_reset_state();

            // no partially received byte may survive
            repeat (13 * BAUD_PHASE_CLKS) @(posedge serial_vif.PCLK);
            read_register(8'h0C, 32'b1);

            if (uart_env.apb_scoreboard.expected_rx_queue.size() != 0)
                `uvm_fatal("RESET_RX", "Parity-bit reset left pending RX data")

            `uvm_info("UART_RESET", "Reset during RX parity bit passed", UVM_LOW)

        end

        //////////////////////////////////////////////////
        /////////// RESET DURING TX PARITY BIT ///////////
        //////////////////////////////////////////////////

        if (case_selected("reset.tx_parity")) begin

            configure_uart(3'b101);

            fork
                begin
                    write_register(8'h04, {24'b0, 8'b01011010});
                end
                begin
                    fork
                        begin
                            @(negedge serial_vif.serial_out);
                        end
                        begin
                            #200us;
                            `uvm_fatal("RESET_TX", "Timed out waiting for TX start bit")
                        end
                    join_any
                    disable fork;

                    // reset inside the parity interval of an 8E2 frame
                    repeat (9 * BAUD_PHASE_CLKS + BAUD_PHASE_CLKS / 4) @(posedge serial_vif.PCLK);
                end
            join

            reset_vif.pulse_reset(3);

            #1ps;
            check_reset_state();

            // the interrupted transmission must not restart
            repeat (13 * BAUD_PHASE_CLKS) @(posedge serial_vif.PCLK);

            if (serial_vif.serial_out !== 1'b1 || uart_env.apb_scoreboard.tx_checked_count != 0 || uart_env.apb_scoreboard.expected_tx_queue.size() != 0)
                `uvm_fatal("RESET_TX", "Parity-bit reset left pending TX data")

            `uvm_info("UART_RESET", "Reset during TX parity bit passed", UVM_LOW)

        end

        //////////////////////////////////////////////////
        ///// RESET DURING THE PHYSICAL TX START BIT /////
        //////////////////////////////////////////////////

        if (case_selected("reset.tx_start")) begin

            configure_uart(3'b101);

            fork
                begin
                    // send TXDATA while the start-edge watcher is already armed
                    write_register(8'h04, {24'b0, 8'b11010001});
                end

                begin
                    // detect the external start bit with a finite timeout
                    fork
                        begin
                            @(negedge serial_vif.serial_out);
                        end
                        begin
                            #200us;
                            `uvm_fatal("RESET_TX", "Timed out waiting for TX start-bit reset test")
                        end
                    join_any
                    disable fork;

                    // a quarter bit later, the physical start bit must be low
                    repeat (BAUD_PHASE_CLKS / 4) @(posedge serial_vif.PCLK);
                    #1ps;

                    if (serial_vif.serial_out !== 1'b0 || uart_env.apb_scoreboard.tx_checked_count != 0 || uart_env.apb_scoreboard.expected_tx_queue.size() != 1)
                        `uvm_fatal("RESET_TX", "TX start-bit pre-reset state incorrect")

                    fork
                        begin
                            reset_vif.pulse_reset(3);
                        end
                        begin
                            // asynchronous reset must force the TX pin idle HIGH
                            @(negedge apb_vif.PRESETn);
                            #1ps;
                            if (serial_vif.serial_out !== 1'b1)
                                `uvm_fatal("RESET_TX", "TX pin remained low during asserted reset")
                        end
                    join
                end
            join

            #1ps;
            check_reset_state();

            // a discarded partial frame must never resume after reset
            repeat (13 * BAUD_PHASE_CLKS) @(posedge serial_vif.PCLK);

            if (serial_vif.serial_out !== 1'b1 || uart_env.apb_scoreboard.tx_checked_count != 0 || uart_env.apb_scoreboard.expected_tx_queue.size() != 0)
                `uvm_fatal("RESET_TX", "TX start-bit reset left pending or restarted data")

            `uvm_info("UART_RESET", "Reset during TX start bit passed", UVM_LOW)

        end

        //////////////////////////////////////////////////
        //////////// RESET AFTER TXDATA WRITE ////////////
        //////////////////////////////////////////////////

        if (case_selected("reset.tx_after_write") || active_case == "reset.recovery") begin

            // reset gives the reference UART a known baud phase
            reset_vif.pulse_reset(3);
            #1ps;
            repeat (3) @(posedge apb_vif.PCLK);
            #1ps;
            write_register(8'h04, {24'b0, 8'b10100110});
            // allow a queued entry to be transferred to the serializer
            @(posedge apb_vif.PCLK);
            #1ps;

            if (uart_env.apb_scoreboard.expected_tx_queue.size() != 1 || uart_env.apb_scoreboard.tx_checked_count != 0)
                `uvm_fatal("RESET_TX", "Accepted TXDATA pre-reset state incorrect")

            // do not require a private WAIT_START state in generated designs
            // record whether the public line is still idle before asserting reset
            `uvm_info("RESET_PRESTART", $sformatf("TX pin before reset=%b (1 indicates idle before start)", serial_vif.serial_out), UVM_LOW)
            reset_vif.pulse_reset(3);
            #1ps;
            if (active_case != "reset.recovery")
                check_reset_state();

            // no pending frame may start or resume after reset
            repeat (13 * BAUD_PHASE_CLKS) begin
                @(posedge serial_vif.PCLK);
                #1ps;
                if (serial_vif.serial_out !== 1'b1)
                    `uvm_fatal("RESET_TX", "Discarded TX frame restarted after reset")
            end
            if (uart_env.apb_scoreboard.tx_checked_count != 0 || uart_env.apb_scoreboard.expected_tx_queue.size() != 0)
                `uvm_fatal("RESET_TX", "Pre-start reset left pending TX data")

            `uvm_info("RESET_PRESTART", "Reset after TXDATA acceptance passed", UVM_LOW)

        end

        //////////////////////////////////////////////////
        //// VERIFY NORMAL COMMUNICATION AFTER RESET /////
        //////////////////////////////////////////////////

        if (case_selected("reset.recovery")) begin

            // use 8O1 to check configuration recovery
            configure_uart(3'b011);

            // receive a new byte
            send_rx_frame(8'b11001010, 3'b011);

            read_register(8'h0C, 32'b11);
            read_register(8'h08, {24'b0, 8'b11001010});
            read_register(8'h0C, 32'b1);

            // transmit a new byte
            write_register(8'h04, {24'b0, 8'b01100110});

            // wait for the independent TX scoreboard
            fork
                begin
                    wait (uart_env.apb_scoreboard.tx_checked_count == 1);
                end

                begin
                    #200us;
                    `uvm_fatal("UART_RESET", "Timed out waiting for TX recovery")
                end
            join_any

            disable fork;

            // allow the remaining stop-bit time to finish
            repeat (2 * BAUD_PHASE_CLKS) @(posedge serial_vif.PCLK);

            // ------------------------------------------------------------
            // final checks

            if (uart_env.apb_scoreboard.ctrl_write_count != 1 ||
                (active_case == "" && uart_env.apb_scoreboard.ctrl_read_count != 2) ||
                (active_case != "" && uart_env.apb_scoreboard.ctrl_read_count != 1) ||
                uart_env.apb_scoreboard.rx_checked_count != 1 ||
                uart_env.apb_scoreboard.tx_checked_count != 1 ||
                (active_case == "" && uart_env.apb_scoreboard.rx_empty_read_count != 1) ||
                (active_case != "" && uart_env.apb_scoreboard.rx_empty_read_count != 0) ||
                uart_env.apb_scoreboard.expected_rx_queue.size() != 0 ||
                uart_env.apb_scoreboard.expected_tx_queue.size() != 0)
                `uvm_fatal("UART_RESET", "Post-reset scoreboard counts incorrect")

            if (serial_vif.serial_out !== 1'b1 ||
                serial_vif.serial_in !== 1'b1 ||
                apb_vif.irq !== 1'b0)
                `uvm_fatal("UART_RESET", "UART did not return to idle after recovery")

            read_register(8'h10, 32'b0);
            read_register(8'h18, 32'b10);

            // record successful recovery after reset
            uart_env.coverage_collector.record_scenario(3);

            if (active_case == "")
                `uvm_info("UART_RESET", "UART reset and recovery regression passed", UVM_LOW)

        end

        finish_case();

        phase.drop_objection(this);

    endtask

endclass
