
class uart_modes_test extends uart_base_test;

    `uvm_component_utils(uart_modes_test)

    // UART timing and allowed TX bit period error
    localparam int unsigned CLK_FREQ = 50_000_000;
    localparam int unsigned BAUD_RATE = 115_200;
    localparam int unsigned BAUD_PHASE_CLKS = (CLK_FREQ + BAUD_RATE / 2) / BAUD_RATE;
    localparam longint unsigned TX_PERIOD_TOLERANCE_PERCENT = 2;
    localparam longint unsigned NS_PER_SECOND = 1_000_000_000;

    // ------------------------------------------------------------
    // constructor

    function new(string name = "uart_modes_test", uvm_component parent = null);
        super.new(name, parent);
    endfunction

    // ------------------------------------------------------------
    // verify independent serial TX and RX activity in both start orders

    task automatic check_full_duplex(input bit tx_first, input logic [7:0] tx_data, input logic [7:0] rx_data);

        uart_apb_tx_sequence tx_request;
        uart_serial_rx_sequence rx_request;
        uart_apb_rx_read_sequence rx_read_request;
        uart_apb_access_sequence status_request;
        int unsigned expected_tx_count;
        int unsigned expected_rx_count;
        time tx_start_time;
        time rx_start_time;
        time rx_end_time;

        expected_tx_count = uart_env.apb_scoreboard.tx_checked_count + 1;
        expected_rx_count = uart_env.apb_scoreboard.rx_checked_count + 1;
        tx_start_time = 0;
        rx_start_time = 0;
        rx_end_time = 0;

        // finish the preceding 8N1 frame before starting the duplex test
        repeat (2 * BAUD_PHASE_CLKS) @(posedge serial_vif.PCLK);
        #1ps;
        if (serial_vif.serial_out !== 1'b1 || serial_vif.serial_in !== 1'b1 ||
            uart_env.apb_scoreboard.expected_tx_queue.size() != 0 ||
            uart_env.apb_scoreboard.expected_rx_queue.size() != 0)
            `uvm_fatal("FULL_DUPLEX", "Non-idle state before duplex trial")

        tx_request = uart_apb_tx_sequence::type_id::create("duplex_tx");
        tx_request.tx_data = tx_data;
        rx_request = uart_serial_rx_sequence::type_id::create("duplex_rx");
        rx_request.frame_data = rx_data;
        rx_request.frame_config = 3'b000;

        fork
            begin
                fork
                    begin
                        if (!tx_first) begin
                            wait (rx_start_time != 0);
                            repeat (2 * BAUD_PHASE_CLKS) @(posedge serial_vif.PCLK);
                            #1ps;
                        end
                        tx_request.start(uart_env.apb_agent.apb_sequencer);
                    end
                    begin
                        if (tx_first) begin
                            wait (tx_start_time != 0);
                            repeat (2 * BAUD_PHASE_CLKS) @(posedge serial_vif.PCLK);
                            #1ps;
                        end
                        rx_request.start(uart_env.serial_agent.serial_sequencer);
                        rx_end_time = $time;
                    end
                    begin
                        @(negedge serial_vif.serial_out);
                        tx_start_time = $time;
                    end
                    begin
                        @(negedge serial_vif.serial_in);
                        rx_start_time = $time;
                    end
                join
                wait (uart_env.apb_scoreboard.tx_checked_count >= expected_tx_count);
            end
            begin
                #400us;
                `uvm_fatal("FULL_DUPLEX", "Timed out waiting for overlapping TX and RX")
            end
        join_any
        disable fork;

        // require the second start before the first frame has finished its data bits
        // use only the serial pin edges to check the overlap
        if (tx_start_time == 0 || rx_start_time == 0 || rx_end_time == 0 ||
            (tx_first && (rx_start_time <= tx_start_time || rx_start_time - tx_start_time >= 9 * 8680ns)) ||
            (!tx_first && (tx_start_time <= rx_start_time || tx_start_time - rx_start_time >= 9 * 8680ns))) begin
            `uvm_fatal("FULL_DUPLEX", "Serial frame starts did not overlap as intended")
            return;
        end

        // verify the received byte and parity metadata independently via APB
        rx_read_request = uart_apb_rx_read_sequence::type_id::create("duplex_read");
        rx_read_request.expected_data = rx_data;
        rx_read_request.expected_parity_error = 1'b0;
        rx_read_request.start(uart_env.apb_agent.apb_sequencer);

        // neither direction may leave a pending or unexpected frame
        repeat (2 * BAUD_PHASE_CLKS) @(posedge serial_vif.PCLK);
        #1ps;
        if (uart_env.apb_scoreboard.tx_checked_count != expected_tx_count ||
            uart_env.apb_scoreboard.rx_checked_count != expected_rx_count ||
            uart_env.apb_scoreboard.expected_tx_queue.size() != 0 ||
            uart_env.apb_scoreboard.expected_rx_queue.size() != 0 ||
            serial_vif.serial_out !== 1'b1 || serial_vif.serial_in !== 1'b1 ||
            apb_vif.irq !== 1'b0)
            `uvm_fatal("FULL_DUPLEX", "Duplex scoreboard or idle state incorrect")

        status_request = uart_apb_access_sequence::type_id::create("duplex_error_status");
        status_request.address = 8'h10;
        status_request.is_write = 1'b0;
        status_request.write_data = '0;
        status_request.start(uart_env.apb_agent.apb_sequencer);
        if (status_request.slave_error !== 1'b0 || status_request.read_data !== 32'b0)
            `uvm_fatal("FULL_DUPLEX", "Unexpected error after duplex trial")

        `uvm_info("FULL_DUPLEX", $sformatf(
            "Duplex passed: tx_first=%b TX=%08b RX=%08b tx_start=%0t rx_start=%0t rx_end=%0t",
            tx_first, tx_data, rx_data, tx_start_time, rx_start_time, rx_end_time), UVM_LOW)

    endtask

    // ------------------------------------------------------------
    // measure minimum stop duration between two queued 8N1 or 8N2 frames

    task automatic check_queued_stop_duration(input bit two_stop_bits);

        uart_apb_ctrl_sequence stop_ctrl;
        uart_apb_tx_sequence first_tx;
        uart_apb_tx_sequence second_tx;
        int unsigned expected_tx_count;
        int unsigned stop_bits;
        time second_write_done;
        time previous_edge;
        time current_edge;
        time stop_start;
        time stop_interval;
        time bit_interval;

        if (two_stop_bits)
            stop_bits = 2;
        else
            stop_bits = 1;

        expected_tx_count = uart_env.apb_scoreboard.tx_checked_count + 2;
        second_write_done = 0;
        stop_start = 0;
        stop_interval = 0;

        // finish any previous frame before changing configuration
        repeat (2 * BAUD_PHASE_CLKS) @(posedge serial_vif.PCLK);
        #1ps;
        if (serial_vif.serial_out !== 1'b1 || uart_env.apb_scoreboard.expected_tx_queue.size() != 0)
            `uvm_fatal("TX_STOP_DURATION", "Non-idle state before stop-duration trial")

        stop_ctrl = uart_apb_ctrl_sequence::type_id::create("stop_ctrl");
        stop_ctrl.ctrl_value = {two_stop_bits, 2'b00};
        stop_ctrl.start(uart_env.apb_agent.apb_sequencer);

        first_tx = uart_apb_tx_sequence::type_id::create("stop_first_tx");
        first_tx.tx_data = 8'b01010101;
        second_tx = uart_apb_tx_sequence::type_id::create("stop_second_tx");
        second_tx.tx_data = 8'b10100110;

        fork
            begin
                fork
                    begin
                        first_tx.start(uart_env.apb_agent.apb_sequencer);
                        second_tx.start(uart_env.apb_agent.apb_sequencer);
                        second_write_done = $time;
                    end
                    begin
                        // alternating data ends low, making the stop start a rising edge
                        @(negedge serial_vif.serial_out);
                        previous_edge = $time;
                        for (int edge_index = 1; edge_index <= 9; edge_index++) begin
                            @(serial_vif.serial_out);
                            current_edge = $time;
                            bit_interval = current_edge - previous_edge;
                            if (serial_vif.serial_out !== (edge_index % 2 == 1) ||
                                (longint'(bit_interval) * longint'(BAUD_RATE) * 100) < (NS_PER_SECOND * (100 - TX_PERIOD_TOLERANCE_PERCENT)) ||
                                (longint'(bit_interval) * longint'(BAUD_RATE) * 100) > (NS_PER_SECOND * (100 + TX_PERIOD_TOLERANCE_PERCENT)))
                                `uvm_fatal("TX_STOP_DURATION", $sformatf("Invalid first-frame transition %0d in 8N%0d", edge_index, stop_bits))
                            previous_edge = current_edge;
                        end
                        stop_start = previous_edge;

                        // measure uninterrupted high time, including any legal idle gap
                        @(serial_vif.serial_out);
                        stop_interval = $time - stop_start;
                        if (serial_vif.serial_out !== 1'b0)
                            `uvm_fatal("TX_STOP_DURATION", "Invalid transition after stop interval")
                        if ((longint'(stop_interval) * longint'(BAUD_RATE) * 100) <
                            (NS_PER_SECOND * stop_bits * (100 - TX_PERIOD_TOLERANCE_PERCENT)))
                            `uvm_fatal("TX_STOP_DURATION", $sformatf("8N%0d stop high interval too short: %0d ns", stop_bits, int'(stop_interval / 1ns)))
                    end
                join
                wait (uart_env.apb_scoreboard.tx_checked_count >= expected_tx_count);
            end
            begin
                #400us;
                `uvm_fatal("TX_STOP_DURATION", "Timed out verifying queued frames")
            end
        join_any
        disable fork;

        if (second_write_done == 0 || stop_start == 0 || second_write_done >= stop_start ||
            uart_env.apb_scoreboard.tx_checked_count != expected_tx_count ||
            uart_env.apb_scoreboard.expected_tx_queue.size() != 0)
            `uvm_fatal("TX_STOP_DURATION", "Queued-frame stimulus or scoreboard checks incomplete")

        repeat (2 * BAUD_PHASE_CLKS) @(posedge serial_vif.PCLK);
        #1ps;
        if (serial_vif.serial_out !== 1'b1)
            `uvm_fatal("TX_STOP_DURATION", "TX not idle after queued frames")

        `uvm_info("TX_STOP_DURATION", $sformatf("8N%0d queued frames passed: stop_high=%0d ns", stop_bits, int'(stop_interval / 1ns)), UVM_LOW)

    endtask

    // ------------------------------------------------------------
    // run phase

    task run_phase(uvm_phase phase);

        uart_apb_ctrl_sequence ctrl_sequence;
        uart_serial_rx_sequence serial_rx_sequence;
        uart_apb_rx_read_sequence rx_read_sequence;
        uart_apb_tx_sequence tx_sequence;

        // UART configurations: 8N1, 8N2, 8E1, 8E2, 8O1, 8O2
        logic [2:0] modes[6] = '{
            3'b000,
            3'b100,
            3'b001,
            3'b101,
            3'b011,
            3'b111
        };

        // RX payloads
        logic [7:0] rx_payloads[6] = '{
            8'b00000000,
            8'b11111111,
            8'b01010101,
            8'b10100101,
            8'b10000001,
            8'b00111100
        };

        // TX payloads
        logic [7:0] tx_payloads[6] = '{
            8'b11111111,
            8'b00000000,
            8'b10101010,
            8'b10110101,
            8'b01100011,
            8'b11000011
        };

        phase.raise_objection(this);

        begin_case();

        // wait for reset and the initial DUT connection check
        wait (apb_vif.PRESETn == 1'b1);
        repeat (3) @(negedge apb_vif.PCLK);

        //////////////////////////////////////////////////
        ////// TEST EVERY UART FRAME CONFIGURATION ///////
        //////////////////////////////////////////////////

        for (int mode_index = 0; mode_index < 6; mode_index++) begin

            bit run_rx;
            bit run_tx;
            int unsigned expected_mode_count;

            run_rx = case_selected($sformatf("modes.rx.%0d", mode_index));
            run_tx = case_selected($sformatf("modes.tx.%0d", mode_index));
            if (!run_rx && !run_tx)
                continue;

            if (active_case == "")
                expected_mode_count = mode_index + 1;
            else
                expected_mode_count = 1;

            `uvm_info("UART_MODES", $sformatf("Starting mode %0d: CTRL=%03b", mode_index + 1, modes[mode_index]), UVM_LOW)

            // configure the UART using APB
            ctrl_sequence = uart_apb_ctrl_sequence::type_id::create($sformatf("ctrl_sequence_%0d", mode_index));

            ctrl_sequence.ctrl_value = modes[mode_index];
            ctrl_sequence.start(uart_env.apb_agent.apb_sequencer);

            // verify CTRL write and read counts
            if (uart_env.apb_scoreboard.ctrl_write_count != expected_mode_count || uart_env.apb_scoreboard.ctrl_read_count != expected_mode_count)
                `uvm_fatal("UART_MODES", "CTRL scoreboard counts incorrect")

            if (run_rx) begin

                // receive one UART frame
                serial_rx_sequence = uart_serial_rx_sequence::type_id::create($sformatf("serial_rx_sequence_%0d", mode_index));

                serial_rx_sequence.frame_data = rx_payloads[mode_index];
                serial_rx_sequence.frame_config = modes[mode_index];

                serial_rx_sequence.start(uart_env.serial_agent.serial_sequencer);

                // verify RXDATA over APB
                rx_read_sequence = uart_apb_rx_read_sequence::type_id::create($sformatf("rx_read_sequence_%0d", mode_index));

                rx_read_sequence.expected_data = rx_payloads[mode_index];
                rx_read_sequence.expected_parity_error = 1'b0;

                rx_read_sequence.start(uart_env.apb_agent.apb_sequencer);

                // verify the independent RX scoreboard
                if (uart_env.apb_scoreboard.rx_checked_count != expected_mode_count || uart_env.apb_scoreboard.expected_rx_queue.size() != 0)
                    `uvm_fatal("UART_MODES", "RX scoreboard counts incorrect")

            end

            if (run_tx) begin

                // transmit one UART frame
                tx_sequence = uart_apb_tx_sequence::type_id::create($sformatf("tx_sequence_%0d", mode_index));

                tx_sequence.tx_data = tx_payloads[mode_index];

                tx_sequence.start(uart_env.apb_agent.apb_sequencer);

                // wait for the independent TX scoreboard
                fork
                    begin
                        wait (uart_env.apb_scoreboard.tx_checked_count == expected_mode_count);
                    end
                    begin
                        #200us;
                        `uvm_fatal("UART_MODES", "Timed out waiting for TX verification")
                    end
                join_any

                disable fork;

                if (uart_env.apb_scoreboard.expected_tx_queue.size() != 0)
                    `uvm_fatal("UART_MODES", "TX frames remain unchecked")

                // ensure the TX line remains idle after the checked frame
                if (serial_vif.serial_out !== 1'b1)
                    `uvm_fatal("UART_MODES", $sformatf("TX line not high after frame: mode=%0d", mode_index + 1))

                fork
                    begin
                        // any new start edge here is an unexpected transmission
                        @(negedge serial_vif.serial_out);
                        `uvm_fatal("UART_MODES", $sformatf("TX line fell during post-frame idle: mode=%0d", mode_index + 1))
                    end
                    begin
                        // allow two bit periods before the next frame
                        repeat (2 * BAUD_PHASE_CLKS) @(posedge serial_vif.PCLK);
                        #1ps;
                    end
                join_any
                disable fork;

                if (serial_vif.serial_out !== 1'b1)
                    `uvm_fatal("UART_MODES", $sformatf("TX line not high after idle window: mode=%0d", mode_index + 1))

                // count this mode only after the idle checks pass
                uart_env.coverage_collector.record_verified_tx_idle(modes[mode_index]);

            end

            if (active_case == "")
                `uvm_info("UART_MODES", $sformatf("Mode %0d passed: CTRL=%03b RX=%08b TX=%08b",
                mode_index + 1, modes[mode_index], rx_payloads[mode_index], tx_payloads[mode_index]), UVM_LOW)

        end

        //////////////////////////////////////////////////
        ///////////////// TX BIT SPACING /////////////////
        //////////////////////////////////////////////////

        if (case_selected("modes.bit_spacing")) begin

            int unsigned expected_timing_count;

            if (active_case == "")
                expected_timing_count = 7;
            else
                expected_timing_count = 1;

            ctrl_sequence = uart_apb_ctrl_sequence::type_id::create("tx_timing_ctrl");
            ctrl_sequence.ctrl_value = 3'b000;
            ctrl_sequence.start(uart_env.apb_agent.apb_sequencer);

            fork
                begin
                    fork
                        begin
                            tx_sequence = uart_apb_tx_sequence::type_id::create("tx_timing_sequence");
                            tx_sequence.tx_data = 8'b01010101;
                            tx_sequence.start(uart_env.apb_agent.apb_sequencer);
                        end
                        begin
                            time previous_edge_time;
                            time current_edge_time;
                            time interval_time;

                            // capture the falling start-bit edge
                            @(negedge serial_vif.serial_out);
                            previous_edge_time = $time;

                            // alternating data and stop give nine intervals
                            for (int edge_index = 1; edge_index <= 9; edge_index++) begin
                                @(serial_vif.serial_out);
                                current_edge_time = $time;
                                interval_time = current_edge_time - previous_edge_time;

                                if (serial_vif.serial_out !== (edge_index % 2 == 1) || interval_time == 0)
                                    `uvm_fatal("TX_TIMING", $sformatf("Incorrect alternating transition %0d", edge_index))

                                // compare each external bit period with the configured baud
                                if ((longint'(interval_time) * longint'(BAUD_RATE) * 100) <
                                    (NS_PER_SECOND * (100 - TX_PERIOD_TOLERANCE_PERCENT)) ||
                                    (longint'(interval_time) * longint'(BAUD_RATE) * 100) >
                                    (NS_PER_SECOND * (100 + TX_PERIOD_TOLERANCE_PERCENT)))
                                    `uvm_fatal("TX_TIMING", $sformatf(
                                        "TX bit interval %0d outside %0d%% nominal tolerance: %0d ns",
                                        edge_index, TX_PERIOD_TOLERANCE_PERCENT, interval_time))

                                `uvm_info("TX_TIMING", $sformatf("8N1 interval %0d: %0d ns", edge_index, int'(interval_time / 1ns)), UVM_LOW)

                                previous_edge_time = current_edge_time;
                            end
                        end
                    join
                end
                begin
                    #200us;
                    `uvm_fatal("TX_TIMING", "Timed out measuring 8N1 serial transitions")
                end
            join_any
            disable fork;

            // allow the independent TX scoreboard to finish decoding
            fork
                begin
                    wait (uart_env.apb_scoreboard.tx_checked_count == expected_timing_count);
                end
                begin
                    #200us;
                    `uvm_fatal("TX_TIMING", "Timed out waiting for TX verification")
                end
            join_any
            disable fork;

            if (uart_env.apb_scoreboard.expected_tx_queue.size() != 0)
                `uvm_fatal("TX_TIMING", "Measured TX frame remains unchecked")

            `uvm_info("TX_TIMING", "External 8N1 timing measurements completed", UVM_LOW)

            if (active_case == "") begin

                // ------------------------------------------------------------
                // mode and timing checks

                if (uart_env.apb_scoreboard.ctrl_write_count != 7 ||
                    uart_env.apb_scoreboard.ctrl_read_count != 7 ||
                    uart_env.apb_scoreboard.rx_checked_count != 6 ||
                    uart_env.apb_scoreboard.tx_checked_count != 7)
                    `uvm_fatal("UART_MODES", "Final scoreboard counts incorrect")

            end

        end

        //////////////////////////////////////////////////
        ////////////////// FULL DUPLEX ///////////////////
        //////////////////////////////////////////////////

        if (case_selected("modes.duplex_tx_first")) begin

            // exercise active communication in both directions concurrently
            check_full_duplex(1'b1, 8'b11001010, 8'b00110101);

        end
        if (case_selected("modes.duplex_rx_first")) begin

            check_full_duplex(1'b0, 8'b01101001, 8'b10010110);

        end

        if (active_case == "") begin

            if (uart_env.apb_scoreboard.ctrl_write_count != 7 ||
                uart_env.apb_scoreboard.ctrl_read_count != 7 ||
                uart_env.apb_scoreboard.tx_checked_count != 9 ||
                uart_env.apb_scoreboard.rx_checked_count != 8)
                `uvm_fatal("FULL_DUPLEX", "Final duplex scoreboard counts incorrect")

        end

        //////////////////////////////////////////////////
        //////////////// TX STOP DURATION ////////////////
        //////////////////////////////////////////////////

        if (case_selected("modes.stop_8n1")) begin
            // verify the minimum stop interval without requiring the golden idle gap
            check_queued_stop_duration(1'b0);
        end
        
        if (case_selected("modes.stop_8n2")) begin
            check_queued_stop_duration(1'b1);
        end

        if (active_case == "") begin

            if (uart_env.apb_scoreboard.ctrl_write_count != 9 ||
                uart_env.apb_scoreboard.ctrl_read_count != 9 ||
                uart_env.apb_scoreboard.tx_checked_count != 13 ||
                uart_env.apb_scoreboard.rx_checked_count != 8)
                `uvm_fatal("TX_STOP_DURATION", "Final queued-frame scoreboard counts incorrect")

            `uvm_info("UART_MODES", "All six UART modes passed", UVM_LOW)

        end

        finish_case();

        phase.drop_objection(this);

    endtask

endclass
