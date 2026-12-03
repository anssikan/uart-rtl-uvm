
class uart_fifo_test extends uart_base_test;

    `uvm_component_utils(uart_fifo_test)

    // UART timing
    localparam int unsigned CLK_FREQ = 50_000_000;
    localparam int unsigned BAUD_RATE = 115_200;
    localparam int unsigned BAUD_PHASE_CLKS = (CLK_FREQ + BAUD_RATE / 2) / BAUD_RATE;

    // ------------------------------------------------------------
    // constructor

    function new(string name = "uart_fifo_test", uvm_component parent = null);
        super.new(name, parent);
    endfunction

    // ------------------------------------------------------------
    // APB write with expected error response

    task automatic write_register(input logic [7:0] address, input logic [31:0] data, input logic expected_error);

        uart_apb_access_sequence request;

        request = uart_apb_access_sequence::type_id::create("write_sequence");

        request.address = address;
        request.is_write = 1'b1;
        request.write_data = data;

        request.start(uart_env.apb_agent.apb_sequencer);

        if (request.slave_error !== expected_error)
            `uvm_fatal("FIFO_APB", $sformatf("WRITE address=%02h expected_error=%b actual_error=%b", address, expected_error, request.slave_error))

    endtask

    // ------------------------------------------------------------
    // APB read with expected data and error response

    task automatic read_register(input logic [7:0] address, input logic [31:0] expected_data, input logic expected_error);

        uart_apb_access_sequence request;

        request = uart_apb_access_sequence::type_id::create("read_sequence");

        request.address = address;
        request.is_write = 1'b0;
        request.write_data = '0;

        request.start(uart_env.apb_agent.apb_sequencer);

        if (request.slave_error !== expected_error)
            `uvm_fatal("FIFO_APB", $sformatf("READ address=%02h expected_error=%b actual_error=%b", address, expected_error, request.slave_error))

        if (!expected_error && request.read_data !== expected_data)
            `uvm_fatal("FIFO_APB", $sformatf("READ address=%02h expected=%032b actual=%032b", address, expected_data, request.read_data))

    endtask

    // ------------------------------------------------------------
    // configure UART through APB

    task automatic configure_uart(input logic [2:0] frame_config);

        uart_apb_ctrl_sequence request;

        request = uart_apb_ctrl_sequence::type_id::create("ctrl_sequence");

        request.ctrl_value = frame_config;
        request.start(uart_env.apb_agent.apb_sequencer);

    endtask

    // ------------------------------------------------------------
    // send one UART frame to the receiver

    task automatic send_rx_frame(input logic [7:0] data);

        uart_serial_rx_sequence request;

        request = uart_serial_rx_sequence::type_id::create("rx_sequence");

        request.frame_data = data;
        request.frame_config = 3'b101;

        request.start(uart_env.serial_agent.serial_sequencer);

    endtask

    // ------------------------------------------------------------
    // wait for independent TX scoreboard verification

    task automatic wait_for_tx_count(input int unsigned expected_count);

        fork
            begin
                wait (uart_env.apb_scoreboard.tx_checked_count == expected_count);
            end

            begin
                #800us;
                `uvm_fatal("FIFO_TX", "Timed out waiting for TX scoreboard")
            end
        join_any

        disable fork;

    endtask

    // ------------------------------------------------------------
    // calibrated RX FIFO read/receive boundary

    task automatic run_rx_boundary_trial(
        input int calibrated_start,
        input int calibrated_arrival,
        input time calibrated_launch,
        input int read_offset,
        output int start_cycle,
        output int arrival_cycle,
        output time launch_delay
    );

        logic [7:0] payloads[5] = '{
            8'b00101011,
            8'b11010010,
            8'b01001101,
            8'b10110100,
            8'b01100111
        };
        uart_apb_access_sequence status_request;
        bit calibration;
        bit stimulus_done;
        bit read_done;
        bit expect_overrun;
        int read_cycle;
        int observed_read_cycle;
        time reset_release_time;
        logic [31:0] expected_status;
        logic expected_precondition_irq;
        logic [31:0] expected_error_status;
        int expected_initial_count;
        int expected_remaining_count;
        int expected_overflow_count;
        int expected_checked_count;

        calibration = (calibrated_arrival == 0);
        start_cycle = 0;
        arrival_cycle = 0;
        launch_delay = 0;
        read_cycle = 0;
        observed_read_cycle = 0;
        stimulus_done = 0;
        read_done = 0;
        expect_overrun = 0;

        if (!calibration) begin
            read_cycle = calibrated_arrival + read_offset;
            expect_overrun = (read_offset > 0);
            if (read_offset < -1 || read_offset > 1 || read_cycle <= 2 || read_cycle >= int'(14 * BAUD_PHASE_CLKS)) begin
                `uvm_fatal("FIFO_CAL", "Invalid calibrated RXDATA read target")
                return;
            end
        end

        // set the expected FIFO state for the calibration or replay
        if (calibration) begin
            expected_status = 32'b01;
            expected_initial_count = 0;
            expected_precondition_irq = 1'b0;
        end
        else begin
            expected_status = 32'b11;
            expected_initial_count = 4;
            expected_precondition_irq = 1'b1;
        end

        if (expect_overrun) begin
            expected_error_status = 32'b10;
            expected_remaining_count = 3;
            expected_overflow_count = 1;
            expected_checked_count = 4;
        end
        else begin
            expected_error_status = 32'b0;
            expected_remaining_count = 4;
            expected_overflow_count = 0;
            expected_checked_count = 5;
        end

        reset_vif.pulse_reset(3);
        #1ps;
        reset_release_time = $time;
        repeat (3) @(posedge apb_vif.PCLK);
        #1ps;

        configure_uart(3'b101);
        write_register(8'h14, 32'b1, 1'b0);
        read_register(8'h14, 32'b1, 1'b0);
        read_register(8'h0C, 32'b01, 1'b0);
        read_register(8'h10, 32'b0, 1'b0);

        // send the same four frames in each trial and drain them during
        // calibration, or read STATUS at the same times when testing a full FIFO
        for (int i = 0; i < 4; i++) begin
            send_rx_frame(payloads[i]);
            repeat (2 * BAUD_PHASE_CLKS) @(posedge serial_vif.PCLK);
            #1ps;
        end
        read_register(8'h0C, 32'b11, 1'b0);
        for (int i = 0; i < 4; i++) begin
            if (calibration)
                read_register(8'h08, {24'b0, payloads[i]}, 1'b0);
            else
                read_register(8'h0C, 32'b11, 1'b0);
        end

        read_register(8'h0C, expected_status, 1'b0);
        read_register(8'h10, 32'b0, 1'b0);
        if (uart_env.apb_scoreboard.expected_rx_queue.size() != expected_initial_count ||
            uart_env.apb_scoreboard.rx_overflow_count != 0 ||
            apb_vif.irq !== expected_precondition_irq) begin
            `uvm_fatal("FIFO_CAL", "Incorrect RX FIFO or IRQ precondition")
            return;
        end

        @(posedge apb_vif.PCLK);
        #1ps;
        launch_delay = $time - reset_release_time;
        if (serial_vif.serial_in !== 1'b1 || apb_vif.PSEL !== 1'b0 || (!calibration && launch_delay != calibrated_launch)) begin
            `uvm_fatal("FIFO_CAL", "Serial launch or reset-relative timing did not match")
            return;
        end

        if (!calibration)
            uart_env.apb_scoreboard.begin_rx_boundary();

        fork
            begin
                send_rx_frame(payloads[4]);
                stimulus_done = 1;
            end
            begin
                if (!calibration) begin
                    // start the APB access in time for the chosen read cycle
                    repeat (read_cycle - 2) @(posedge apb_vif.PCLK);
                    #1ps;
                    read_register(8'h08, {24'b0, payloads[0]}, 1'b0);
                end
                read_done = 1;
            end
            begin
                // observe for fourteen bit periods, the 8E2 frame takes twelve
                for (int cycle = 1; cycle <= int'(14 * BAUD_PHASE_CLKS); cycle++) begin
                    @(apb_vif.sample_cb);

                    if (serial_vif.serial_in === 1'b0 && start_cycle == 0) begin
                        start_cycle = cycle;
                        if (!calibration && start_cycle != calibrated_start)
                            `uvm_fatal("FIFO_CAL", "Serial start did not replay at the calibrated cycle")
                    end

                    // check the APB read at completion without using the driver response
                    if (apb_vif.sample_cb.PSEL === 1'b1 && apb_vif.sample_cb.PENABLE === 1'b1 && apb_vif.sample_cb.PREADY === 1'b1) begin
                        if (calibration || cycle != read_cycle || observed_read_cycle != 0 ||
                            apb_vif.sample_cb.PWRITE !== 1'b0 || apb_vif.sample_cb.PADDR !== 8'h08 || apb_vif.sample_cb.PSLVERR !== 1'b0)
                            `uvm_fatal("FIFO_SCHEDULE", "Unexpected APB transfer during boundary trial")
                        observed_read_cycle = cycle;
                        `uvm_info("FIFO_SCHEDULE", $sformatf("RXDATA completed at cycle %0d (offset %0d)", cycle, read_offset), UVM_LOW)
                    end
                    if (!calibration && cycle == read_cycle && observed_read_cycle != cycle)
                        `uvm_fatal("FIFO_SCHEDULE", "RXDATA read missed its target cycle")

                    #1ps;
                    if (calibration) begin
                        if (apb_vif.irq === 1'b1 && arrival_cycle == 0)
                            arrival_cycle = cycle;
                        if (apb_vif.irq !== (arrival_cycle != 0))
                            `uvm_fatal("FIFO_CAL", "Unexpected RX-available IRQ during calibration")
                    end
                    else if (apb_vif.irq !== 1'b1)
                        `uvm_fatal("FIFO_COLLISION", "RX-available IRQ dropped while unread data remained")
                end

                if (!stimulus_done || !read_done)
                    `uvm_fatal("FIFO_CAL", "Stimulus or read did not finish within observation window")
            end
        join

        if (!stimulus_done || !read_done || start_cycle == 0 || observed_read_cycle != read_cycle) begin
            `uvm_fatal("FIFO_CAL", "Incomplete boundary trial")
            return;
        end

        if (calibration) begin
            if (arrival_cycle <= start_cycle || arrival_cycle <= 3 ||
                uart_env.apb_scoreboard.expected_rx_queue.size() != 1 ||
                uart_env.apb_scoreboard.rx_overflow_count != 0) begin
                `uvm_fatal("FIFO_CAL", "No valid isolated RX arrival")
                return;
            end
            read_register(8'h10, 32'b0, 1'b0);
            read_register(8'h08, {24'b0, payloads[4]}, 1'b0);
        end
        else begin
            // the scoreboard uses the observed frame and the actual read cycle
            // to decide if the new byte fits, without using the DUT overrun flag
            uart_env.apb_scoreboard.finish_rx_boundary(observed_read_cycle <= calibrated_arrival);

            status_request = uart_apb_access_sequence::type_id::create("collision_error_status");
            status_request.address = 8'h10;
            status_request.is_write = 1'b0;
            status_request.write_data = '0;
            status_request.start(uart_env.apb_agent.apb_sequencer);
            if (status_request.slave_error !== 1'b0 || status_request.read_data !== expected_error_status) begin
                `uvm_fatal("FIFO_COLLISION", $sformatf("offset=%0d calibrated_arrival=%0d read_cycle=%0d expected_overrun=%b ERROR_STATUS=%08h",
                    read_offset, calibrated_arrival, observed_read_cycle, expect_overrun, status_request.read_data))
                return;
            end

            if (uart_env.apb_scoreboard.expected_rx_queue.size() != expected_remaining_count ||
                uart_env.apb_scoreboard.rx_overflow_count != expected_overflow_count) begin
                `uvm_fatal("FIFO_COLLISION", "Incorrect expected FIFO occupancy after boundary trial")
                return;
            end

            for (int i = 1; i < expected_checked_count; i++)
                read_register(8'h08, {24'b0, payloads[i]}, 1'b0);
        end

        read_register(8'h0C, 32'b01, 1'b0);
        if (active_case == "")
            read_register(8'h08, 32'b0, 1'b1);
        if (apb_vif.irq !== 1'b0 || uart_env.apb_scoreboard.expected_rx_queue.size() != 0 ||
            uart_env.apb_scoreboard.rx_checked_count != expected_checked_count ||
            (active_case == "" && uart_env.apb_scoreboard.rx_empty_read_count != 1) ||
            (active_case != "" && uart_env.apb_scoreboard.rx_empty_read_count != 0)) begin
            `uvm_fatal("FIFO_COLLISION", "Incorrect FIFO drain or IRQ after boundary trial")
            return;
        end

        read_register(8'h10, expected_error_status, 1'b0);
        write_register(8'h10, 32'b10, 1'b0);
        read_register(8'h10, 32'b0, 1'b0);
        write_register(8'h14, 32'b0, 1'b0);

        if (calibration)
            `uvm_info("FIFO_CAL", $sformatf("RX calibration: start_cycle=%0d arrival_cycle=%0d launch_delay=%0t", start_cycle, arrival_cycle, launch_delay), UVM_LOW)
        else
            `uvm_info("FIFO_COLLISION", $sformatf("RX replay passed: offset=%0d calibrated_arrival=%0d read_cycle=%0d overrun=%b",
                read_offset, calibrated_arrival, observed_read_cycle, expect_overrun), UVM_LOW)
    endtask

    task automatic check_calibrated_rx_boundary(input int only_offset = 2);
        int reference_start;
        int reference_arrival;
        int trial_start;
        int trial_arrival;
        time reference_launch;
        time trial_launch;

        run_rx_boundary_trial(0, 0, 0, 0, reference_start, reference_arrival, reference_launch);
        run_rx_boundary_trial(0, 0, 0, 0, trial_start, trial_arrival, trial_launch);

        if (trial_start != reference_start || trial_arrival != reference_arrival || trial_launch != reference_launch) begin
            `uvm_fatal("FIFO_CAL", "RX arrival calibration was not repeatable")
            return;
        end

        for (int offset = -1; offset <= 1; offset++) begin
            if (only_offset == 2 || offset == only_offset)
                run_rx_boundary_trial(reference_start, reference_arrival, reference_launch, offset, trial_start, trial_arrival, trial_launch);
        end

    endtask

    // ------------------------------------------------------------
    // calibrated TX FIFO full-to-ready boundary

    task automatic run_tx_boundary_trial(input int calibrated_ready, input int write_offset, output int ready_cycle);

        logic [7:0] payloads[6] = '{
            8'b00011011,
            8'b11100100,
            8'b01010101,
            8'b10101010,
            8'b10000001,
            8'b01110110
        };
        bit calibration;
        bit expected_error;
        int write_cycle;
        int observed_write_cycle;
        int unsigned expected_count;
        int expected_rejected_count;
        bit write_done;
        logic ready_after_write;
        uart_apb_access_sequence request;

        calibration = (calibrated_ready == 0);
        if (calibration)
            write_cycle = 0;
        else
            write_cycle = calibrated_ready + write_offset;

        expected_error = !calibration && (write_offset < 0);
        if (calibration || expected_error)
            expected_count = 5;
        else
            expected_count = 6;

        if (expected_error)
            expected_rejected_count = 1;
        else
            expected_rejected_count = 0;

        ready_cycle = 0;
        observed_write_cycle = 0;
        write_done = 0;
        ready_after_write = 1'bx;

        if (!calibration && (write_offset < -1 || write_offset > 1 || write_cycle <= 2 || write_cycle >= int'(14 * BAUD_PHASE_CLKS))) begin
            `uvm_fatal("TX_BOUNDARY", "Invalid calibrated TX write target")
            return;
        end

        reset_vif.pulse_reset(3);
        #1ps;
        repeat (3) @(posedge apb_vif.PCLK);
        #1ps;
        configure_uart(3'b000);
        write_register(8'h14, 32'b10, 1'b0);

        // one frame is in the serializer and four remain in the FIFO
        for (int i = 0; i < 5; i++)
            write_register(8'h04, {24'b0, payloads[i]}, 1'b0);

        read_register(8'h0C, 32'b0, 1'b0);
        read_register(8'h18, 32'b0, 1'b0);
        @(posedge apb_vif.PCLK);
        #1ps;
        if (apb_vif.irq !== 1'b0 || apb_vif.PSEL !== 1'b0 ||
            uart_env.apb_scoreboard.expected_tx_queue.size() != 5 ||
            uart_env.apb_scoreboard.tx_checked_count != 0) begin
            `uvm_fatal("TX_BOUNDARY", "TX FIFO full precondition incorrect")
            return;
        end

        fork
            begin
                if (!calibration) begin
                    // start the APB access in time for the chosen write cycle
                    repeat (write_cycle - 2) @(posedge apb_vif.PCLK);
                    #1ps;
                    request = uart_apb_access_sequence::type_id::create("tx_boundary_write");
                    request.address = 8'h04;
                    request.is_write = 1'b1;
                    request.write_data = {24'b0, payloads[5]};
                    request.start(uart_env.apb_agent.apb_sequencer);
                end
                write_done = 1;
            end
            begin
                // sample ready BEFORE sequential updates, the first such edge
                // can accept a TXDATA write, even if space is freed on that edge
                for (int cycle = 1; cycle <= int'(14 * BAUD_PHASE_CLKS); cycle++) begin
                    @(apb_vif.sample_cb);
                    if (apb_vif.sample_cb.irq === 1'b1 && ready_cycle == 0)
                        ready_cycle = cycle;

                    if (apb_vif.sample_cb.PSEL === 1'b1 && apb_vif.sample_cb.PENABLE === 1'b1 && apb_vif.sample_cb.PREADY === 1'b1) begin
                        if (calibration || cycle != write_cycle || observed_write_cycle != 0 ||
                            apb_vif.sample_cb.PWRITE !== 1'b1 || apb_vif.sample_cb.PADDR !== 8'h04 || apb_vif.sample_cb.PWDATA !== {24'b0, payloads[5]})
                            `uvm_fatal("TX_SCHEDULE", "Unexpected TXDATA completion")
                        observed_write_cycle = cycle;
                        if (apb_vif.sample_cb.PSLVERR !== expected_error)
                            `uvm_fatal("TX_BOUNDARY", $sformatf("offset=%0d target=%0d expected_error=%b actual_error=%b",
                                write_offset, write_cycle, expected_error, apb_vif.sample_cb.PSLVERR))
                        #1ps;
                        ready_after_write = apb_vif.irq;
                        `uvm_info("TX_SCHEDULE", $sformatf("TXDATA completed at cycle %0d offset=%0d error=%b ready_after=%b",
                            cycle, write_offset, expected_error, ready_after_write), UVM_LOW)
                    end
                end
            end
        join

        if (!write_done || ready_cycle <= 2 || observed_write_cycle != write_cycle ||
            (!calibration && ready_cycle != calibrated_ready)) begin
            `uvm_fatal("TX_CAL", $sformatf("TX ready replay mismatch: observed=%0d calibrated=%0d write=%0d target=%0d",
                ready_cycle, calibrated_ready, observed_write_cycle, write_cycle))
            return;
        end

        if (!calibration) begin
            if (request.slave_error !== expected_error || (!expected_error && ready_after_write !== 1'b0)) begin
                `uvm_fatal("TX_BOUNDARY", "TXDATA response or refilled FIFO readiness incorrect")
                return;
            end
        end

        // check all accepted bytes using the independent TX monitor
        wait_for_tx_count(expected_count);
        repeat (2 * BAUD_PHASE_CLKS) @(posedge serial_vif.PCLK);
        #1ps;

        if (uart_env.apb_scoreboard.tx_checked_count != expected_count ||
            uart_env.apb_scoreboard.expected_tx_queue.size() != 0 ||
            uart_env.apb_scoreboard.tx_rejected_count != expected_rejected_count ||
            serial_vif.serial_out !== 1'b1) begin
            `uvm_fatal("TX_BOUNDARY", "TX boundary drain, ordering or count incorrect")
            return;
        end

        read_register(8'h0C, 32'b1, 1'b0);
        read_register(8'h10, 32'b0, 1'b0);
        read_register(8'h18, 32'b10, 1'b0);
        write_register(8'h14, 32'b0, 1'b0);

        if (calibration)
            `uvm_info("TX_CAL", $sformatf("TX first ready cycle=%0d", ready_cycle), UVM_LOW)
        else
            `uvm_info("TX_BOUNDARY", $sformatf("TX replay passed: offset=%0d ready_cycle=%0d write_cycle=%0d frames=%0d",
                write_offset, ready_cycle, observed_write_cycle, expected_count), UVM_LOW)
    endtask

    task automatic check_calibrated_tx_boundary(input int only_offset = 2);
        int reference_ready;
        int trial_ready;

        run_tx_boundary_trial(0, 0, reference_ready);
        run_tx_boundary_trial(0, 0, trial_ready);
        if (reference_ready != trial_ready) begin
            `uvm_fatal("TX_CAL", "TX ready calibration was not repeatable")
            return;
        end
        for (int offset = -1; offset <= 1; offset++) begin
            if (only_offset == 2 || offset == only_offset)
                run_tx_boundary_trial(reference_ready, offset, trial_ready);
        end
    endtask

    // ------------------------------------------------------------
    // run phase

    task run_phase(uvm_phase phase);

        // five accepted TX frames
        logic [7:0] tx_payloads[5] = '{
            8'b00011011,
            8'b11100100,
            8'b01010101,
            8'b10101010,
            8'b10000001
        };

        // six stored RX frames and one overflow frame
        logic [7:0] rx_payloads[7] = '{
            8'b00110101,
            8'b10000001,
            8'b11100111,
            8'b01010101,
            8'b10101010,
            8'b01111110,
            8'b11001100
        };

        bit run_rx_fill_partial;
        bit run_rx_wrap_order;
        bit run_rx_overflow;
        bit run_rx_overflow_order;
        bit run_rx_overrun_clear;
        bit run_rx_empty_read;
        int unsigned expected_partial_count;

        phase.raise_objection(this);

        begin_case();

        // wait for reset release
        wait (apb_vif.PRESETn == 1'b1);
        repeat (3) @(negedge apb_vif.PCLK);

        //////////////////////////////////////////////////
        //////// TX FIFO FULL AND REJECTED WRITE /////////
        //////////////////////////////////////////////////

        if (case_selected("fifo.tx_capacity")) begin

            configure_uart(3'b101);

            // leave one received frame pending in the RX FIFO
            send_rx_frame(8'b01101001);

            // first frame enters the transmitter, four remain queued
            for (int i = 0; i < 5; i++) begin
                write_register(8'h04, {24'b0, tx_payloads[i]}, 1'b0);
            end

            // TX FIFO full while RX data is available
            read_register(8'h0C, {30'b0, 2'b10}, 1'b0);

            // TX-ready must be low and RX-ready must be high
            read_register(8'h18, {28'b0, 4'b0001}, 1'b0);

            // a sixth immediate write must be rejected
            write_register(8'h04, {24'b0, 8'b11110000}, 1'b1);

            if (uart_env.apb_scoreboard.expected_tx_queue.size() != 5 || uart_env.apb_scoreboard.tx_rejected_count != 1)
                `uvm_fatal("FIFO_TX", "TX FIFO full or rejection count incorrect")

            // consume the pending RX byte while TX remains full
            read_register(8'h08, {24'b0, 8'b01101001}, 1'b0);

            // TX must still be full and RX must now be empty
            read_register(8'h0C, 32'b0, 1'b0);
            read_register(8'h18, 32'b0, 1'b0);

            if (uart_env.apb_scoreboard.expected_rx_queue.size() != 0)
                `uvm_fatal("FIFO_RX", "Pending RX frame was not removed")

            `uvm_info("FIFO_TX", "TX FIFO full with pending RX data and rejected write passed", UVM_LOW)

        end

        if (active_case != "" && case_selected("fifo.tx_order")) begin

            configure_uart(3'b101);
            // first frame enters the transmitter, four remain queued
            for (int i = 0; i < 5; i++) begin
                write_register(8'h04, {24'b0, tx_payloads[i]}, 1'b0);
            end

            wait_for_tx_count(5);
            repeat (13 * BAUD_PHASE_CLKS) @(posedge serial_vif.PCLK);
            if (serial_vif.serial_out !== 1'b1 || uart_env.apb_scoreboard.tx_checked_count != 5 || uart_env.apb_scoreboard.expected_tx_queue.size() != 0)
                `uvm_fatal("FIFO_TX", "TX FIFO drain or ordering incorrect")
            read_register(8'h0C, 32'b1, 1'b0);

        end

        if (active_case != "" && case_selected("fifo.tx_reject")) begin

            configure_uart(3'b101);
            // first frame enters the transmitter, four remain queued
            for (int i = 0; i < 5; i++) begin
                write_register(8'h04, {24'b0, tx_payloads[i]}, 1'b0);
            end

            write_register(8'h04, {24'b0, 8'b11110000}, 1'b1);
            if (uart_env.apb_scoreboard.tx_rejected_count != 1)
                `uvm_fatal("FIFO_TX", "TX FIFO rejection count incorrect")
            wait_for_tx_count(5);
            repeat (13 * BAUD_PHASE_CLKS) @(posedge serial_vif.PCLK);
            if (uart_env.apb_scoreboard.expected_tx_queue.size() != 0 || uart_env.apb_scoreboard.tx_checked_count != 5 || serial_vif.serial_out !== 1'b1)
                `uvm_fatal("FIFO_TX", "TX FIFO drain or ordering incorrect")

        end

        //////////////////////////////////////////////////
        /// TX FIFO ORDERING AND STORED CONFIGURATION ////
        //////////////////////////////////////////////////

        if (case_selected("fifo.tx_order_config")) begin

            if (active_case != "") begin
                configure_uart(3'b101);
                // first frame enters the transmitter, four remain queued
                for (int i = 0; i < 5; i++) begin
                    write_register(8'h04, {24'b0, tx_payloads[i]}, 1'b0);
                end

            end

            // change settings while previous frames are still queued
            configure_uart(3'b011);

            // all five queued frames must still use the original 8E2 format
            wait_for_tx_count(5);

            // allow the final stop bit to complete
            repeat (2 * BAUD_PHASE_CLKS) @(posedge serial_vif.PCLK);

            if (uart_env.apb_scoreboard.expected_tx_queue.size() != 0)
                `uvm_fatal("FIFO_TX", "TX FIFO expected queue not empty")

            // the FIFO must accept new data again
            read_register(8'h0C, 32'b00000000_00000000_00000000_00000001, 1'b0);

            // new frame must use the updated 8O1 configuration
            write_register(8'h04, {24'b0, 8'b00110110}, 1'b0);

            wait_for_tx_count(6);

            // allow enough idle time to detect an incorrectly accepted extra frame
            repeat (13 * BAUD_PHASE_CLKS) @(posedge serial_vif.PCLK);

            if (serial_vif.serial_out !== 1'b1 ||
                uart_env.apb_scoreboard.tx_checked_count != 6 ||
                uart_env.apb_scoreboard.expected_tx_queue.size() != 0)
                `uvm_fatal("FIFO_TX", "TX FIFO drain or ordering incorrect")

            `uvm_info("FIFO_TX", "TX FIFO ordering and configuration latching passed", UVM_LOW)

        end

        run_rx_fill_partial = case_selected("fifo.rx_fill_partial");
        run_rx_wrap_order = case_selected("fifo.rx_wrap_order");
        run_rx_overflow = case_selected("fifo.rx_overflow");
        run_rx_overflow_order = case_selected("fifo.rx_overflow_order");
        run_rx_overrun_clear = case_selected("fifo.rx_overrun_clear");
        run_rx_empty_read = case_selected("fifo.rx_empty_read");

        if (active_case == "")
            expected_partial_count = 3;
        else
            expected_partial_count = 2;

        //////////////////////////////////////////////////
        ///////// RX FIFO FILL AND PARTIAL DRAIN /////////
        //////////////////////////////////////////////////

        if (run_rx_fill_partial || run_rx_wrap_order || run_rx_overflow || run_rx_overflow_order || run_rx_overrun_clear || run_rx_empty_read) begin

            configure_uart(3'b101);

            // receive four frames without reading RXDATA
            for (int i = 0; i < 4; i++) begin
                send_rx_frame(rx_payloads[i]);
            end

            if (uart_env.apb_scoreboard.expected_rx_queue.size() != 4)
                `uvm_fatal("FIFO_RX", "RX FIFO did not fill to four entries")

            read_register(8'h0C, 32'b00000000_00000000_00000000_00000011, 1'b0);

            `uvm_info("FIFO_RX", "RX FIFO fill passed", UVM_LOW)

            // remove the oldest two entries
            for (int i = 0; i < 2; i++) begin
                read_register(8'h08, {24'b0, rx_payloads[i]}, 1'b0);
            end

            if (uart_env.apb_scoreboard.expected_rx_queue.size() != 2 || uart_env.apb_scoreboard.rx_checked_count != expected_partial_count)
                `uvm_fatal("FIFO_RX", "RX FIFO partial drain incorrect")

        end

        //////////////////////////////////////////////////
        /////////// RX FIFO POINTER WRAPAROUND ///////////
        //////////////////////////////////////////////////

        if (run_rx_wrap_order || run_rx_overflow || run_rx_overflow_order || run_rx_overrun_clear) begin

            // receive two more frames, filling the available entries
            for (int i = 4; i < 6; i++) begin
                send_rx_frame(rx_payloads[i]);
            end

            if (uart_env.apb_scoreboard.expected_rx_queue.size() != 4)
                `uvm_fatal("FIFO_RX", "RX FIFO wraparound fill incorrect")

            read_register(8'h0C, 32'b00000000_00000000_00000000_00000011, 1'b0);

        end

        //////////////////////////////////////////////////
        //////////////// RX FIFO OVERFLOW ////////////////
        //////////////////////////////////////////////////

        if (run_rx_overflow || run_rx_overflow_order || run_rx_overrun_clear) begin

            if (active_case != "")
                read_register(8'h10, 32'b0, 1'b0);

            // this seventh frame must be dropped because the FIFO is full
            send_rx_frame(rx_payloads[6]);

            if (uart_env.apb_scoreboard.rx_overflow_count != 1 || uart_env.apb_scoreboard.expected_rx_queue.size() != 4)
                `uvm_fatal("FIFO_RX", "RX FIFO overflow count incorrect")

            // ERROR_STATUS bit 1 must be set
            read_register(8'h10, 32'b00000000_00000000_00000000_00000010, 1'b0);

            `uvm_info("FIFO_RX", "RX FIFO overflow detection passed", UVM_LOW)

        end

        //////////////////////////////////////////////////
        /////// RX FIFO ORDERING AFTER WRAPAROUND ////////
        //////////////////////////////////////////////////
        if (run_rx_wrap_order || run_rx_overflow_order || run_rx_overrun_clear) begin

            // remaining entries must be frames 3, 4, 5 and 6
            for (int i = 2; i < 6; i++) begin
                read_register(8'h08, {24'b0, rx_payloads[i]}, 1'b0);
            end

            // FIFO must now be empty
            read_register(8'h0C, 32'b00000000_00000000_00000000_00000001, 1'b0);

            // an additional RXDATA read must fail
            if (active_case == "")
                read_register(8'h08, '0, 1'b1);

            if (active_case == "")
                `uvm_info("FIFO_RX", "RX FIFO ordering, wraparound and empty read passed", UVM_LOW)

        end

        //////////////////////////////////////////////////
        ////////// CLEAR STICKY OVERRUN STATUS ///////////
        //////////////////////////////////////////////////

        if (run_rx_overrun_clear) begin

            // write one to clear ERROR_STATUS bit 1
            write_register(8'h10, 32'b00000000_00000000_00000000_00000010, 1'b0);
            read_register(8'h10, '0, 1'b0);

        end

        if (active_case != "" && run_rx_empty_read) begin
            // consume the two remaining frames before checking an empty read
            for (int i = 2; i < 4; i++)
                read_register(8'h08, {24'b0, rx_payloads[i]}, 1'b0);
            read_register(8'h0C, 32'b1, 1'b0);
            read_register(8'h08, 32'b0, 1'b1);
        end

        //////////////////////////////////////////////////
        ///// RX FIFO READ DURING AN INCOMING FRAME //////
        //////////////////////////////////////////////////

        if (case_selected("fifo.rx_read_inflight")) begin

            if (active_case != "") begin
                configure_uart(3'b101);
            end

            begin

                logic [7:0] overlap_rx_payloads[5] = '{
                    8'b01101100,
                    8'b10010011,
                    8'b00011101,
                    8'b11100010,
                    8'b01011001
                };

                int unsigned expected_overflow_count;

                if (active_case == "")
                    expected_overflow_count = 1;
                else
                    expected_overflow_count = 0;

                // fill the RX FIFO with four frames
                for (int i = 0; i < 4; i++) begin
                    send_rx_frame(overlap_rx_payloads[i]);
                end

                read_register(8'h0C, 32'b11, 1'b0);

                // receive another frame while reading from the full FIFO
                fork
                    begin
                        send_rx_frame(overlap_rx_payloads[4]);
                    end

                    begin
                        // detect the beginning of the incoming frame
                        @(negedge serial_vif.serial_in);

                        // read the oldest byte while reception is in progress
                        repeat (2 * BAUD_PHASE_CLKS) @(posedge apb_vif.PCLK);

                        read_register(8'h08, {24'b0, overlap_rx_payloads[0]}, 1'b0);
                    end
                join

                // the fifth frame must occupy the newly available slot
                read_register(8'h0C, 32'b11, 1'b0);

                // no additional overrun error may be generated
                read_register(8'h10, 32'b0, 1'b0);

                if (uart_env.apb_scoreboard.expected_rx_queue.size() != 4 || uart_env.apb_scoreboard.rx_overflow_count != expected_overflow_count)
                    `uvm_fatal("FIFO_RX", "RX FIFO in-flight drain incorrect")

                // verify the four remaining bytes in order
                for (int i = 1; i < 5; i++) begin
                    read_register(8'h08, {24'b0, overlap_rx_payloads[i]}, 1'b0);
                end

                // the FIFO must be empty again
                read_register(8'h0C, 32'b1, 1'b0);

                `uvm_info("FIFO_RX", "RX FIFO in-flight drain and ordering passed", UVM_LOW)
            end

        end

        //////////////////////////////////////////////////
        ////////// RX FIFO READ NEAR FRAME END ///////////
        //////////////////////////////////////////////////

        if (case_selected("fifo.rx_read_late")) begin

            if (active_case != "") begin
                configure_uart(3'b101);
            end

            begin

                logic [7:0] late_rx_payloads[5] = '{
                    8'b00101011,
                    8'b11010010,
                    8'b01001101,
                    8'b10110100,
                    8'b01100111
                };

                int unsigned expected_overflow_count;

                if (active_case == "")
                    expected_overflow_count = 1;
                else
                    expected_overflow_count = 0;

                // fill the RX FIFO with four frames
                for (int i = 0; i < 4; i++) begin
                    send_rx_frame(late_rx_payloads[i]);
                end

                read_register(8'h0C, 32'b11, 1'b0);

                fork
                    begin
                        send_rx_frame(late_rx_payloads[4]);
                    end
                    begin
                        // request a read late in the fifth 8E2 frame
                        @(negedge serial_vif.serial_in);
                        repeat (11 * BAUD_PHASE_CLKS + BAUD_PHASE_CLKS / 4) @(posedge apb_vif.PCLK);
                        read_register(8'h08, {24'b0, late_rx_payloads[0]}, 1'b0);
                    end
                join

                // newly received data must refill the released slot
                read_register(8'h0C, 32'b11, 1'b0);
                read_register(8'h10, 32'b0, 1'b0);

                if (uart_env.apb_scoreboard.expected_rx_queue.size() != 4 || uart_env.apb_scoreboard.rx_overflow_count != expected_overflow_count)
                    `uvm_fatal("FIFO_RX", "RX FIFO late drain or overrun incorrect")

                // the four unread entries must remain in FIFO order
                for (int i = 1; i < 5; i++) begin
                    read_register(8'h08, {24'b0, late_rx_payloads[i]}, 1'b0);
                end

                read_register(8'h0C, 32'b1, 1'b0);

                `uvm_info("FIFO_RX", "RX FIFO late in-flight drain passed", UVM_LOW)
            end

        end

        //////////////////////////////////////////////////
        /////////// RX FIFO READ AFTER OVERRUN ///////////
        //////////////////////////////////////////////////

        if (case_selected("fifo.rx_read_after_overrun")) begin

            if (active_case != "") begin
                configure_uart(3'b101);
            end

            begin

                logic [7:0] post_rx_payloads[5] = '{
                    8'b01011011,
                    8'b10100100,
                    8'b00111101,
                    8'b11000010,
                    8'b01110110
                };

                int unsigned expected_overflow_count;

                if (active_case == "")
                    expected_overflow_count = 2;
                else
                    expected_overflow_count = 1;

                // fill the RX FIFO before the fifth frame arrives
                for (int i = 0; i < 4; i++) begin
                    send_rx_frame(post_rx_payloads[i]);
                end

                read_register(8'h0C, 32'b11, 1'b0);

                fork
                    begin
                        // the fifth frame must be rejected while RX FIFO is full
                        send_rx_frame(post_rx_payloads[4]);
                    end

                    begin
                        // delay the APB read until after the full 8E2 frame
                        @(negedge serial_vif.serial_in);
                        repeat (13 * BAUD_PHASE_CLKS) @(posedge apb_vif.PCLK);
                        read_register(8'h08, {24'b0, post_rx_payloads[0]}, 1'b0);
                    end
                join

                // the later read frees one slot, but cannot restore lost data
                read_register(8'h0C, 32'b11, 1'b0);
                read_register(8'h10, 32'b10, 1'b0);

                if (uart_env.apb_scoreboard.expected_rx_queue.size() != 3 || uart_env.apb_scoreboard.rx_overflow_count != expected_overflow_count)
                    `uvm_fatal("FIFO_RX", "RX FIFO post-completion overflow incorrect")

                // preserve the three unread entries in their original order
                for (int i = 1; i < 4; i++) begin
                    read_register(8'h08, {24'b0, post_rx_payloads[i]}, 1'b0);
                end

                read_register(8'h0C, 32'b1, 1'b0);

                // clear only the new sticky overrun event
                write_register(8'h10, 32'b10, 1'b0);
                read_register(8'h10, 32'b0, 1'b0);

                `uvm_info("FIFO_RX", "RX FIFO post-completion overflow and ordering passed", UVM_LOW)
            end

        end

        if (active_case == "") begin

            // ------------------------------------------------------------
            // check the counts before the boundary trials

            if (uart_env.apb_scoreboard.ctrl_write_count != 3 ||
                uart_env.apb_scoreboard.ctrl_read_count != 3 ||
                uart_env.apb_scoreboard.tx_checked_count != 6 ||
                uart_env.apb_scoreboard.tx_rejected_count != 1 ||
                uart_env.apb_scoreboard.rx_checked_count != 21 ||
                uart_env.apb_scoreboard.rx_overflow_count != 2 ||
                uart_env.apb_scoreboard.rx_empty_read_count != 1 ||
                uart_env.apb_scoreboard.expected_tx_queue.size() != 0 ||
                uart_env.apb_scoreboard.expected_rx_queue.size() != 0)
                `uvm_fatal("UART_FIFO", "Final FIFO scoreboard counts incorrect")

        end

        // each boundary trial resets the scoreboard, so run them after the count checks
        
        //////////////////////////////////////////////////
        //////////////// RX FIFO BOUNDARY ////////////////
        //////////////////////////////////////////////////

        if (active_case == "")
            check_calibrated_rx_boundary();
        else begin
            for (int offset = -1; offset <= 1; offset++) begin
                if (case_selected($sformatf("fifo.rx_boundary.%0d", offset)))
                    check_calibrated_rx_boundary(offset);
            end
        end

        //////////////////////////////////////////////////
        //////////////// TX FIFO BOUNDARY ////////////////
        //////////////////////////////////////////////////

        if (active_case == "")
            check_calibrated_tx_boundary();
        else begin
            for (int offset = -1; offset <= 1; offset++) begin
                if (case_selected($sformatf("fifo.tx_boundary.%0d", offset)))
                    check_calibrated_tx_boundary(offset);
            end
        end

        if (active_case == "")
            `uvm_info("UART_FIFO", "TX and RX FIFO regression passed", UVM_LOW)

        finish_case();

        phase.drop_objection(this);

    endtask

endclass
