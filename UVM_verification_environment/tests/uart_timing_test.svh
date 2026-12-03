
class uart_timing_test extends uart_base_test;

    `uvm_component_utils(uart_timing_test)

    // UART timing
    localparam int unsigned CLK_FREQ = 50_000_000;
    localparam int unsigned BAUD_RATE = 115_200;
    localparam int unsigned BAUD_PHASE_CLKS = (CLK_FREQ + BAUD_RATE / 2) / BAUD_RATE;
    localparam int unsigned GLITCH_START = BAUD_PHASE_CLKS / 2 - 33;
    localparam int unsigned CENTER_GLITCH_START = BAUD_PHASE_CLKS / 2 - 5;
    localparam int unsigned GLITCH_LENGTH = 12;

    // ------------------------------------------------------------
    // constructor

    function new(string name = "uart_timing_test", uvm_component parent = null);
        super.new(name, parent);
    endfunction

    // ------------------------------------------------------------
    // send one serial input frame

    task automatic send_frame(
        input logic [7:0] data,
        input int unsigned bit_clocks = 0,
        input int unsigned start_offset = 0,
        input int signed glitch_symbol = -1,
        input int unsigned glitch_start = GLITCH_START,
        input logic [2:0] frame_config = 3'b001,
        input int unsigned glitch_length = GLITCH_LENGTH
    );

        uart_serial_rx_sequence request;

        request = uart_serial_rx_sequence::type_id::create("timing_rx_request");

        // use 8E1 for the timing regression
        request.frame_data = data;
        request.frame_config = frame_config;

        // configure timing variation
        request.frame_bit_clocks = bit_clocks;
        request.frame_start_offset = start_offset;

        // configure optional noise injection
        request.frame_glitch_symbol = glitch_symbol;

        if (glitch_symbol != -1) begin
            request.frame_glitch_start = glitch_start;
            request.frame_glitch_length = glitch_length;
        end

        request.start(uart_env.serial_agent.serial_sequencer);

    endtask

    // ------------------------------------------------------------
    // send a short low pulse without a complete UART frame

    task automatic send_false_start(input int unsigned pulse_clocks);

        uart_serial_rx_sequence request;

        request = uart_serial_rx_sequence::type_id::create("false_start_request");

        request.frame_config = 3'b001;
        request.false_start_clocks = pulse_clocks;
        request.start(uart_env.serial_agent.serial_sequencer);

    endtask

    // ------------------------------------------------------------
    // verify one APB register read

    task automatic check_register(input logic [7:0] address, input logic [31:0] expected_data);

        uart_apb_access_sequence request;

        request = uart_apb_access_sequence::type_id::create("timing_apb_request");

        request.address = address;
        request.is_write = 1'b0;
        request.write_data = '0;

        request.start(uart_env.apb_agent.apb_sequencer);

        if (request.slave_error !== 1'b0 || request.read_data !== expected_data)
            `uvm_fatal("UART_TIMING", $sformatf("APB mismatch: address=%02h expected=%032b actual=%032b error=%b",
                address, expected_data, request.read_data, request.slave_error))

    endtask

    // ------------------------------------------------------------
    // verify and consume one received frame

    task automatic check_rx(input logic [7:0] expected_data);

        check_register(8'h08, {24'b0, expected_data});

        // the expected RX FIFO must be empty after this read
        if (uart_env.apb_scoreboard.expected_rx_queue.size() != 0)
            `uvm_fatal("UART_TIMING", "Unexpected RX frames remain in scoreboard")

    endtask

    // ------------------------------------------------------------
    // run phase

    task run_phase(uvm_phase phase);

        uart_apb_ctrl_sequence ctrl_request;

        // bit periods for faster, nominal and slower baud rates
        int unsigned bit_periods[3] = '{
            425,
            434,
            443
        };

        // selected start offsets in PCLK cycles
        int unsigned start_offsets[7] = '{
            0,
            4,
            9,
            13,
            18,
            23,
            27
        };

        // different data patterns
        logic [7:0] patterns[7] = '{
            8'b10100110,
            8'b00000000,
            8'b11111111,
            8'b01010101,
            8'b10101010,
            8'b10000001,
            8'b00111100
        };

        // noise locations: start, first data, last data, parity, stop
        int signed glitch_symbols[5] = '{
            -2,
            0,
            7,
            8,
            9
        };

        logic [7:0] glitch_payloads[5] = '{
            8'b10100110,
            8'b00000000,
            8'b11111111,
            8'b01010101,
            8'b00111100
        };

        // short glitches at four points near the bit center
        int unsigned vote_glitch_offsets[4] = '{
            160,
            187,
            214,
            241
        };
        int signed vote_glitch_symbols[8] = '{
            -2,
            0,
            0,
            7,
            7,
            8,
            8,
            9
        };
        logic [7:0] vote_glitch_data[8] = '{
            8'b10100110,
            8'b00000000,
            8'b00000001,
            8'b00000000,
            8'b10000000,
            8'b01010101,
            8'b00000001,
            8'b00111100
        };

        // majority-corruption cases: data low, data high, and even parity
        int signed multi_vote_symbols[3] = '{
            0,
            7,
            8
        };
        logic [7:0] multi_vote_data[3] = '{
            8'b00000000,
            8'b10000000,
            8'b00000000
        };
        logic [7:0] multi_vote_expected[3] = '{
            8'b00000001,
            8'b00000000,
            8'b00000000
        };

        logic [7:0] expected_data;
        int unsigned expected_count;

        phase.raise_objection(this);

        begin_case();

        wait (apb_vif.PRESETn == 1'b1);
        repeat (3) @(negedge apb_vif.PCLK);

        // ------------------------------------------------------------
        // configure 8E1

        ctrl_request = uart_apb_ctrl_sequence::type_id::create("ctrl_request");

        ctrl_request.ctrl_value = 3'b001;
        ctrl_request.start(uart_env.apb_agent.apb_sequencer);

        expected_count = 0;

        //////////////////////////////////////////////////
        ///////////// FALSE-START REJECTION //////////////
        //////////////////////////////////////////////////

        if (active_case == "") begin

            send_false_start(20);
            send_false_start(120);

            // no received data or framing error should be present
            check_register(8'h0C, 32'b1);
            check_register(8'h10, 32'b0);

            if (uart_env.apb_scoreboard.expected_rx_queue.size() != 0 || uart_env.apb_scoreboard.rx_checked_count != 0)
                `uvm_fatal("UART_TIMING", "False start created an RX frame")

            `uvm_info("UART_TIMING", "False-start rejection passed", UVM_LOW)

        end

        if (active_case != "" && case_selected("timing.false_start.20")) begin

            send_false_start(20);

            // no received data or framing error should be present
            check_register(8'h0C, 32'b1);
            check_register(8'h10, 32'b0);

            if (uart_env.apb_scoreboard.expected_rx_queue.size() != 0 || uart_env.apb_scoreboard.rx_checked_count != 0)
                `uvm_fatal("UART_TIMING", "False start created an RX frame")

        end

        if (active_case != "" && case_selected("timing.false_start.120")) begin

            send_false_start(120);

            // no received data or framing error should be present
            check_register(8'h0C, 32'b1);
            check_register(8'h10, 32'b0);

            if (uart_env.apb_scoreboard.expected_rx_queue.size() != 0 || uart_env.apb_scoreboard.rx_checked_count != 0)
                `uvm_fatal("UART_TIMING", "False start created an RX frame")

        end

        //////////////////////////////////////////////////
        //////////// BACK-TO-BACK UART FRAMES ////////////
        //////////////////////////////////////////////////

        if (case_selected("timing.back_to_back")) begin

            // send four frames without an extra idle bit period
            for (int i = 0; i < 4; i++) begin
                send_frame(patterns[i]);
            end

            // all four entries must be available
            if (uart_env.apb_scoreboard.expected_rx_queue.size() != 4)
                `uvm_fatal("UART_TIMING", "Back-to-back RX frame count incorrect")

            check_register(8'h0C, 32'b11);

            // verify the order of the four received frames
            for (int i = 0; i < 4; i++) begin
                check_register(8'h08, {24'b0, patterns[i]});
                expected_count++;
            end

            check_register(8'h0C, 32'b1);

            if (uart_env.apb_scoreboard.rx_checked_count != expected_count || uart_env.apb_scoreboard.expected_rx_queue.size() != 0)
                `uvm_fatal("UART_TIMING", "Back-to-back verification incorrect")

            uart_env.coverage_collector.record_scenario(0);

            `uvm_info("UART_TIMING", "Back-to-back frames passed", UVM_LOW)

        end

        //////////////////////////////////////////////////
        //////// BAUD MISMATCH AND START OFFSETS /////////
        //////////////////////////////////////////////////

        for (int period_index = 0; period_index < 3; period_index++) begin

            for (int offset_index = 0; offset_index < 7; offset_index++) begin
                if (!case_selected($sformatf("timing.baud.%0d.%0d", period_index, offset_index)))
                    continue;

                expected_data = patterns[(period_index + offset_index) % 7];

                send_frame(expected_data, bit_periods[period_index], start_offsets[offset_index]);

                check_rx(expected_data);
                expected_count++;

                if (uart_env.apb_scoreboard.rx_checked_count != expected_count)
                    `uvm_fatal("UART_TIMING", $sformatf("RX count mismatch: bit_clocks=%0d offset=%0d", bit_periods[period_index],start_offsets[offset_index]))

                // record the verified timing combination
                uart_env.coverage_collector.record_timing(bit_periods[period_index], start_offsets[offset_index]);

            end

            if (active_case == "")
                `uvm_info("UART_TIMING", $sformatf("Baud timing passed: %0d clocks per bit", bit_periods[period_index]), UVM_LOW)

        end

        if (active_case == "")
            `uvm_info("UART_TIMING", "Baud mismatch and start offsets passed", UVM_LOW)

        //////////////////////////////////////////////////
        //////////////// NOISE TOLERANCE /////////////////
        //////////////////////////////////////////////////

        for (int glitch_index = 0; glitch_index < 5; glitch_index++) begin

            if (!case_selected($sformatf("timing.noise.%0d", glitch_index)))
                continue;

            send_frame(glitch_payloads[glitch_index], BAUD_PHASE_CLKS, 0, glitch_symbols[glitch_index]);

            // a short glitch must not corrupt the received byte
            check_rx(glitch_payloads[glitch_index]);

            expected_count++;

            if (uart_env.apb_scoreboard.rx_checked_count != expected_count)
                `uvm_fatal("UART_TIMING", "Glitch test RX count incorrect")

            // record the verified glitch location
            uart_env.coverage_collector.record_glitch(glitch_symbols[glitch_index]);

            `uvm_info("UART_TIMING", $sformatf("Noise test passed: glitch_symbol=%0d data=%08b",
                glitch_symbols[glitch_index], glitch_payloads[glitch_index]), UVM_LOW)

        end

        //////////////////////////////////////////////////
        ///////////// SINGLE SAMPLE GLITCHES /////////////
        //////////////////////////////////////////////////

        for (int glitch_index = 0; glitch_index < 5; glitch_index++) begin

            if (!case_selected($sformatf("timing.center_glitch.%0d", glitch_index)))
                continue;

            send_frame(glitch_payloads[glitch_index], BAUD_PHASE_CLKS, 0, glitch_symbols[glitch_index], CENTER_GLITCH_START);

            check_rx(glitch_payloads[glitch_index]);
            expected_count++;

            if (uart_env.apb_scoreboard.rx_checked_count != expected_count)
                `uvm_fatal("UART_TIMING", "Center-glitch RX count incorrect")

        end

        if (active_case == "")
            `uvm_info("UART_TIMING", "Center-region glitch tests passed", UVM_LOW)

        //////////////////////////////////////////////////
        /////////////// SHORT GLITCH SWEEP ///////////////
        //////////////////////////////////////////////////

        for (int offset_index = 0; offset_index < 4; offset_index++) begin
            for (int case_index = 0; case_index < 8; case_index++) begin
                if (!case_selected($sformatf("timing.vote_glitch.%0d.%0d", offset_index, case_index)))
                    continue;

                send_frame(vote_glitch_data[case_index], BAUD_PHASE_CLKS, 0, vote_glitch_symbols[case_index], vote_glitch_offsets[offset_index]);

                check_rx(vote_glitch_data[case_index]);
                check_register(8'h10, 32'b0);
                expected_count++;

                if (uart_env.apb_scoreboard.rx_checked_count != expected_count)
                    `uvm_fatal("UART_TIMING", $sformatf("Vote-glitch count mismatch: offset=%0d case=%0d", vote_glitch_offsets[offset_index], case_index))

                // let a false start from stop-bit noise expire before the next frame
                if (vote_glitch_symbols[case_index] == 9) begin
                    repeat (BAUD_PHASE_CLKS) @(negedge serial_vif.PCLK);

                    // no phantom RX frame or sticky error after the idle interval
                    check_register(8'h0C, 32'b1);
                    check_register(8'h10, 32'b0);
                    if (uart_env.apb_scoreboard.expected_rx_queue.size() != 0)
                        `uvm_fatal("UART_TIMING", "Stop-bit noise created an extra RX frame")
                end

            end
        end

        if (active_case == "")
            `uvm_info("UART_TIMING", "Short-glitch position and polarity sweep passed", UVM_LOW)

        //////////////////////////////////////////////////
        ////////////// MAJORITY CORRUPTION ///////////////
        //////////////////////////////////////////////////

        for (int case_index = 0; case_index < 3; case_index++) begin
            if (!case_selected($sformatf("timing.majority.%0d", case_index)))
                continue;

            `uvm_info("UART_TIMING", $sformatf(
                "Majority-corruption case %0d: symbol=%0d data=%08b",
                case_index, multi_vote_symbols[case_index], multi_vote_data[case_index]), UVM_LOW)

            send_frame(multi_vote_data[case_index], BAUD_PHASE_CLKS, 0, multi_vote_symbols[case_index], 184, 3'b001, 68);

            // expected byte and parity error come from the test vector
            check_register(8'h08, {23'b0, 1'b1, multi_vote_expected[case_index]});
            check_register(8'h0C, 32'b1);
            check_register(8'h10, 32'b0);
            expected_count++;

            if (uart_env.apb_scoreboard.rx_checked_count != expected_count || uart_env.apb_scoreboard.expected_rx_queue.size() != 0)
                `uvm_fatal("UART_TIMING", $sformatf("Majority-corruption RX count mismatch: case=%0d", case_index))
        end

        if (active_case == "" || active_case == "timing.majority.0" || active_case == "timing.majority.1" || active_case == "timing.majority.2") begin

            // do not couple noise injection to the next configuration test
            repeat (BAUD_PHASE_CLKS) @(negedge serial_vif.PCLK);
            check_register(8'h0C, 32'b1);
            check_register(8'h10, 32'b0);

            if (active_case == "")
                `uvm_info("UART_TIMING", "Majority-corruption data/parity cases passed", UVM_LOW)

        end

        //////////////////////////////////////////////////
        /////////// STOP BIT GLITCH TOLERANCE ////////////
        //////////////////////////////////////////////////

        for (int unsigned stop_offset = 210; stop_offset <= 246; stop_offset += 12) begin
            if (!case_selected($sformatf("timing.stop_glitch.%0d", stop_offset)))
                continue;

            send_frame(8'b00111100, BAUD_PHASE_CLKS, 0, 9, stop_offset, 3'b001, 16);

            check_rx(8'b00111100);
            check_register(8'h10, 32'b0);
            expected_count++;

            // allow the receiver to reject a false start caused by stop bit noise
            repeat (BAUD_PHASE_CLKS) @(negedge serial_vif.PCLK);
            check_register(8'h0C, 32'b1);
            check_register(8'h10, 32'b0);

            if (uart_env.apb_scoreboard.rx_checked_count != expected_count || uart_env.apb_scoreboard.expected_rx_queue.size() != 0)
                `uvm_fatal("UART_TIMING", $sformatf("Stop-glitch sweep count mismatch: offset=%0d", stop_offset))
        end

        if (active_case == "")
            `uvm_info("UART_TIMING", "Stop-bit vote-window glitch sweep passed", UVM_LOW)

        //////////////////////////////////////////////////
        ///////////// CTRL CHANGE DURING RX //////////////
        //////////////////////////////////////////////////

        if (case_selected("timing.rx_config_capture")) begin

            fork
                begin
                    // this active frame must keep the original 8E1 mode
                    send_frame(8'b10010110);
                end

                begin
                    uart_apb_ctrl_sequence change_request;

                    @(negedge serial_vif.serial_in);
                    repeat (3 * BAUD_PHASE_CLKS) @(posedge serial_vif.PCLK);

                    change_request = uart_apb_ctrl_sequence::type_id::create("mid_frame_ctrl_request");
                    change_request.ctrl_value = 3'b111;
                    change_request.start(uart_env.apb_agent.apb_sequencer);
                end
            join

            check_rx(8'b10010110);
            expected_count++;

            // the next frame must use the newly selected 8O2 mode
            send_frame(8'b01101001, 0, 0, -1, GLITCH_START, 3'b111);
            check_rx(8'b01101001);
            expected_count++;

            // return to 8E1 for the end-of-test idle checks
            ctrl_request = uart_apb_ctrl_sequence::type_id::create("restore_ctrl_request");
            ctrl_request.ctrl_value = 3'b001;
            ctrl_request.start(uart_env.apb_agent.apb_sequencer);

            `uvm_info("UART_TIMING", "RX configuration capture passed", UVM_LOW)

        end
        if (active_case == "") begin

            // ------------------------------------------------------------
            // check the counts before the start and stop tests

            check_register(8'h0C, 32'b1);
            check_register(8'h10, 32'b0);
            check_register(8'h18, 32'b10);

            if (expected_count != 76 ||
                uart_env.apb_scoreboard.ctrl_write_count != 3 ||
                uart_env.apb_scoreboard.ctrl_read_count != 3 ||
                uart_env.apb_scoreboard.rx_checked_count != 76 ||
                uart_env.apb_scoreboard.rx_overflow_count != 0 ||
                uart_env.apb_scoreboard.expected_rx_queue.size() != 0 ||
                uart_env.apb_scoreboard.expected_tx_queue.size() != 0)
                `uvm_fatal("UART_TIMING", "Final timing regression counts incorrect")

            if (serial_vif.serial_in !== 1'b1 || serial_vif.serial_out !== 1'b1 || apb_vif.irq !== 1'b0)
                `uvm_fatal("UART_TIMING", "UART idle state incorrect")

        end

        //////////////////////////////////////////////////
        ///////// START AND STOP MAJORITY VOTING /////////
        //////////////////////////////////////////////////

        if (case_selected("timing.mixed_false_start")) begin

            send_false_start(175);
            repeat (12 * BAUD_PHASE_CLKS) @(negedge serial_vif.PCLK);
            check_register(8'h0C, 32'b1);
            check_register(8'h10, 32'b0);
            if (uart_env.apb_scoreboard.expected_rx_queue.size() != 0 || uart_env.apb_scoreboard.rx_checked_count != expected_count)
                `uvm_fatal("RX_VOTING", "Mixed-sample false start created a frame")
            `uvm_info("RX_VOTING", "Mixed-sample false start rejected", UVM_LOW)

        end
        // one narrow high glitch within a valid low start must be tolerated
        // also exercises odd-to-even configuration capture without reset
        for (int i = 0; i < 4; i++) begin
            if (!case_selected($sformatf("timing.start_glitch.%0d", i)))
                continue;

            send_frame(8'b10100110, BAUD_PHASE_CLKS, 0, -2, vote_glitch_offsets[i], 3'b001, 16);
            check_rx(8'b10100110);
            check_register(8'h10, 32'b0);
            expected_count++;
        end
        if (active_case == "")
            `uvm_info("RX_VOTING", "Start-bit narrow-glitch sweep passed", UVM_LOW)

        // in 8E2 the first stop bit has its own majority-voting expression
        if (active_case == "") begin

            ctrl_request = uart_apb_ctrl_sequence::type_id::create("first_stop_ctrl_request");
            ctrl_request.ctrl_value = 3'b101;
            ctrl_request.start(uart_env.apb_agent.apb_sequencer);

        end
        for (int i = 0; i < 4; i++) begin
            if (!case_selected($sformatf("timing.first_stop_glitch.%0d", i)))
                continue;

            if (active_case != "") begin
                ctrl_request = uart_apb_ctrl_sequence::type_id::create("first_stop_ctrl_request");
                ctrl_request.ctrl_value = 3'b101;
                ctrl_request.start(uart_env.apb_agent.apb_sequencer);
            end

            send_frame(8'b00111100, BAUD_PHASE_CLKS, 0, 9, vote_glitch_offsets[i], 3'b101, 16);
            check_rx(8'b00111100);
            check_register(8'h10, 32'b0);
            expected_count++;
        end
        if (active_case == "")
            `uvm_info("RX_VOTING", "First-stop narrow-glitch sweep passed", UVM_LOW)

        // a wide low glitch covers a majority of the stop vote region
        for (int i = 0; i < 2; i++) begin
            uart_apb_access_sequence clear_request;
            logic [2:0] frame_config;

            bit run_discard;
            bit run_flag;

            run_discard = case_selected($sformatf("timing.corrupt_stop.%0d", i));
            run_flag = case_selected($sformatf("timing.corrupt_stop_flag.%0d", i));
            if (!run_discard && !run_flag)
                continue;

            // use two stop bits first, then one stop bit
            if (i == 0)
                frame_config = 3'b101;
            else
                frame_config = 3'b001;

            if (i == 1 || active_case != "") begin
                ctrl_request = uart_apb_ctrl_sequence::type_id::create("final_stop_ctrl_request");
                ctrl_request.ctrl_value = frame_config;
                ctrl_request.start(uart_env.apb_agent.apb_sequencer);
            end
            if (active_case != "" && run_flag)
                check_register(8'h10, 32'b0);
            send_frame(8'b00111100, BAUD_PHASE_CLKS, 0, 9, 184, frame_config, 68);
            repeat (12 * BAUD_PHASE_CLKS) @(negedge serial_vif.PCLK);
            if (run_discard)
                check_register(8'h0C, 32'b1);
            if (run_flag)
                check_register(8'h10, 32'b1);
            if (run_discard && (uart_env.apb_scoreboard.expected_rx_queue.size() != 0 || uart_env.apb_scoreboard.rx_checked_count != expected_count))
                `uvm_fatal("RX_VOTING", "Majority-corrupted stop produced RX data")

            if (run_flag) begin

                clear_request = uart_apb_access_sequence::type_id::create("voting_clear_request");
                clear_request.address = 8'h10;
                clear_request.is_write = 1'b1;
                clear_request.write_data = 32'b1;
                clear_request.start(uart_env.apb_agent.apb_sequencer);
                if (clear_request.slave_error !== 1'b0)
                    `uvm_fatal("RX_VOTING", "Framing error clear failed")
                check_register(8'h10, 32'b0);

            end
            if (active_case == "")
                `uvm_info("RX_VOTING", $sformatf("Majority-corrupted stop rejected: two_stop=%0d", i == 0), UVM_LOW)
        end

        if (active_case == "") begin

            check_register(8'h0C, 32'b1);
            check_register(8'h18, 32'b10);
            if (expected_count != 84 || uart_env.apb_scoreboard.rx_checked_count != 84 ||
                uart_env.apb_scoreboard.ctrl_write_count != 5 ||
                uart_env.apb_scoreboard.ctrl_read_count != 5 ||
                uart_env.apb_scoreboard.rx_overflow_count != 0 ||
                uart_env.apb_scoreboard.expected_rx_queue.size() != 0 ||
                uart_env.apb_scoreboard.expected_tx_queue.size() != 0 ||
                serial_vif.serial_in !== 1'b1 || serial_vif.serial_out !== 1'b1 ||
                apb_vif.irq !== 1'b0)
                `uvm_fatal("RX_VOTING", "Final voting regression state incorrect")

            `uvm_info("UART_TIMING", "UART timing, noise and configuration regression passed: 84 RX frames", UVM_LOW)

        end

        if (active_case != "") begin
            if (uart_env.apb_scoreboard.rx_checked_count != expected_count || uart_env.apb_scoreboard.expected_rx_queue.size() != 0 || uart_env.apb_scoreboard.expected_tx_queue.size() != 0)
                `uvm_fatal("UART_TIMING", "Isolated timing scoreboard counts incorrect")
        end

        finish_case();

        phase.drop_objection(this);

    endtask

endclass
