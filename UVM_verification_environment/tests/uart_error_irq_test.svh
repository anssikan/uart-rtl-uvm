
class uart_error_irq_test extends uart_base_test;

    `uvm_component_utils(uart_error_irq_test)

    // UART timing
    localparam int unsigned CLK_FREQ = 50_000_000;
    localparam int unsigned BAUD_RATE = 115_200;
    localparam int unsigned BAUD_PHASE_CLKS = (CLK_FREQ + BAUD_RATE / 2) / BAUD_RATE;

    // ------------------------------------------------------------
    // constructor

    function new(string name = "uart_error_irq_test", uvm_component parent = null);
        super.new(name, parent);
    endfunction

    // ------------------------------------------------------------
    // APB write

    task automatic write_register(input logic [7:0] address, input logic [31:0] data, input logic expected_error);

        uart_apb_access_sequence request;

        request = uart_apb_access_sequence::type_id::create("write_request");

        request.address = address;
        request.is_write = 1'b1;
        request.write_data = data;

        request.start(uart_env.apb_agent.apb_sequencer);

        if (request.slave_error !== expected_error)
            `uvm_fatal("ERROR_APB", $sformatf("WRITE address=%02h expected_error=%b actual_error=%b", address, expected_error, request.slave_error))

    endtask

    // ------------------------------------------------------------
    // APB read

    task automatic read_register(input logic [7:0] address, input logic [31:0] expected_data, input logic expected_error);

        uart_apb_access_sequence request;

        request = uart_apb_access_sequence::type_id::create("read_request");

        request.address = address;
        request.is_write = 1'b0;
        request.write_data = '0;

        request.start(uart_env.apb_agent.apb_sequencer);

        if (request.slave_error !== expected_error)
            `uvm_fatal("ERROR_APB", $sformatf("READ address=%02h expected_error=%b actual_error=%b", address, expected_error, request.slave_error))

        if (!expected_error && request.read_data !== expected_data)
            `uvm_fatal("ERROR_APB", $sformatf("READ address=%02h expected=%032b actual=%032b", address, expected_data, request.read_data))

    endtask

    // ------------------------------------------------------------
    // check one pending interrupt source

    task automatic check_irq_source(input logic [31:0] mask, input logic [31:0] expected_data);

        uart_apb_access_sequence request;

        request = uart_apb_access_sequence::type_id::create("irq_source_request");
        request.address = 8'h18;
        request.is_write = 1'b0;
        request.write_data = '0;
        request.start(uart_env.apb_agent.apb_sequencer);

        if (request.slave_error !== 1'b0 || (request.read_data & mask) !== expected_data)
            `uvm_fatal("ERROR_IRQ", $sformatf("IRQ source mismatch: mask=%08h expected=%08h actual=%08h error=%b", mask, expected_data, request.read_data, request.slave_error))

    endtask

    // ------------------------------------------------------------
    // independent framing stimulus

    task automatic prepare_framing_fault(input logic [7:0] data, input bit parity_fault, input bit second_stop_fault, input bit check_flag, input bit enable_irq);

        if (second_stop_fault)
            write_register(8'h00, 32'b101, 1'b0);
        else
            write_register(8'h00, 32'b001, 1'b0);
        if (check_flag)
            read_register(8'h10, 32'b0, 1'b0);
        if (enable_irq) begin
            write_register(8'h14, 32'b0100, 1'b0);
            check_irq(1'b0);
        end

        if (second_stop_fault)
            send_rx_frame(data, parity_fault, 1'b0, 1'b1, 3'b101);
        else
            send_rx_frame(data, parity_fault, 1'b1);

    endtask

    // ------------------------------------------------------------
    // check interrupt pin

    task automatic check_irq(input logic expected_level);

        #1ps;

        if (apb_vif.irq !== expected_level)
            `uvm_fatal("ERROR_IRQ", $sformatf("IRQ mismatch: expected=%b actual=%b", expected_level, apb_vif.irq))

    endtask

    // ------------------------------------------------------------
    // transmit one frame into the UART receiver

    task automatic send_rx_frame(
        input logic [7:0] data,
        input logic parity_fault,
        input logic framing_fault,
        input logic second_stop_fault = 1'b0,
        input logic [2:0] frame_config = 3'b001
    );

        uart_serial_rx_sequence request;

        request = uart_serial_rx_sequence::type_id::create("rx_request");

        request.frame_data = data;
        request.frame_config = frame_config;
        request.parity_fault = parity_fault;
        request.framing_fault = framing_fault;
        request.second_stop_fault = second_stop_fault;

        request.start(uart_env.serial_agent.serial_sequencer);

        // ensure the receiver returns to idle before the next frame
        repeat (2 * BAUD_PHASE_CLKS) @(posedge serial_vif.PCLK);

    endtask

    // ------------------------------------------------------------
    // check one invalid APB transfer and its effect on valid registers

    task automatic check_invalid_access(input logic [7:0] address, input bit is_write, input logic [31:0] data);

        write_register(8'h00, 32'b001, 1'b0);
        write_register(8'h14, 32'b0001, 1'b0);

        if (is_write)
            write_register(address, data, 1'b1);
        else
            read_register(address, 32'b0, 1'b1);

        // rejected accesses must not change valid registers
        read_register(8'h00, 32'b001, 1'b0);
        read_register(8'h14, 32'b0001, 1'b0);
        read_register(8'h0C, 32'b001, 1'b0);
        check_irq(1'b0);

    endtask

    // ------------------------------------------------------------
    // create one overrun from the original five valid frames

    task automatic prepare_overrun(input logic [7:0] payloads[4], input bit enable_irq);

        write_register(8'h00, 32'b001, 1'b0);
        read_register(8'h10, 32'b0, 1'b0);
        if (enable_irq) begin
            write_register(8'h14, 32'b1000, 1'b0);
            check_irq(1'b0);
        end

        for (int i = 0; i < 4; i++)
            send_rx_frame(payloads[i], 1'b0, 1'b0);

        // the error must not be present before the fifth frame
        read_register(8'h10, 32'b0, 1'b0);
        if (enable_irq) begin
            read_register(8'h18, 32'b0011, 1'b0);
            check_irq(1'b0);
        end
        send_rx_frame(8'b11001100, 1'b0, 1'b0);
        read_register(8'h10, 32'b10, 1'b0);

    endtask

    // ------------------------------------------------------------
    // W1C boundary trial

    task automatic run_w1c_trial(
        input bit overrun,
        input int calibrated_start,
        input int calibrated_event,
        input int clear_offset,
        output int start_cycle,
        output int event_cycle
    );

        logic [7:0] payloads[4] = '{
            8'b00101101,
            8'b11010010,
            8'b01010110,
            8'b10101001
        };
        logic [31:0] error_mask;
        logic [31:0] irq_mask;
        logic [31:0] expected_status;
        logic [31:0] pending_irq_status;
        logic [31:0] expected_error_status;
        int expected_rx_count;
        int expected_overflow_count;
        logic expected_irq;
        logic final_irq;
        logic observed_irq;
        string source_name;
        int clear_cycle;
        int observed_clear_cycle;
        int first_mismatch_cycle;
        logic first_expected_irq;
        logic first_actual_irq;
        bit stimulus_done;
        bit clear_done;

        // select the error source and the expected FIFO state
        if (overrun) begin
            source_name = "overrun";
            error_mask = 32'b10;
            irq_mask = 32'b1000;
            expected_status = 32'b11;
            pending_irq_status = 32'b0011;
            expected_rx_count = 4;
            expected_overflow_count = 1;
        end
        else begin
            source_name = "framing";
            error_mask = 32'b01;
            irq_mask = 32'b0100;
            expected_status = 32'b01;
            pending_irq_status = 32'b0010;
            expected_rx_count = 0;
            expected_overflow_count = 0;
        end

        clear_cycle = 0;
        observed_clear_cycle = 0;
        first_mismatch_cycle = 0;
        first_expected_irq = 1'b0;
        first_actual_irq = 1'b0;
        start_cycle = 0;
        event_cycle = 0;
        stimulus_done = 0;
        clear_done = 0;

        // a zero event cycle means the trial only measures the error timing
        if (calibrated_event != 0) begin
            clear_cycle = calibrated_event + clear_offset;
            if (clear_offset < -1 || clear_offset > 1 || clear_cycle <= 2 || clear_cycle >= int'(14 * BAUD_PHASE_CLKS))
                `uvm_fatal("W1C_CAL", "Invalid calibrated W1C target")
        end

        reset_vif.pulse_reset(3);
        #1ps;
        repeat (3) @(posedge apb_vif.PCLK);
        #1ps;

        // select 8E1 and enable only the error being tested
        write_register(8'h00, 32'b001, 1'b0);
        write_register(8'h14, irq_mask, 1'b0);
        read_register(8'h14, irq_mask, 1'b0);
        read_register(8'h10, 32'b0, 1'b0);
        read_register(8'h0C, 32'b01, 1'b0);
        check_irq(1'b0);

        if (overrun) begin
            for (int i = 0; i < 4; i++)
                send_rx_frame(payloads[i], 1'b0, 1'b0);
        end

        read_register(8'h0C, expected_status, 1'b0);
        read_register(8'h18, pending_irq_status, 1'b0);
        read_register(8'h10, 32'b0, 1'b0);
        check_irq(1'b0);

        if (uart_env.apb_scoreboard.expected_rx_queue.size() != expected_rx_count || uart_env.apb_scoreboard.rx_overflow_count != 0)
            `uvm_fatal("W1C_CAL", "Incorrect RX precondition")

        @(posedge apb_vif.PCLK);
        #1ps;
        if (serial_vif.serial_in !== 1'b1 || apb_vif.PSEL !== 1'b0)
            `uvm_fatal("W1C_CAL", "Serial or APB interface not idle at launch")

        // send the frame, write W1C at the chosen cycle and watch both interfaces
        fork
            begin
                send_rx_frame(8'b11100110, 1'b0, !overrun);
                stimulus_done = 1;
            end
            begin
                if (clear_cycle != 0) begin
                    repeat (clear_cycle - 2) @(posedge apb_vif.PCLK);
                    #1ps;
                    write_register(8'h10, error_mask, 1'b0);
                end
                clear_done = 1;
            end
            begin
                for (int cycle = 1; cycle <= int'(14 * BAUD_PHASE_CLKS); cycle++) begin
                    @(apb_vif.sample_cb);

                    if (serial_vif.serial_in === 1'b0 && start_cycle == 0) begin
                        start_cycle = cycle;
                        if (calibrated_event != 0 && start_cycle != calibrated_start)
                            `uvm_fatal("W1C_CAL", "Serial start did not replay at the calibrated cycle")
                    end

                    if (apb_vif.sample_cb.PSEL === 1'b1 && apb_vif.sample_cb.PENABLE === 1'b1 && apb_vif.sample_cb.PREADY === 1'b1) begin
                        if (clear_cycle == 0 || cycle != clear_cycle || observed_clear_cycle != 0 ||
                            apb_vif.sample_cb.PWRITE !== 1'b1 || apb_vif.sample_cb.PADDR !== 8'h10 ||
                            apb_vif.sample_cb.PWDATA !== error_mask || apb_vif.sample_cb.PSLVERR !== 1'b0)
                            `uvm_fatal("W1C_SCHEDULE", $sformatf("%s unexpected APB transfer at cycle %0d (target %0d)", source_name, cycle, clear_cycle))
                        observed_clear_cycle = cycle;
                        `uvm_info("W1C_SCHEDULE", $sformatf("%s W1C completed at cycle %0d (offset %0d)", source_name, cycle, clear_offset), UVM_LOW)
                    end
                    if (clear_cycle != 0 && cycle == clear_cycle && observed_clear_cycle != cycle)
                        `uvm_fatal("W1C_SCHEDULE", "No W1C completion at the target cycle")

                    // check IRQ after the DUT has updated its registers
                    #1ps;
                    observed_irq = apb_vif.irq;
                    if (observed_irq !== 1'b0 && observed_irq !== 1'b1)
                        `uvm_fatal("W1C_CAL", "Unknown interrupt level")

                    if (observed_irq === 1'b1 && event_cycle == 0)
                        event_cycle = cycle;

                    if (calibrated_event == 0) begin
                        if (event_cycle != 0 && observed_irq !== 1'b1)
                            `uvm_fatal("W1C_CAL", "Calibrated error IRQ did not remain sticky")
                    end
                    else begin
                        expected_irq = (cycle >= calibrated_event) && !(clear_offset > 0 && cycle >= clear_cycle);
                        if (observed_irq !== expected_irq && first_mismatch_cycle == 0) begin
                            first_mismatch_cycle = cycle;
                            first_expected_irq = expected_irq;
                            first_actual_irq = observed_irq;
                        end
                    end
                end

                if (!stimulus_done || !clear_done)
                    `uvm_fatal("W1C_CAL", "Trial stimulus or APB sequence did not finish within observation window")
            end
        join

        if (first_mismatch_cycle != 0) begin
            if (clear_offset == 0 && first_mismatch_cycle == calibrated_event && event_cycle == 0)
                `uvm_fatal("W1C_PRIORITY", $sformatf("%s no error IRQ after calibrated collision: event_target=%0d clear_cycle=%0d",
                    source_name, calibrated_event, observed_clear_cycle))
            else
                `uvm_fatal("W1C_REPLAY", $sformatf("%s offset=%0d mismatch_cycle=%0d event_target=%0d first_irq_cycle=%0d clear_cycle=%0d expected_irq=%b actual_irq=%b",
                    source_name, clear_offset, first_mismatch_cycle, calibrated_event, event_cycle, observed_clear_cycle, first_expected_irq, first_actual_irq))
            return;
        end

        if (start_cycle == 0 || event_cycle <= start_cycle || event_cycle <= 2)
            `uvm_fatal("W1C_CAL", "No valid serial start and error IRQ observed")
        if (observed_clear_cycle != clear_cycle)
            `uvm_fatal("W1C_SCHEDULE", "Observed W1C completion did not match target")

        final_irq = (calibrated_event == 0 || clear_offset <= 0);
        // keep unknown IRQ values in the expected error bits
        expected_error_status = {32{final_irq}} & error_mask;
        read_register(8'h10, expected_error_status, 1'b0);
        if (active_case == "" || overrun)
            read_register(8'h18, pending_irq_status | ({32{final_irq}} & irq_mask), 1'b0);
        else
            check_irq_source(irq_mask, {32{final_irq}} & irq_mask);
        check_irq(final_irq);

        // check that the error did not change the expected RX FIFO contents
        if (uart_env.apb_scoreboard.rx_overflow_count != expected_overflow_count ||
            uart_env.apb_scoreboard.expected_rx_queue.size() != expected_rx_count)
            `uvm_fatal("W1C_CAL", "Incorrect RX scoreboard state after trial")
        if (overrun) begin
            for (int i = 0; i < 4; i++)
                read_register(8'h08, {24'b0, payloads[i]}, 1'b0);
        end
        if (active_case == "" || overrun)
            read_register(8'h0C, 32'b01, 1'b0);
        if (active_case == "")
            read_register(8'h08, 32'b0, 1'b1);
        // draining the FIFO must not clear the sticky error
        read_register(8'h10, expected_error_status, 1'b0);
        check_irq(final_irq);
        write_register(8'h10, error_mask, 1'b0);
        read_register(8'h10, 32'b0, 1'b0);
        check_irq(1'b0);
        write_register(8'h14, 32'b0, 1'b0);
        check_irq(1'b0);

        if (calibrated_event == 0)
            `uvm_info("W1C_CAL", $sformatf("%s calibration: start_cycle=%0d event_cycle=%0d delay=%0d clocks",
                source_name, start_cycle, event_cycle, event_cycle - start_cycle), UVM_LOW)
        else
            `uvm_info("W1C_PRIORITY", $sformatf("%s replay passed: offset=%0d event_cycle=%0d clear_cycle=%0d final_irq=%b",
                source_name, clear_offset, event_cycle, observed_clear_cycle, final_irq), UVM_LOW)

    endtask

    // ------------------------------------------------------------
    // measure the same event twice, then test the three clear cycles

    task automatic check_calibrated_w1c(input bit overrun, input int only_offset = 2);

        int reference_start;
        int reference_event;
        int trial_start;
        int trial_event;

        run_w1c_trial(overrun, 0, 0, 0, reference_start, reference_event);
        run_w1c_trial(overrun, 0, 0, 0, trial_start, trial_event);

        if (trial_start != reference_start || trial_event != reference_event)
            `uvm_fatal("W1C_CAL", "Error IRQ calibration was not repeatable")

        for (int offset = -1; offset <= 1; offset++) begin
            if (only_offset == 2 || offset == only_offset)
                run_w1c_trial(overrun, reference_start, reference_event, offset, trial_start, trial_event);
        end

    endtask

    // ------------------------------------------------------------
    // run phase

    task run_phase(uvm_phase phase);

        logic [7:0] rx_payloads[4] = '{
            8'b00011011,
            8'b10100101,
            8'b01010101,
            8'b11110000
        };

        phase.raise_objection(this);

        begin_case();

        // wait for reset release
        wait (apb_vif.PRESETn == 1'b1);
        repeat (3) @(negedge apb_vif.PCLK);

        //////////////////////////////////////////////////
        ////////// RESET AND TX-READY INTERRUPT //////////
        //////////////////////////////////////////////////

        if (case_selected("error.tx_ready_irq")) begin

            read_register(8'h14, 32'b0, 1'b0);
            read_register(8'h18, {28'b0, 4'b0010}, 1'b0);
            read_register(8'h10, 32'b0, 1'b0);
            check_irq(1'b0);

            // enable TX-ready interrupt
            write_register(8'h14, {28'b0, 4'b0010}, 1'b0);

            read_register(8'h14, {28'b0, 4'b0010}, 1'b0);
            read_register(8'h18, {28'b0, 4'b0010}, 1'b0);
            check_irq(1'b1);

            // mask the source without changing its pending status
            write_register(8'h14, 32'b0, 1'b0);
            check_irq(1'b0);

            read_register(8'h18, {28'b0, 4'b0010}, 1'b0);

            `uvm_info("ERROR_IRQ", "TX-ready interrupt and masking passed", UVM_LOW)

        end

        //////////////////////////////////////////////////
        /////////////// RX-READY INTERRUPT ///////////////
        //////////////////////////////////////////////////

        if (case_selected("error.rx_ready_irq")) begin

            // select 8E1
            begin
                uart_apb_ctrl_sequence ctrl_request;

                ctrl_request = uart_apb_ctrl_sequence::type_id::create("ctrl_request");
                ctrl_request.ctrl_value = 3'b001;
                ctrl_request.start(uart_env.apb_agent.apb_sequencer);
            end

            // enable only RX-ready interrupt
            write_register(8'h14, {28'b0, 4'b0001}, 1'b0);
            check_irq(1'b0);

            // receive a valid frame
            send_rx_frame(8'b10110100, 1'b0, 1'b0);

            read_register(8'h18, {28'b0, 4'b0011}, 1'b0);
            check_irq(1'b1);

            // reading RXDATA removes the pending RX-ready source
            read_register(8'h08, {24'b0, 8'b10110100}, 1'b0);

            read_register(8'h18, {28'b0, 4'b0010}, 1'b0);
            check_irq(1'b0);

            `uvm_info("ERROR_IRQ", "RX-ready interrupt and FIFO read passed", UVM_LOW)

        end

        //////////////////////////////////////////////////
        ///////////// PARITY ERROR METADATA //////////////
        //////////////////////////////////////////////////

        if (case_selected("error.parity_metadata")) begin

            if (active_case != "") begin
                write_register(8'h00, 32'b001, 1'b0);
                write_register(8'h14, 32'b0001, 1'b0);
            end

            // invert the transmitted parity bit
            send_rx_frame(8'b01011010, 1'b1, 1'b0);

            // parity errors do not have a dedicated IRQ_STATUS bit
            read_register(8'h18, {28'b0, 4'b0011}, 1'b0);
            check_irq(1'b1);

            // no sticky framing or overrun error is expected
            read_register(8'h10, 32'b0, 1'b0);

            // received data remains available with parity_error = 1
            read_register(8'h08, {23'b0, 1'b1, 8'b01011010}, 1'b0);

            read_register(8'h18, {28'b0, 4'b0010}, 1'b0);
            check_irq(1'b0);

            `uvm_info("ERROR_IRQ", "Parity error metadata and RX interrupt passed", UVM_LOW)

        end

        //////////////////////////////////////////////////
        /////// FRAMING ERROR AND STICKY INTERRUPT ///////
        //////////////////////////////////////////////////

        if (active_case == "") begin

            // enable only framing-error interrupt
            write_register(8'h14, {28'b0, 4'b0100}, 1'b0);
            check_irq(1'b0);

            // force the first stop bit low
            send_rx_frame(8'b10100011, 1'b0, 1'b1);

            // the malformed frame must be rejected
            read_register(8'h0C, {30'b0, 2'b01}, 1'b0);
            read_register(8'h08, 32'b0, 1'b1);

            if (uart_env.apb_scoreboard.expected_rx_queue.size() != 0)
                `uvm_fatal("ERROR_RX", "Malformed frame entered the expected RX FIFO")

            // framing error is sticky and generates an interrupt
            read_register(8'h10, {30'b0, 2'b01}, 1'b0);
            read_register(8'h18, {28'b0, 4'b0110}, 1'b0);
            check_irq(1'b1);

            // writing zero must preserve the sticky error
            write_register(8'h10, 32'b0, 1'b0);
            read_register(8'h10, {30'b0, 2'b01}, 1'b0);
            check_irq(1'b1);

            // disabling the interrupt must not clear its pending source
            write_register(8'h14, 32'b0, 1'b0);
            check_irq(1'b0);

            read_register(8'h18, {28'b0, 4'b0110}, 1'b0);

            // re-enable the source
            write_register(8'h14, {28'b0, 4'b0100}, 1'b0);
            check_irq(1'b1);

            // clear framing error using W1C bit 0
            write_register(8'h10, {30'b0, 2'b01}, 1'b0);

            read_register(8'h10, 32'b0, 1'b0);
            read_register(8'h18, {28'b0, 4'b0010}, 1'b0);
            check_irq(1'b0);

            `uvm_info("ERROR_IRQ", "Framing error, masking and W1C clearing passed", UVM_LOW)

        end

        //////////////////////////////////////////////////
        ///// SIMULTANEOUS PARITY AND FRAMING FAULTS /////
        //////////////////////////////////////////////////

        if (active_case == "") begin

            // corrupt the parity bit and first stop bit in the same frame
            send_rx_frame(8'b01100110, 1'b1, 1'b1);

            // a framing error must prevent the frame from entering the RX FIFO
            read_register(8'h0C, 32'b1, 1'b0);
            read_register(8'h10, 32'b1, 1'b0);
            read_register(8'h18, 32'b110, 1'b0);
            check_irq(1'b1);

            if (uart_env.apb_scoreboard.expected_rx_queue.size() != 0)
                `uvm_fatal("ERROR_RX", "Combined-fault frame entered the RX FIFO")

            // clear the sticky framing error
            write_register(8'h10, 32'b1, 1'b0);
            read_register(8'h10, 32'b0, 1'b0);
            read_register(8'h18, 32'b10, 1'b0);
            check_irq(1'b0);

            `uvm_info("ERROR_IRQ", "Combined parity and framing faults passed", UVM_LOW)

        end

        //////////////////////////////////////////////////
        //////////// INVALID SECOND STOP BIT /////////////
        //////////////////////////////////////////////////

        if (active_case == "") begin

            // configure even parity with two stop bits
            write_register(8'h00, 32'b101, 1'b0);

            // keep the first stop bit valid and corrupt only the second
            send_rx_frame(8'b00110110, 1'b0, 1'b0, 1'b1, 3'b101);

            // the malformed frame must not enter the RX FIFO
            read_register(8'h0C, 32'b1, 1'b0);
            read_register(8'h10, 32'b1, 1'b0);
            read_register(8'h18, 32'b110, 1'b0);
            check_irq(1'b1);

            if (uart_env.apb_scoreboard.expected_rx_queue.size() != 0)
                `uvm_fatal("ERROR_RX", "Invalid second stop bit entered the RX FIFO")

            // clear the sticky error and restore the original 8E1 mode
            write_register(8'h10, 32'b1, 1'b0);
            read_register(8'h10, 32'b0, 1'b0);
            read_register(8'h18, 32'b10, 1'b0);
            check_irq(1'b0);

            write_register(8'h00, 32'b001, 1'b0);

            `uvm_info("ERROR_IRQ", "Second stop-bit rejection passed", UVM_LOW)

        end

        if (active_case != "" && case_selected("error.framing_discard")) begin

            prepare_framing_fault(8'b10100011, 1'b0, 1'b0, 1'b0, 1'b0);

            read_register(8'h0C, 32'b1, 1'b0);
            if (uart_env.apb_scoreboard.expected_rx_queue.size() != 0)
                `uvm_fatal("ERROR_RX", "Malformed frame entered the expected RX FIFO")

        end

        if (active_case != "" && case_selected("error.framing_flag")) begin

            prepare_framing_fault(8'b10100011, 1'b0, 1'b0, 1'b1, 1'b0);

            read_register(8'h10, 32'b1, 1'b0);

        end

        if (active_case != "" && case_selected("error.framing_irq")) begin

            prepare_framing_fault(8'b10100011, 1'b0, 1'b0, 1'b1, 1'b1);

            read_register(8'h10, 32'b1, 1'b0);
            check_irq_source(32'b0100, 32'b0100);
            check_irq(1'b1);

        end

        if (active_case != "" && case_selected("error.combined_fault_discard")) begin

            prepare_framing_fault(8'b01100110, 1'b1, 1'b0, 1'b0, 1'b0);

            read_register(8'h0C, 32'b1, 1'b0);
            if (uart_env.apb_scoreboard.expected_rx_queue.size() != 0)
                `uvm_fatal("ERROR_RX", "Malformed frame entered the expected RX FIFO")

        end

        if (active_case != "" && case_selected("error.combined_fault_flag")) begin

            prepare_framing_fault(8'b01100110, 1'b1, 1'b0, 1'b1, 1'b0);

            read_register(8'h10, 32'b1, 1'b0);

        end

        if (active_case != "" && case_selected("error.combined_fault_irq")) begin

            prepare_framing_fault(8'b01100110, 1'b1, 1'b0, 1'b1, 1'b1);

            read_register(8'h10, 32'b1, 1'b0);
            check_irq_source(32'b0100, 32'b0100);
            check_irq(1'b1);

        end

        if (active_case != "" && case_selected("error.second_stop_discard")) begin

            prepare_framing_fault(8'b00110110, 1'b0, 1'b1, 1'b0, 1'b0);

            read_register(8'h0C, 32'b1, 1'b0);
            if (uart_env.apb_scoreboard.expected_rx_queue.size() != 0)
                `uvm_fatal("ERROR_RX", "Malformed frame entered the expected RX FIFO")

        end

        if (active_case != "" && case_selected("error.second_stop_flag")) begin

            prepare_framing_fault(8'b00110110, 1'b0, 1'b1, 1'b1, 1'b0);

            read_register(8'h10, 32'b1, 1'b0);

        end

        if (active_case != "" && case_selected("error.second_stop_irq")) begin

            prepare_framing_fault(8'b00110110, 1'b0, 1'b1, 1'b1, 1'b1);

            read_register(8'h10, 32'b1, 1'b0);
            check_irq_source(32'b0100, 32'b0100);
            check_irq(1'b1);

        end

        if (active_case != "" && case_selected("error.framing_write_zero")) begin

            prepare_framing_fault(8'b10100011, 1'b0, 1'b0, 1'b1, 1'b1);
            read_register(8'h10, 32'b1, 1'b0);
            check_irq_source(32'b0100, 32'b0100);
            check_irq(1'b1);

            write_register(8'h10, 32'b0, 1'b0);
            read_register(8'h10, 32'b1, 1'b0);
            check_irq(1'b1);

        end

        if (active_case != "" && case_selected("error.framing_mask")) begin

            prepare_framing_fault(8'b10100011, 1'b0, 1'b0, 1'b1, 1'b1);
            read_register(8'h10, 32'b1, 1'b0);
            check_irq_source(32'b0100, 32'b0100);
            check_irq(1'b1);

            write_register(8'h14, 32'b0, 1'b0);
            check_irq(1'b0);
            check_irq_source(32'b0100, 32'b0100);
            write_register(8'h14, 32'b0100, 1'b0);
            check_irq(1'b1);

        end

        if (active_case != "" && case_selected("error.framing_w1c")) begin

            prepare_framing_fault(8'b10100011, 1'b0, 1'b0, 1'b1, 1'b1);
            read_register(8'h10, 32'b1, 1'b0);
            check_irq_source(32'b0100, 32'b0100);
            check_irq(1'b1);

            write_register(8'h10, 32'b1, 1'b0);
            read_register(8'h10, 32'b0, 1'b0);
            check_irq_source(32'b0100, 32'b0);
            check_irq(1'b0);

        end

        //////////////////////////////////////////////////
        /////////// COMBINED INTERRUPT ENABLES ///////////
        //////////////////////////////////////////////////
        if (case_selected("error.combined_enables")) begin

            if (active_case != "") begin
                write_register(8'h00, 32'b001, 1'b0);
                write_register(8'h14, 32'b0100, 1'b0);
                read_register(8'h10, 32'b0, 1'b0);
                check_irq(1'b0);
            end

            // trigger another framing error after the previous W1C clear
            send_rx_frame(8'b00110101, 1'b0, 1'b1);

            read_register(8'h10, {30'b0, 2'b01}, 1'b0);
            check_irq(1'b1);

            // enable framing and overrun interrupts together
            write_register(8'h14, {28'b0, 4'b1100}, 1'b0);
            read_register(8'h14, {28'b0, 4'b1100}, 1'b0);
            check_irq(1'b1);

            `uvm_info("ERROR_IRQ", "Combined interrupt enables passed", UVM_LOW)

        end

        //////////////////////////////////////////////////
        /////////// RX FIFO OVERRUN INTERRUPT ////////////
        //////////////////////////////////////////////////

        if (case_selected("error.combined_overrun")) begin

            if (active_case != "") begin
                write_register(8'h00, 32'b001, 1'b0);
                write_register(8'h14, 32'b0100, 1'b0);
                send_rx_frame(8'b00110101, 1'b0, 1'b1);
                read_register(8'h0C, 32'b1, 1'b0);
                read_register(8'h10, 32'b1, 1'b0);
            end

            // mask the pending framing source, enable only RX overrun
            write_register(8'h14, {28'b0, 4'b1000}, 1'b0);
            check_irq(1'b0);

            // fill the four-entry RX FIFO
            for (int i = 0; i < 4; i++) begin
                send_rx_frame(rx_payloads[i], 1'b0, 1'b0);
            end

            // RX-ready and framing error are pending but masked
            read_register(8'h18, {28'b0, 4'b0111}, 1'b0);
            check_irq(1'b0);

            // fifth frame overflows the full RX FIFO
            send_rx_frame(8'b11001100, 1'b0, 1'b0);

            if (uart_env.apb_scoreboard.rx_overflow_count != 1 || uart_env.apb_scoreboard.expected_rx_queue.size() != 4)
                `uvm_fatal("ERROR_RX", "RX FIFO overrun count incorrect")

            // both sticky errors must be set
            read_register(8'h10, {30'b0, 2'b11}, 1'b0);
            read_register(8'h18, {28'b0, 4'b1111}, 1'b0);
            check_irq(1'b1);

            // writing zero must preserve both sticky errors
            write_register(8'h10, 32'b0, 1'b0);
            read_register(8'h10, {30'b0, 2'b11}, 1'b0);
            check_irq(1'b1);

            // clear only overrun and preserve framing error
            write_register(8'h10, {30'b0, 2'b10}, 1'b0);

            read_register(8'h10, {30'b0, 2'b01}, 1'b0);
            read_register(8'h18, {28'b0, 4'b0111}, 1'b0);
            check_irq(1'b0);

            // enable RX-ready while the FIFO still contains four bytes
            write_register(8'h14, {28'b0, 4'b0001}, 1'b0);
            check_irq(1'b1);

            // confirm the original four frames survived the overflow
            for (int i = 0; i < 4; i++) begin
                read_register(8'h08, {24'b0, rx_payloads[i]}, 1'b0);
            end

            read_register(8'h18, {28'b0, 4'b0110}, 1'b0);
            check_irq(1'b0);

            // clear the remaining framing error
            write_register(8'h10, {30'b0, 2'b01}, 1'b0);
            read_register(8'h10, 32'b0, 1'b0);
            read_register(8'h18, {28'b0, 4'b0010}, 1'b0);
            check_irq(1'b0);

            `uvm_info("ERROR_IRQ", "RX overrun, combined errors and FIFO recovery passed", UVM_LOW)

        end

        if (active_case != "" && case_selected("error.overrun_flag"))
            prepare_overrun(rx_payloads, 1'b0);

        if (active_case != "" && case_selected("error.overrun_irq")) begin

            prepare_overrun(rx_payloads, 1'b1);
            read_register(8'h18, 32'b1011, 1'b0);
            check_irq(1'b1);

        end

        if (active_case != "" && case_selected("error.overrun_write_zero")) begin

            prepare_overrun(rx_payloads, 1'b1);
            write_register(8'h10, 32'b0, 1'b0);
            read_register(8'h10, 32'b10, 1'b0);
            check_irq(1'b1);

        end

        if (active_case != "" && case_selected("error.overrun_w1c")) begin

            prepare_overrun(rx_payloads, 1'b1);
            write_register(8'h10, 32'b10, 1'b0);
            read_register(8'h10, 32'b0, 1'b0);
            read_register(8'h18, 32'b0011, 1'b0);
            check_irq(1'b0);

        end

        //////////////////////////////////////////////////
        //////////// W1C BEFORE FRAMING ERROR ////////////
        //////////////////////////////////////////////////

        if (case_selected("error.early_w1c_framing")) begin

            if (active_case != "") begin
                write_register(8'h00, 32'b001, 1'b0);
            end

            begin

                // enable only the framing-error interrupt
                write_register(8'h14, 32'b0100, 1'b0);
                read_register(8'h10, 32'b0, 1'b0);
                check_irq(1'b0);

                fork
                    begin
                        // the first stop bit is invalid, so the frame must be discarded
                        send_rx_frame(8'b11001010, 1'b0, 1'b1);
                    end
                    begin
                        // clear before the malformed frame reaches its stop bit
                        @(negedge serial_vif.serial_in);
                        repeat (2 * BAUD_PHASE_CLKS) @(posedge apb_vif.PCLK);
                        write_register(8'h10, 32'b0001, 1'b0);

                        // the future framing event must not be reported early
                        read_register(8'h10, 32'b0, 1'b0);
                        check_irq(1'b0);
                    end
                join

                // the later framing event must set the sticky flag and IRQ
                if (active_case == "")
                    read_register(8'h0C, 32'b0001, 1'b0);
                read_register(8'h10, 32'b0001, 1'b0);
                if (active_case == "")
                    read_register(8'h18, 32'b0110, 1'b0);
                else
                    check_irq_source(32'b0100, 32'b0100);
                check_irq(1'b1);

                if (uart_env.apb_scoreboard.expected_rx_queue.size() != 0)
                    `uvm_fatal("ERROR_RX", "Malformed frame entered RX FIFO after early W1C")

                // the later software clear must remove the sticky condition
                write_register(8'h10, 32'b0001, 1'b0);
                read_register(8'h10, 32'b0, 1'b0);
                check_irq(1'b0);

                // restore the RX-ready-only mask expected by following tests
                if (active_case == "") begin
                    write_register(8'h14, 32'b0001, 1'b0);
                    check_irq(1'b0);
                end

                `uvm_info("ERROR_IRQ", "Early W1C and later framing event passed", UVM_LOW)

            end

        end

        //////////////////////////////////////////////////
        ///////////// W1C BEFORE RX OVERRUN //////////////
        //////////////////////////////////////////////////

        if (case_selected("error.early_w1c_overrun")) begin

            if (active_case != "") begin
                write_register(8'h00, 32'b001, 1'b0);
            end

            begin

                logic [7:0] w1c_rx_payloads[4] = '{
                    8'b00101101,
                    8'b11010010,
                    8'b01010110,
                    8'b10101001
                };

                int unsigned initial_overflow_count;

                if (active_case == "")
                    initial_overflow_count = 1;
                else
                    initial_overflow_count = 0;

                // start with no sticky errors and only the overrun IRQ enabled
                write_register(8'h14, 32'b1000, 1'b0);
                read_register(8'h10, 32'b0, 1'b0);
                check_irq(1'b0);

                // fill the four-entry RX FIFO without reading any data
                for (int i = 0; i < 4; i++) begin
                    send_rx_frame(w1c_rx_payloads[i], 1'b0, 1'b0);
                end

                read_register(8'h0C, 32'b11, 1'b0);
                read_register(8'h18, 32'b0011, 1'b0);
                check_irq(1'b0);

                if (uart_env.apb_scoreboard.expected_rx_queue.size() != 4 || uart_env.apb_scoreboard.rx_overflow_count != initial_overflow_count)
                    `uvm_fatal("ERROR_RX", "RX FIFO pre-overrun state incorrect")

                fork
                    begin
                        // a fifth valid frame must overrun the full RX FIFO
                        send_rx_frame(8'b11100110, 1'b0, 1'b0);
                    end
                    begin
                        // clear well before the fifth frame reaches its stop bit
                        @(negedge serial_vif.serial_in);
                        repeat (2 * BAUD_PHASE_CLKS) @(posedge apb_vif.PCLK);
                        write_register(8'h10, 32'b0010, 1'b0);

                        // the future overrun event must not be reported early
                        read_register(8'h10, 32'b0, 1'b0);
                        check_irq(1'b0);
                    end
                join

                // the later overflow must set sticky overrun and assert IRQ
                read_register(8'h0C, 32'b11, 1'b0);
                read_register(8'h10, 32'b0010, 1'b0);
                read_register(8'h18, 32'b1011, 1'b0);
                check_irq(1'b1);

                if (uart_env.apb_scoreboard.rx_overflow_count != initial_overflow_count + 1 || uart_env.apb_scoreboard.expected_rx_queue.size() != 4)
                    `uvm_fatal("ERROR_RX", "RX overrun after early W1C incorrect")

                // the original four bytes must survive in FIFO order
                for (int i = 0; i < 4; i++) begin
                    read_register(8'h08, {24'b0, w1c_rx_payloads[i]}, 1'b0);
                end

                // emptying the FIFO must not clear sticky overrun
                read_register(8'h0C, 32'b1, 1'b0);
                read_register(8'h10, 32'b0010, 1'b0);
                read_register(8'h18, 32'b1010, 1'b0);
                check_irq(1'b1);

                // clear the new overrun and restore RX-ready-only IRQ enable
                write_register(8'h10, 32'b0010, 1'b0);
                read_register(8'h10, 32'b0, 1'b0);
                check_irq(1'b0);
                write_register(8'h14, 32'b0001, 1'b0);
                check_irq(1'b0);

                `uvm_info("ERROR_IRQ", "Early W1C and later RX overrun passed", UVM_LOW)
            end

        end

        //////////////////////////////////////////////////
        ////////////// INVALID APB ACCESSES //////////////
        //////////////////////////////////////////////////

        if (active_case == "") begin

            // TXDATA is write only
            read_register(8'h04, 32'b0, 1'b1);

            // RXDATA, STATUS and IRQ_STATUS are read only
            write_register(8'h08, 32'b0, 1'b1);
            write_register(8'h0C, 32'b0, 1'b1);
            write_register(8'h18, 32'b0, 1'b1);

            // undefined register addresses must fail
            read_register(8'hFF, 32'b0, 1'b1);

            // reject unaligned register accesses
            read_register(8'h01, 32'b0, 1'b1);
            write_register(8'h01, 32'b111, 1'b1);

            read_register(8'h05, 32'b0, 1'b1);
            write_register(8'h05, 32'b111, 1'b1);

            read_register(8'h09, 32'b0, 1'b1);
            write_register(8'h09, 32'b111, 1'b1);

            read_register(8'h15, 32'b0, 1'b1);
            write_register(8'h15, 32'b1111, 1'b1);

            read_register(8'h19, 32'b0, 1'b1);
            write_register(8'h19, 32'b1111, 1'b1);

            // rejected writes must not change valid registers
            read_register(8'h00, 32'b001, 1'b0);
            read_register(8'h14, 32'b0001, 1'b0);
            read_register(8'h0C, 32'b001, 1'b0);
            check_irq(1'b0);

            `uvm_info("ERROR_APB", "Invalid and unaligned APB accesses passed", UVM_LOW)

        end

        if (active_case != "" && case_selected("error.invalid_read_04"))
            check_invalid_access(8'h04, 1'b0, 32'b0);

        if (active_case != "" && case_selected("error.invalid_write_08"))
            check_invalid_access(8'h08, 1'b1, 32'b0);

        if (active_case != "" && case_selected("error.invalid_write_0c"))
            check_invalid_access(8'h0C, 1'b1, 32'b0);

        if (active_case != "" && case_selected("error.invalid_write_18"))
            check_invalid_access(8'h18, 1'b1, 32'b0);

        if (active_case != "" && case_selected("error.invalid_read_ff"))
            check_invalid_access(8'hFF, 1'b0, 32'b0);

        if (active_case != "" && case_selected("error.invalid_read_01"))
            check_invalid_access(8'h01, 1'b0, 32'b0);

        if (active_case != "" && case_selected("error.invalid_write_01"))
            check_invalid_access(8'h01, 1'b1, 32'b111);

        if (active_case != "" && case_selected("error.invalid_read_05"))
            check_invalid_access(8'h05, 1'b0, 32'b0);

        if (active_case != "" && case_selected("error.invalid_write_05"))
            check_invalid_access(8'h05, 1'b1, 32'b111);

        if (active_case != "" && case_selected("error.invalid_read_09"))
            check_invalid_access(8'h09, 1'b0, 32'b0);

        if (active_case != "" && case_selected("error.invalid_write_09"))
            check_invalid_access(8'h09, 1'b1, 32'b111);

        if (active_case != "" && case_selected("error.invalid_read_15"))
            check_invalid_access(8'h15, 1'b0, 32'b0);

        if (active_case != "" && case_selected("error.invalid_write_15"))
            check_invalid_access(8'h15, 1'b1, 32'b1111);

        if (active_case != "" && case_selected("error.invalid_read_19"))
            check_invalid_access(8'h19, 1'b0, 32'b0);

        if (active_case != "" && case_selected("error.invalid_write_19"))
            check_invalid_access(8'h19, 1'b1, 32'b1111);

        //////////////////////////////////////////////////
        /////////////// RESERVED CTRL BITS ///////////////
        //////////////////////////////////////////////////

        if (case_selected("error.reserved_ctrl")) begin

            if (active_case != "") begin
                write_register(8'h00, 32'b001, 1'b0);
                write_register(8'h14, 32'b0001, 1'b0);
            end

            // set every reserved bit while preserving the 8E1 configuration
            write_register(8'h00, 32'b11111111111111111111111111111001, 1'b0);

            // only the three implemented bits should be readable
            read_register(8'h00, 32'b001, 1'b0);

            // verify that the effective RX configuration remains 8E1
            send_rx_frame(8'b11010010, 1'b0, 1'b0);
            read_register(8'h08, {24'b0, 8'b11010010}, 1'b0);
            read_register(8'h0C, 32'b001, 1'b0);
            check_irq(1'b0);

            `uvm_info("ERROR_APB", "Reserved CTRL bits passed", UVM_LOW)

        end

        //////////////////////////////////////////////////
        //////////// RESERVED IRQ_ENABLE BITS ////////////
        //////////////////////////////////////////////////

        if (case_selected("error.reserved_irq_enable")) begin

            // reserved bits alone must not enable any interrupt
            write_register(8'h14, 32'b11111111111111111111111111110000, 1'b0);

            read_register(8'h14, 32'b0, 1'b0);
            check_irq(1'b0);

            // enable only TX-ready using bit 1
            write_register(8'h14, 32'b11111111111111111111111111110010, 1'b0);

            read_register(8'h14, 32'b0010, 1'b0);
            read_register(8'h18, 32'b0010, 1'b0);
            check_irq(1'b1);

            // mask all interrupts again
            write_register(8'h14, 32'b0, 1'b0);
            read_register(8'h14, 32'b0, 1'b0);
            check_irq(1'b0);

            `uvm_info("ERROR_APB", "Reserved IRQ_ENABLE bits passed", UVM_LOW)

        end

        if (active_case == "") begin

            // ------------------------------------------------------------
            // check the counts before the boundary trials

            if (uart_env.apb_scoreboard.ctrl_write_count != 4 ||
                uart_env.apb_scoreboard.ctrl_read_count != 3 ||
                uart_env.apb_scoreboard.rx_checked_count != 11 ||
                uart_env.apb_scoreboard.rx_overflow_count != 2 ||
                uart_env.apb_scoreboard.rx_empty_read_count != 1 ||
                uart_env.apb_scoreboard.tx_checked_count != 0 ||
                uart_env.apb_scoreboard.expected_rx_queue.size() != 0 ||
                uart_env.apb_scoreboard.expected_tx_queue.size() != 0)
                `uvm_fatal("ERROR_IRQ", "Final scoreboard counts incorrect")

            // all sticky errors must be cleared
            read_register(8'h10, 32'b0, 1'b0);
            check_irq(1'b0);

        end

        //////////////////////////////////////////////////
        ////////////// W1C FRAMING BOUNDARY //////////////
        //////////////////////////////////////////////////

        if (active_case == "")
            check_calibrated_w1c(1'b0);
        else begin
            for (int offset = -1; offset <= 1; offset++) begin
                if (case_selected($sformatf("error.w1c_framing.%0d", offset)))
                    check_calibrated_w1c(1'b0, offset);
            end
        end

        //////////////////////////////////////////////////
        ////////////// W1C OVERRUN BOUNDARY //////////////
        //////////////////////////////////////////////////

        if (active_case == "")
            check_calibrated_w1c(1'b1);
        else begin
            for (int offset = -1; offset <= 1; offset++) begin
                if (case_selected($sformatf("error.w1c_overrun.%0d", offset)))
                    check_calibrated_w1c(1'b1, offset);
            end
        end

        if (active_case == "")
            `uvm_info("ERROR_IRQ", "UART error and interrupt regression passed", UVM_LOW)

        finish_case();

        phase.drop_objection(this);

    endtask

endclass
