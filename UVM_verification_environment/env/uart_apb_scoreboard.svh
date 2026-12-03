
class uart_apb_scoreboard extends uvm_scoreboard;

    `uvm_component_utils(uart_apb_scoreboard)

    // APB interface used to check reset
    virtual uart_apb_if apb_vif;

    // observed APB and serial transactions
    uvm_analysis_imp #(uart_apb_transaction, uart_apb_scoreboard) observed_imp;
    uvm_analysis_imp_uart_tx #(uart_serial_transaction, uart_apb_scoreboard) serial_imp;
    uvm_analysis_imp_uart_rx #(uart_serial_transaction, uart_apb_scoreboard) rx_serial_imp;

    // expected CTRL register value
    logic [2:0] expected_ctrl;

    // observed CTRL access counts
    int unsigned ctrl_write_count;
    int unsigned ctrl_read_count;

    // expected transmitted UART frames
    typedef struct packed {
        logic [7:0] data;
        logic parity_enable;
        logic parity_odd;
        logic two_stop_bits;
    } tx_expected_t;

    tx_expected_t expected_tx_queue[$];

    // successfully checked TX frames
    int unsigned tx_checked_count;

    // expected received UART data
    typedef struct packed {
        logic [7:0] data;
        logic parity_error;
    } rx_expected_t;

    rx_expected_t expected_rx_queue[$];

    // hold one decoded frame until the FIFO boundary is checked
    bit rx_boundary_active;
    bit rx_boundary_pending;
    rx_expected_t rx_boundary_frame;
    int unsigned rx_boundary_read_count;

    // successfully checked RX frames
    int unsigned rx_checked_count;

    // FIFO error and overflow counts
    int unsigned tx_rejected_count;
    int unsigned rx_empty_read_count;
    int unsigned rx_overflow_count;

    // ------------------------------------------------------------
    // constructor

    function new(string name = "uart_apb_scoreboard", uvm_component parent = null);

        super.new(name, parent);

        observed_imp = new("observed_imp", this);
        serial_imp = new("serial_imp", this);
        rx_serial_imp = new("rx_serial_imp", this);

        expected_ctrl = '0;
        ctrl_write_count = 0;
        ctrl_read_count = 0;
        tx_checked_count = 0;
        rx_checked_count = 0;
        tx_rejected_count = 0;
        rx_empty_read_count = 0;
        rx_overflow_count = 0;
        rx_boundary_active = 0;
        rx_boundary_pending = 0;
        rx_boundary_frame = '0;
        rx_boundary_read_count = 0;

    endfunction

    // ------------------------------------------------------------
    // build phase

    function void build_phase(uvm_phase phase);

        super.build_phase(phase);

        if (!uvm_config_db#(virtual uart_apb_if)::get(this, "", "apb_vif", apb_vif) || apb_vif == null)
            `uvm_fatal("NO_APB_VIF", "Scoreboard has no valid APB interface")

    endfunction

    // ------------------------------------------------------------
    // reset handling

    task run_phase(uvm_phase phase);

        forever begin

            @(negedge apb_vif.PRESETn);

            // reset expected register values
            expected_ctrl = '0;

            // discard pending UART frames
            expected_tx_queue.delete();
            expected_rx_queue.delete();
            rx_boundary_active = 0;
            rx_boundary_pending = 0;
            rx_boundary_frame = '0;
            rx_boundary_read_count = 0;

            // reset transaction counters
            ctrl_write_count = 0;
            ctrl_read_count = 0;
            tx_checked_count = 0;
            rx_checked_count = 0;

            // reset FIFO error counters
            tx_rejected_count = 0;
            rx_empty_read_count = 0;
            rx_overflow_count = 0;

            `uvm_info("APB_SCOREBOARD", "Reset cleared expected UART state", UVM_LOW)

        end

    endtask

    // ------------------------------------------------------------
    // observed APB transaction

    function void write(uart_apb_transaction transaction);

        logic [31:0] expected_read_data;
        tx_expected_t expected_frame;
        rx_expected_t expected_rx;

        // compare each RXDATA read with the expected RX FIFO
        if (transaction.address == 8'h08 && !transaction.is_write) begin

            // an empty RX FIFO must reject the read
            if (expected_rx_queue.size() == 0) begin

                if (transaction.slave_error !== 1'b1)
                    `uvm_fatal("RX_SCOREBOARD", "Empty RXDATA read did not return an APB error")

                rx_empty_read_count++;

                `uvm_info("RX_SCOREBOARD", "Empty RXDATA read rejected", UVM_LOW)

                return;

            end

            if (transaction.slave_error !== 1'b0)
                `uvm_fatal("RX_SCOREBOARD", "RXDATA read returned an unexpected APB error")

            expected_rx = expected_rx_queue.pop_front();
            expected_read_data = {23'b0, expected_rx.parity_error, expected_rx.data};

            if (transaction.read_data !== expected_read_data)
                `uvm_fatal("RX_SCOREBOARD", $sformatf("RXDATA mismatch: expected=%032b actual=%032b", expected_read_data, transaction.read_data))

            rx_checked_count++;

            `uvm_info("RX_SCOREBOARD", $sformatf("RXDATA verified: data=%08b parity_error=%b", expected_rx.data, expected_rx.parity_error), UVM_LOW)

            return;

        end

        // record each accepted TXDATA write
        if (transaction.address == 8'h04 && transaction.is_write) begin
            if (transaction.slave_error === 1'b0) begin

                expected_frame.data = transaction.write_data[7:0];
                expected_frame.parity_enable = expected_ctrl[0];
                expected_frame.parity_odd = expected_ctrl[1];
                expected_frame.two_stop_bits = expected_ctrl[2];

                expected_tx_queue.push_back(expected_frame);

                `uvm_info("TX_SCOREBOARD", $sformatf("Expected TX frame queued: data=%08b", expected_frame.data), UVM_LOW)
            end
            else if (transaction.slave_error === 1'b1) begin

                // rejected writes must not enter the expected TX FIFO
                tx_rejected_count++;

                `uvm_info("TX_SCOREBOARD", "Full TX FIFO write rejected", UVM_LOW)

            end
            else begin
                `uvm_fatal("TX_SCOREBOARD", "Unknown TXDATA write response")
            end

            return;
        end

        // handle CTRL register accesses
        if (transaction.address != 8'h00)
            return;

        // CTRL accesses must succeed
        if (transaction.slave_error !== 1'b0) begin
            `uvm_error("APB_SCOREBOARD", "CTRL access returned an APB error")
            return;
        end

        if (transaction.is_write) begin

            // update the expected CTRL register value
            expected_ctrl = transaction.write_data[2:0];
            ctrl_write_count++;

            `uvm_info("APB_SCOREBOARD", "CTRL write observed", UVM_LOW)

        end
        else begin

            // compare the readback with the expected value
            ctrl_read_count++;
            expected_read_data = {29'b0, expected_ctrl};

            if (transaction.read_data !== expected_read_data)
                `uvm_error("APB_SCOREBOARD", $sformatf("CTRL mismatch: expected=%032b actual=%032b", expected_read_data, transaction.read_data))
            else
                `uvm_info("APB_SCOREBOARD", "CTRL readback matched expected value", UVM_LOW)

        end

    endfunction

    // ------------------------------------------------------------
    // compare observed UART TX frames

    function void write_uart_tx(uart_serial_transaction transaction);

        tx_expected_t expected_frame;

        if (expected_tx_queue.size() == 0)
            `uvm_fatal("TX_SCOREBOARD", "Unexpected TX frame with no expected data")

        expected_frame = expected_tx_queue.pop_front();

        // compare transmitted data
        if (transaction.data !== expected_frame.data)
            `uvm_fatal("TX_SCOREBOARD", $sformatf("TX data mismatch: expected=%08b actual=%08b", expected_frame.data, transaction.data))

        // compare frame configuration
        if (transaction.parity_enable !== expected_frame.parity_enable || transaction.parity_odd !== expected_frame.parity_odd || transaction.two_stop_bits !== expected_frame.two_stop_bits)
            `uvm_fatal("TX_SCOREBOARD", "TX frame configuration mismatch")

        // check parity and stop-bit correctness
        if (transaction.parity_error !== 1'b0 || transaction.framing_error !== 1'b0)
            `uvm_fatal("TX_SCOREBOARD", $sformatf("TX frame error: parity=%b framing=%b", transaction.parity_error, transaction.framing_error))

        tx_checked_count++;

        `uvm_info("TX_SCOREBOARD", $sformatf("TX frame verified: data=%08b", transaction.data), UVM_LOW)

    endfunction

    // ------------------------------------------------------------
    // RX FIFO boundary checking

    function void begin_rx_boundary();

        if (rx_boundary_active || rx_boundary_pending || expected_rx_queue.size() != 4) begin
            `uvm_fatal("RX_BOUNDARY", "Boundary trial requires a full FIFO and no pending frame")
            return;
        end

        rx_boundary_active = 1;
        rx_boundary_read_count = rx_checked_count;

    endfunction

    function void finish_rx_boundary(input bit read_before_or_at_arrival);

        // the oldest entry must already have been checked and removed
        if (!rx_boundary_active || !rx_boundary_pending || rx_checked_count != rx_boundary_read_count + 1 || expected_rx_queue.size() != 3) begin
            `uvm_fatal("RX_BOUNDARY", "Boundary trial requires one observed frame and one verified FIFO read")
            return;
        end

        // a simultaneous read creates space for the incoming frame
        // a later read cannot recover a frame that arrived while the FIFO was full
        if (read_before_or_at_arrival)
            expected_rx_queue.push_back(rx_boundary_frame);
        else
            rx_overflow_count++;

        rx_boundary_active = 0;
        rx_boundary_pending = 0;
        rx_boundary_frame = '0;
        rx_boundary_read_count = 0;

        `uvm_info("RX_BOUNDARY", "Resolved deferred RX frame using the calibrated read order", UVM_LOW)

    endfunction

    // ------------------------------------------------------------
    // receive independently decoded UART RX frames

    function void write_uart_rx(uart_serial_transaction transaction);

        rx_expected_t expected_frame;

        // the monitor may decode the frame at a different time than the DUT accepts it
        if (rx_boundary_active) begin
            if (rx_boundary_pending || transaction.framing_error !== 1'b0) begin
                `uvm_fatal("RX_BOUNDARY", "Unexpected RX observation during boundary trial")
                return;
            end
            rx_boundary_frame.data = transaction.data;
            rx_boundary_frame.parity_error = transaction.parity_error;
            rx_boundary_pending = 1;
            return;
        end

        // malformed stop bits cause the DUT to discard the frame
        if (transaction.framing_error !== 1'b0) begin
            `uvm_info("RX_SCOREBOARD", "Frame with invalid stop bits excluded from RX FIFO", UVM_LOW)
            return;
        end

        // the RX FIFO contains four entries
        if (expected_rx_queue.size() >= 4) begin
            rx_overflow_count++;
            `uvm_info("RX_SCOREBOARD", "Received frame exceeded RX FIFO capacity", UVM_LOW)
            return;
        end

        // store the received byte and parity metadata
        expected_frame.data = transaction.data;
        expected_frame.parity_error = transaction.parity_error;

        expected_rx_queue.push_back(expected_frame);

        `uvm_info("RX_SCOREBOARD", $sformatf("Expected RX frame queued: data=%08b parity_error=%b", expected_frame.data, expected_frame.parity_error), UVM_LOW)

    endfunction

endclass
