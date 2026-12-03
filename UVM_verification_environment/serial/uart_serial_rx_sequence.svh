
class uart_serial_rx_sequence extends uvm_sequence #(uart_serial_transaction);

    `uvm_object_utils(uart_serial_rx_sequence)

    // requested UART frame
    logic [7:0] frame_data = 8'b10100101;
    logic [2:0] frame_config = 3'b101;

    // requested frame faults
    logic parity_fault = 1'b0;
    logic framing_fault = 1'b0;
    logic second_stop_fault = 1'b0;
    int unsigned false_start_clocks = 0;

    // frame timing and optional glitch
    int unsigned frame_bit_clocks = 0;
    int unsigned frame_start_offset = 0;
    int signed frame_glitch_symbol = -1;
    int unsigned frame_glitch_start = 0;
    int unsigned frame_glitch_length = 0;

    // ------------------------------------------------------------
    // constructor

    function new(string name = "uart_serial_rx_sequence");
        super.new(name);
    endfunction

    // ------------------------------------------------------------
    // sequence execution

    task body();

        uart_serial_transaction transaction;

        // create the UART frame
        transaction = uart_serial_transaction::type_id::create("transaction");

        start_item(transaction);

        // configure the requested UART frame
        transaction.data = frame_data;
        transaction.parity_enable = frame_config[0];
        transaction.parity_odd = frame_config[1];
        transaction.two_stop_bits = frame_config[2];

        // set the requested frame errors
        transaction.inject_parity_error = parity_fault;
        transaction.inject_framing_error = framing_fault;
        transaction.inject_second_stop_error = second_stop_fault;
        transaction.false_start_clocks = false_start_clocks;

        // configure the requested serial timing and noise
        transaction.bit_clocks = frame_bit_clocks;
        transaction.start_offset_clocks = frame_start_offset;
        transaction.glitch_symbol = frame_glitch_symbol;
        transaction.glitch_start_clocks = frame_glitch_start;
        transaction.glitch_length_clocks = frame_glitch_length;

        // send the frame through the RX driver
        finish_item(transaction);

        `uvm_info("SERIAL_RX", "UART RX sequence completed", UVM_LOW)

    endtask

endclass
