
class uart_serial_transaction extends uvm_sequence_item;

    `uvm_object_utils(uart_serial_transaction)

    // UART frame data
    logic [7:0] data;

    // UART frame configuration
    logic parity_enable;
    logic parity_odd;
    logic two_stop_bits;

    // observed frame errors
    logic parity_error;
    logic framing_error;

    // errors to add to the input frame
    logic inject_parity_error;
    logic inject_framing_error;
    logic inject_second_stop_error;

    // requested false-start pulse duration
    int unsigned false_start_clocks = 0;

    // frame timing and optional glitch
    int unsigned bit_clocks = 0;
    int unsigned start_offset_clocks = 0;
    int signed glitch_symbol = -1;
    int unsigned glitch_start_clocks = 0;
    int unsigned glitch_length_clocks = 0;

    // constructor
    function new(string name = "uart_serial_transaction");
        super.new(name);
    endfunction

endclass
