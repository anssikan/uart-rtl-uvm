
class uart_apb_transaction extends uvm_sequence_item;

    `uvm_object_utils(uart_apb_transaction)

    // APB request
    logic [7:0] address;
    logic is_write;
    logic [31:0] write_data;

    // APB response
    logic [31:0] read_data;
    logic slave_error;

    // constructor
    function new(string name = "uart_apb_transaction");
        super.new(name);
    endfunction

endclass
