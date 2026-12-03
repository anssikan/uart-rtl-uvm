
class uart_apb_access_sequence extends uvm_sequence #(uart_apb_transaction);

    `uvm_object_utils(uart_apb_access_sequence)

    // APB request
    logic [7:0] address;
    logic is_write;
    logic [31:0] write_data;

    // APB response
    logic [31:0] read_data;
    logic slave_error;

    // ------------------------------------------------------------
    // constructor

    function new(string name = "uart_apb_access_sequence");
        super.new(name);
    endfunction

    // ------------------------------------------------------------
    // sequence execution

    task body();

        uart_apb_transaction transaction;

        transaction = uart_apb_transaction::type_id::create("transaction");

        // send one APB access and wait for its response
        start_item(transaction);

        transaction.address = address;
        transaction.is_write = is_write;
        transaction.write_data = write_data;

        finish_item(transaction);

        // save the response from the driver
        read_data = transaction.read_data;
        slave_error = transaction.slave_error;

    endtask

endclass
