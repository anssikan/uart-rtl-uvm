
class uart_apb_ctrl_sequence extends uvm_sequence #(uart_apb_transaction);

    `uvm_object_utils(uart_apb_ctrl_sequence)

    // CTRL value to write
    logic [2:0] ctrl_value = 3'b101;

    // ------------------------------------------------------------
    // constructor

    function new(string name = "uart_apb_ctrl_sequence");
        super.new(name);
    endfunction

    // ------------------------------------------------------------
    // sequence execution

    task body();

        uart_apb_transaction write_transaction;
        uart_apb_transaction read_transaction;

        // write CTRL register
        write_transaction = uart_apb_transaction::type_id::create("write_transaction");

        start_item(write_transaction);

        write_transaction.address = 8'h00;
        write_transaction.is_write = 1'b1;
        write_transaction.write_data = {29'b0, ctrl_value};

        finish_item(write_transaction);

        if (write_transaction.slave_error !== 1'b0)
            `uvm_fatal("APB_CTRL", "CTRL write returned an APB error")

        // read CTRL register
        read_transaction = uart_apb_transaction::type_id::create("read_transaction");

        start_item(read_transaction);

        read_transaction.address = 8'h00;
        read_transaction.is_write = 1'b0;
        read_transaction.write_data = '0;

        finish_item(read_transaction);

        if (read_transaction.slave_error !== 1'b0)
            `uvm_fatal("APB_CTRL", "CTRL read returned an APB error")

        // check that CTRL still holds the written value
        if (read_transaction.read_data !== {29'b0, ctrl_value})
            `uvm_fatal("APB_CTRL", $sformatf("CTRL readback incorrect: %032b", read_transaction.read_data))

        `uvm_info("APB_CTRL", "CTRL write and readback passed", UVM_LOW)

    endtask

endclass
