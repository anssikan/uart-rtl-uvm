
class uart_apb_tx_sequence extends uvm_sequence #(uart_apb_transaction);

    `uvm_object_utils(uart_apb_tx_sequence)

    // byte to send
    logic [7:0] tx_data = 8'b10110101;

    // ------------------------------------------------------------
    // constructor

    function new(string name = "uart_apb_tx_sequence");
        super.new(name);
    endfunction

    // ------------------------------------------------------------
    // sequence execution

    task body();

        uart_apb_transaction transaction;

        // write one byte to TXDATA
        transaction = uart_apb_transaction::type_id::create("transaction");

        start_item(transaction);

        transaction.address = 8'h04;
        transaction.is_write = 1'b1;
        transaction.write_data = {24'b0, tx_data};

        finish_item(transaction);

        // check that the TXDATA write was accepted
        if (transaction.slave_error !== 1'b0)
            `uvm_fatal("APB_TX", "TXDATA write returned an APB error")

        `uvm_info("APB_TX", "TXDATA write accepted", UVM_LOW)

    endtask

endclass
