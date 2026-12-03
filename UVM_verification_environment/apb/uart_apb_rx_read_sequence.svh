
class uart_apb_rx_read_sequence extends uvm_sequence #(uart_apb_transaction);

    `uvm_object_utils(uart_apb_rx_read_sequence)

    // expected RX data and parity error bit
    logic [7:0] expected_data = 8'b10100101;
    logic expected_parity_error = 1'b0;

    // ------------------------------------------------------------
    // constructor

    function new(string name = "uart_apb_rx_read_sequence");
        super.new(name);
    endfunction

    // ------------------------------------------------------------
    // sequence execution

    task body();

        uart_apb_transaction status_before;
        uart_apb_transaction rx_data;
        uart_apb_transaction status_after;

        // read STATUS before removing the received byte
        status_before = uart_apb_transaction::type_id::create("status_before");

        start_item(status_before);

        status_before.address = 8'h0C;
        status_before.is_write = 1'b0;
        status_before.write_data = '0;

        finish_item(status_before);

        // TX ready and RX data available
        if (status_before.slave_error !== 1'b0)
            `uvm_fatal("APB_RX", "Initial STATUS read returned an APB error")

        if (status_before.read_data !== 32'b00000000_00000000_00000000_00000011)
            `uvm_fatal("APB_RX", $sformatf("Initial STATUS incorrect: %032b", status_before.read_data))

        `uvm_info("APB_RX", "RX data available in STATUS", UVM_LOW)

        // ------------------------------------------------------------
        // read RXDATA

        rx_data = uart_apb_transaction::type_id::create("rx_data");

        start_item(rx_data);

        rx_data.address = 8'h08;
        rx_data.is_write = 1'b0;
        rx_data.write_data = '0;

        finish_item(rx_data);

        if (rx_data.slave_error !== 1'b0)
            `uvm_fatal("APB_RX", "RXDATA read returned an APB error")

        // expected payload and parity error bit
        if (rx_data.read_data !== {23'b0, expected_parity_error, expected_data})
            `uvm_fatal("APB_RX", $sformatf("RXDATA incorrect: expected=%08b parity=%b actual=%032b", expected_data, expected_parity_error, rx_data.read_data))

        `uvm_info("APB_RX", "RXDATA and parity metadata matched", UVM_LOW)

        // ------------------------------------------------------------
        // read STATUS after removing the received byte

        status_after = uart_apb_transaction::type_id::create("status_after");

        start_item(status_after);

        status_after.address = 8'h0C;
        status_after.is_write = 1'b0;
        status_after.write_data = '0;

        finish_item(status_after);

        // TX ready, RX FIFO empty
        if (status_after.slave_error !== 1'b0)
            `uvm_fatal("APB_RX", "Final STATUS read returned an APB error")

        if (status_after.read_data !== 32'b00000000_00000000_00000000_00000001)
            `uvm_fatal("APB_RX", $sformatf("Final STATUS incorrect: %032b", status_after.read_data))

        `uvm_info("APB_RX", "RX FIFO empty after RXDATA read", UVM_LOW)

    endtask

endclass
