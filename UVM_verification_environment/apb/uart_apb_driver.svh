
class uart_apb_driver extends uvm_driver #(uart_apb_transaction);

    `uvm_component_utils(uart_apb_driver)

    // APB interface handle
    virtual uart_apb_if apb_vif;

    // ------------------------------------------------------------
    // constructor

    function new(string name = "uart_apb_driver", uvm_component parent = null);
        super.new(name, parent);
    endfunction

    // ------------------------------------------------------------
    // build phase

    function void build_phase(uvm_phase phase);

        super.build_phase(phase);

        if (!uvm_config_db#(virtual uart_apb_if)::get(this, "", "apb_vif", apb_vif))
            `uvm_fatal("NO_APB_VIF", "APB driver has no virtual interface")

    endfunction

    // ------------------------------------------------------------
    // run phase

    task run_phase(uvm_phase phase);

        uart_apb_transaction transaction;

        // initialize the APB bus
        apb_vif.PADDR = '0;
        apb_vif.PSEL = 1'b0;
        apb_vif.PENABLE = 1'b0;
        apb_vif.PWRITE = 1'b0;
        apb_vif.PWDATA = '0;

        // wait for reset release
        wait (apb_vif.PRESETn == 1'b1);

        forever begin

            // request the next transaction
            seq_item_port.get_next_item(transaction);

            // execute the APB transfer
            drive_transfer(transaction);

            // notify the sequencer that the transfer is complete
            seq_item_port.item_done();

        end

    endtask

    // ------------------------------------------------------------
    // APB transfer

    task drive_transfer(uart_apb_transaction transaction);

        // setup phase
        @(negedge apb_vif.PCLK);

        apb_vif.PADDR = transaction.address;
        apb_vif.PWRITE = transaction.is_write;
        apb_vif.PWDATA = transaction.write_data;
        apb_vif.PSEL = 1'b1;
        apb_vif.PENABLE = 1'b0;

        // access phase
        @(negedge apb_vif.PCLK);
        apb_vif.PENABLE = 1'b1;

        // sample the response at the completing edge, before DUT updates
        @(apb_vif.sample_cb);

        if (apb_vif.sample_cb.PRESETn !== 1'b1 || apb_vif.sample_cb.PREADY !== 1'b1)
            `uvm_fatal("APB_DRIVER", "APB transfer did not complete")

        if (!transaction.is_write)
            transaction.read_data = apb_vif.sample_cb.PRDATA;

        transaction.slave_error = apb_vif.sample_cb.PSLVERR;

        // return to idle
        @(negedge apb_vif.PCLK);

        apb_vif.PSEL = 1'b0;
        apb_vif.PENABLE = 1'b0;
        apb_vif.PWRITE = 1'b0;
        apb_vif.PADDR = '0;
        apb_vif.PWDATA = '0;

    endtask

endclass
