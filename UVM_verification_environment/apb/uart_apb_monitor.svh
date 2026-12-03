
class uart_apb_monitor extends uvm_monitor;

    `uvm_component_utils(uart_apb_monitor)

    // APB interface
    virtual uart_apb_if apb_vif;

    // observed transaction output
    uvm_analysis_port #(uart_apb_transaction) observed_ap;

    // ------------------------------------------------------------
    // constructor

    function new(string name = "uart_apb_monitor", uvm_component parent = null);
        super.new(name, parent);
    endfunction

    // ------------------------------------------------------------
    // build phase

    function void build_phase(uvm_phase phase);

        super.build_phase(phase);

        if (!uvm_config_db#(virtual uart_apb_if)::get(this, "", "apb_vif", apb_vif))
            `uvm_fatal("NO_APB_VIF", "APB monitor has no virtual interface")

        observed_ap = new("observed_ap", this);

    endfunction

    // ------------------------------------------------------------
    // run phase

    task run_phase(uvm_phase phase);

        uart_apb_transaction transaction;

        forever begin

            // observe the bus values immediately before the rising edge
            @(apb_vif.sample_cb);

            // detect a completed access outside reset
            if (apb_vif.sample_cb.PRESETn !== 1'b1 || apb_vif.sample_cb.PSEL !== 1'b1 ||
                apb_vif.sample_cb.PENABLE !== 1'b1 || apb_vif.sample_cb.PREADY !== 1'b1)
                continue;

            // copy the sampled bus values into a transaction
            transaction = uart_apb_transaction::type_id::create("transaction");

            transaction.address = apb_vif.sample_cb.PADDR;
            transaction.is_write = apb_vif.sample_cb.PWRITE;
            transaction.write_data = apb_vif.sample_cb.PWDATA;
            transaction.read_data = apb_vif.sample_cb.PRDATA;
            transaction.slave_error = apb_vif.sample_cb.PSLVERR;

            // publish the observed transaction
            observed_ap.write(transaction);

            if (transaction.is_write) begin
                `uvm_info("APB_MONITOR", $sformatf("WRITE address=%02h data=%032b error=%b",
                    transaction.address, transaction.write_data, transaction.slave_error), UVM_LOW)
            end
            else begin
                `uvm_info("APB_MONITOR", $sformatf("READ address=%02h data=%032b error=%b",
                    transaction.address, transaction.read_data, transaction.slave_error), UVM_LOW)
            end

        end

    endtask

endclass
