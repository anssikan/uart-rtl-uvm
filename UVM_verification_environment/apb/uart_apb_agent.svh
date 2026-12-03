
class uart_apb_agent extends uvm_agent;

    `uvm_component_utils(uart_apb_agent)

    // APB interface handle
    virtual uart_apb_if apb_vif;

    // APB components
    uart_apb_sequencer apb_sequencer;
    uart_apb_driver apb_driver;
    uart_apb_monitor apb_monitor;

    // ------------------------------------------------------------
    // constructor

    function new(string name = "uart_apb_agent", uvm_component parent = null);
        super.new(name, parent);
    endfunction

    // ------------------------------------------------------------
    // build phase

    function void build_phase(uvm_phase phase);

        super.build_phase(phase);

        // get the APB interface
        if (!uvm_config_db#(virtual uart_apb_if)::get(this, "", "apb_vif", apb_vif))
            `uvm_fatal("NO_APB_VIF", "APB agent has no virtual interface")

        // provide the interface to the driver and monitor
        uvm_config_db#(virtual uart_apb_if)::set(this, "apb_driver", "apb_vif", apb_vif);
        uvm_config_db#(virtual uart_apb_if)::set(this, "apb_monitor", "apb_vif", apb_vif);

        // create APB components
        apb_sequencer = uart_apb_sequencer::type_id::create("apb_sequencer", this);
        apb_driver = uart_apb_driver::type_id::create("apb_driver", this);
        apb_monitor = uart_apb_monitor::type_id::create("apb_monitor", this);

        `uvm_info("APB_AGENT", "APB agent components created", UVM_LOW)

    endfunction

    // ------------------------------------------------------------
    // connect phase

    function void connect_phase(uvm_phase phase);

        super.connect_phase(phase);

        // connect the driver to the sequencer
        apb_driver.seq_item_port.connect(apb_sequencer.seq_item_export);

        `uvm_info("APB_AGENT", "APB driver connected to sequencer", UVM_LOW)

    endfunction

endclass
