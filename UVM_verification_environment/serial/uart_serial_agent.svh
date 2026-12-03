
class uart_serial_agent extends uvm_agent;

    `uvm_component_utils(uart_serial_agent)

    // UART serial interface
    virtual uart_serial_if serial_vif;

    // serial components
    uart_serial_sequencer serial_sequencer;
    uart_serial_rx_driver serial_rx_driver;
    uart_serial_tx_monitor serial_tx_monitor;
    uart_serial_rx_monitor serial_rx_monitor;

    // ------------------------------------------------------------
    // constructor

    function new(string name = "uart_serial_agent", uvm_component parent = null);
        super.new(name, parent);
    endfunction

    // ------------------------------------------------------------
    // build phase

    function void build_phase(uvm_phase phase);

        super.build_phase(phase);

        // get the serial interface
        if (!uvm_config_db#(virtual uart_serial_if)::get(this, "", "serial_vif", serial_vif) || serial_vif == null)
            `uvm_fatal("NO_SERIAL_VIF", "Serial agent has no valid virtual interface")

        // provide the interface to the driver and both monitors
        uvm_config_db#(virtual uart_serial_if)::set(this, "serial_rx_driver", "serial_vif", serial_vif);
        uvm_config_db#(virtual uart_serial_if)::set(this, "serial_tx_monitor", "serial_vif", serial_vif);
        uvm_config_db#(virtual uart_serial_if)::set(this, "serial_rx_monitor", "serial_vif", serial_vif);

        // create serial components
        serial_sequencer = uart_serial_sequencer::type_id::create("serial_sequencer", this);
        serial_rx_driver = uart_serial_rx_driver::type_id::create("serial_rx_driver", this);
        serial_tx_monitor = uart_serial_tx_monitor::type_id::create("serial_tx_monitor", this);
        serial_rx_monitor = uart_serial_rx_monitor::type_id::create("serial_rx_monitor", this);

        `uvm_info("SERIAL_AGENT", "UART serial agent components created", UVM_LOW)

    endfunction

    // ------------------------------------------------------------
    // connect phase

    function void connect_phase(uvm_phase phase);

        super.connect_phase(phase);

        // connect RX driver to serial sequencer
        serial_rx_driver.seq_item_port.connect(serial_sequencer.seq_item_export);

        `uvm_info("SERIAL_AGENT", "UART RX driver connected to sequencer", UVM_LOW)

    endfunction

endclass
