
class uart_environment extends uvm_env;

    `uvm_component_utils(uart_environment)

    // APB and UART serial interfaces
    virtual uart_apb_if apb_vif;
    virtual uart_serial_if serial_vif;

    // environment components
    uart_apb_agent apb_agent;
    uart_serial_agent serial_agent;
    uart_apb_scoreboard apb_scoreboard;
    uart_functional_coverage coverage_collector;

    // ------------------------------------------------------------
    // constructor

    function new(string name = "uart_environment", uvm_component parent = null);
        super.new(name, parent);
    endfunction

    // ------------------------------------------------------------
    // build phase

    function void build_phase(uvm_phase phase);

        super.build_phase(phase);

        // get the APB interface
        if (!uvm_config_db#(virtual uart_apb_if)::get(this, "", "apb_vif", apb_vif))
            `uvm_fatal("NO_APB_VIF", "UART environment has no APB virtual interface")

        // get the UART serial interface
        if (!uvm_config_db#(virtual uart_serial_if)::get(this, "", "serial_vif", serial_vif) || serial_vif == null)
            `uvm_fatal("NO_SERIAL_VIF", "UART environment has no serial virtual interface")

        // provide the interface to the serial agent
        uvm_config_db#(virtual uart_serial_if)::set(this, "serial_agent", "serial_vif", serial_vif);

        // provide the interface to the APB agent
        uvm_config_db#(virtual uart_apb_if)::set(this, "apb_agent", "apb_vif", apb_vif);

        // let the scoreboard observe reset through the APB interface
        uvm_config_db#(virtual uart_apb_if)::set(this, "apb_scoreboard", "apb_vif", apb_vif);

        // create environment components
        apb_agent = uart_apb_agent::type_id::create("apb_agent", this);
        serial_agent = uart_serial_agent::type_id::create("serial_agent", this);
        apb_scoreboard = uart_apb_scoreboard::type_id::create("apb_scoreboard", this);
        coverage_collector = uart_functional_coverage::type_id::create("coverage_collector", this);

        `uvm_info("UART_ENV", "UART environment components created", UVM_LOW)

    endfunction

    // ------------------------------------------------------------
    // connect phase

    function void connect_phase(uvm_phase phase);

        super.connect_phase(phase);

        // connect the APB monitor to the scoreboard
        apb_agent.apb_monitor.observed_ap.connect(apb_scoreboard.observed_imp);

        // provide observed APB configuration to the TX monitor
        apb_agent.apb_monitor.observed_ap.connect(serial_agent.serial_tx_monitor.apb_imp);

        // connect decoded TX frames to the scoreboard
        serial_agent.serial_tx_monitor.observed_ap.connect(apb_scoreboard.serial_imp);

        // provide observed APB configuration to the RX monitor
        apb_agent.apb_monitor.observed_ap.connect(serial_agent.serial_rx_monitor.apb_imp);

        // connect decoded RX frames to the scoreboard
        serial_agent.serial_rx_monitor.observed_ap.connect(apb_scoreboard.rx_serial_imp);

        // collect coverage from observed APB transactions
        apb_agent.apb_monitor.observed_ap.connect(coverage_collector.apb_imp);

        // collect coverage from independently decoded TX frames
        serial_agent.serial_tx_monitor.observed_ap.connect(coverage_collector.tx_imp);

        // collect coverage from independently decoded RX frames
        serial_agent.serial_rx_monitor.observed_ap.connect(coverage_collector.rx_imp);

        `uvm_info("UART_ENV", "APB monitor connected to scoreboard", UVM_LOW)

    endfunction

endclass
