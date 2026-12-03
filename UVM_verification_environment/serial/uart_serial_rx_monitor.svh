
class uart_serial_rx_monitor extends uvm_monitor;

    `uvm_component_utils(uart_serial_rx_monitor)

    // UART serial interface
    virtual uart_serial_if serial_vif;

    // UART timing
    localparam int unsigned CLK_FREQ = 50_000_000;
    localparam int unsigned BAUD_RATE = 115_200;
    localparam int unsigned OVERSAMPLE_RATE = 16;
    localparam int unsigned BAUD_PHASE_CLKS = (CLK_FREQ + BAUD_RATE / 2) / BAUD_RATE;
    localparam int unsigned SAMPLE_SPACING_CLKS = (CLK_FREQ + (BAUD_RATE * OVERSAMPLE_RATE) / 2) / (BAUD_RATE * OVERSAMPLE_RATE);

    // current UART configuration
    logic [2:0] ctrl_config;

    // observed APB transactions and decoded RX frames
    uvm_analysis_imp #(uart_apb_transaction, uart_serial_rx_monitor) apb_imp;
    uvm_analysis_port #(uart_serial_transaction) observed_ap;

    // ------------------------------------------------------------
    // constructor

    function new(string name = "uart_serial_rx_monitor", uvm_component parent = null);
        super.new(name, parent);
        ctrl_config = '0;
    endfunction

    // ------------------------------------------------------------
    // build phase

    function void build_phase(uvm_phase phase);

        super.build_phase(phase);

        if (!uvm_config_db#(virtual uart_serial_if)::get(this, "", "serial_vif", serial_vif) || serial_vif == null)
            `uvm_fatal("NO_SERIAL_VIF", "RX monitor has no valid serial interface")

        apb_imp = new("apb_imp", this);
        observed_ap = new("observed_ap", this);

    endfunction

    // ------------------------------------------------------------
    // observe UART configuration

    function void write(uart_apb_transaction transaction);

        // update configuration only after an accepted CTRL write
        if (transaction.address == 8'h00 &&
            transaction.is_write &&
            transaction.slave_error === 1'b0)
            ctrl_config = transaction.write_data[2:0];

    endfunction

    // ------------------------------------------------------------
    // monitor UART reception

    task run_phase(uvm_phase phase);

        forever begin

            // start monitoring when reset is released
            wait (serial_vif.PRESETn == 1'b1);

            // abort decoding immediately when reset asserts
            fork
                monitor_frames();
                @(negedge serial_vif.PRESETn);
            join_any

            disable fork;

            // reset the expected UART configuration
            ctrl_config = '0;

            `uvm_info("SERIAL_RX_MONITOR", "RX monitoring reset", UVM_LOW)

        end

    endtask

    // ------------------------------------------------------------
    // sample the serial input three times near the bit center

    task automatic sample_symbol(input int unsigned clocks_to_center, output logic decoded_bit);

        logic [2:0] samples;
        int unsigned high_count;

        repeat (clocks_to_center - 2 * SAMPLE_SPACING_CLKS) @(posedge serial_vif.PCLK);
        #1ps;
        samples[0] = serial_vif.serial_in;

        repeat (SAMPLE_SPACING_CLKS) @(posedge serial_vif.PCLK);
        #1ps;
        samples[1] = serial_vif.serial_in;

        repeat (SAMPLE_SPACING_CLKS) @(posedge serial_vif.PCLK);
        #1ps;
        samples[2] = serial_vif.serial_in;

        // use the majority value of the three samples
        high_count = 0;
        for (int i = 0; i < 3; i++) begin
            if (samples[i] === 1'b1)
                high_count++;
        end
        decoded_bit = (high_count >= 2);

    endtask

    // ------------------------------------------------------------
    // decode UART reception until reset

    task monitor_frames();

        uart_serial_transaction transaction;
        logic [2:0] frame_config;
        logic sampled_bit;

        forever begin

            // detect a possible start bit
            @(negedge serial_vif.serial_in);

            if (!serial_vif.PRESETn)
                continue;

            // capture settings at the start of the frame
            frame_config = ctrl_config;

            // a valid start bit requires a low majority
            sample_symbol(BAUD_PHASE_CLKS / 2, sampled_bit);

            if (sampled_bit !== 1'b0)
                continue;

            // create the observed RX frame
            transaction = uart_serial_transaction::type_id::create("transaction");

            transaction.data = '0;
            transaction.parity_enable = frame_config[0];
            transaction.parity_odd = frame_config[1];
            transaction.two_stop_bits = frame_config[2];
            transaction.parity_error = 1'b0;
            transaction.framing_error = 1'b0;

            // sample data bits, least significant bit first
            for (int bit_index = 0; bit_index < 8; bit_index++) begin
                sample_symbol(BAUD_PHASE_CLKS, sampled_bit);
                transaction.data[bit_index] = sampled_bit;
            end

            // check the optional parity bit
            if (transaction.parity_enable) begin
                sample_symbol(BAUD_PHASE_CLKS, sampled_bit);
                transaction.parity_error = (sampled_bit !== ((^transaction.data) ^ transaction.parity_odd));
            end

            // check the first stop bit
            sample_symbol(BAUD_PHASE_CLKS, sampled_bit);

            if (sampled_bit !== 1'b1)
                transaction.framing_error = 1'b1;

            // check the optional second stop bit
            if (transaction.two_stop_bits) begin
                sample_symbol(BAUD_PHASE_CLKS, sampled_bit);
                if (sampled_bit !== 1'b1)
                    transaction.framing_error = 1'b1;
            end

            // publish the decoded frame
            observed_ap.write(transaction);

            `uvm_info("SERIAL_RX_MONITOR", $sformatf("RX frame observed: data=%08b parity_error=%b framing_error=%b",
                transaction.data, transaction.parity_error, transaction.framing_error), UVM_LOW)

        end

    endtask

endclass
