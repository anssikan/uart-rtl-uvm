
class uart_serial_tx_monitor extends uvm_monitor;

    `uvm_component_utils(uart_serial_tx_monitor)

    // UART serial interface
    virtual uart_serial_if serial_vif;

    // UART timing
    localparam int unsigned CLK_FREQ = 50_000_000;
    localparam int unsigned BAUD_RATE = 115_200;
    localparam int unsigned BAUD_PHASE_CLKS = (CLK_FREQ + BAUD_RATE / 2) / BAUD_RATE;

    // frame configuration captured at TXDATA writes
    typedef struct packed {
        logic parity_enable;
        logic parity_odd;
        logic two_stop_bits;
    } tx_config_t;

    logic [2:0] ctrl_config;
    tx_config_t pending_tx_configs[$];

    // observed APB transactions and decoded UART frames
    uvm_analysis_imp #(uart_apb_transaction, uart_serial_tx_monitor) apb_imp;
    uvm_analysis_port #(uart_serial_transaction) observed_ap;

    // ------------------------------------------------------------
    // constructor

    function new(string name = "uart_serial_tx_monitor", uvm_component parent = null);
        super.new(name, parent);
        ctrl_config = '0;
    endfunction

    // ------------------------------------------------------------
    // build phase

    function void build_phase(uvm_phase phase);

        super.build_phase(phase);

        if (!uvm_config_db#(virtual uart_serial_if)::get(this, "", "serial_vif", serial_vif) || serial_vif == null)
            `uvm_fatal("NO_SERIAL_VIF", "TX monitor has no valid serial interface")

        apb_imp = new("apb_imp", this);
        observed_ap = new("observed_ap", this);

    endfunction

    // ------------------------------------------------------------
    // observe APB configuration and accepted TXDATA writes

    function void write(uart_apb_transaction transaction);

        tx_config_t frame_config;

        if (transaction.slave_error !== 1'b0 || !transaction.is_write)
            return;

        case (transaction.address)

            // update the current UART configuration
            8'h00: begin
                ctrl_config = transaction.write_data[2:0];
            end

            // store the configuration for the queued TX frame
            8'h04: begin
                frame_config.parity_enable = ctrl_config[0];
                frame_config.parity_odd = ctrl_config[1];
                frame_config.two_stop_bits = ctrl_config[2];
                pending_tx_configs.push_back(frame_config);
            end

            default: begin
            end

        endcase

    endfunction

    // ------------------------------------------------------------
    // monitor UART transmission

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

            // reset configuration and queued TX expectations
            ctrl_config = '0;
            pending_tx_configs.delete();

            `uvm_info("SERIAL_TX", "TX monitoring reset", UVM_LOW)

        end

    endtask

    // ------------------------------------------------------------
    // decode UART transmission until reset

    task monitor_frames();

        uart_serial_transaction transaction;
        tx_config_t frame_config;

        forever begin

            // detect the falling edge of the start bit
            @(negedge serial_vif.serial_out);

            // wait for the APB monitor to publish a TXDATA write on this edge
            #1ps;

            if (!serial_vif.PRESETn)
                continue;

            if (pending_tx_configs.size() == 0)
                `uvm_fatal("SERIAL_TX", "Unexpected UART transmission without TXDATA write")

            frame_config = pending_tx_configs.pop_front();

            // sample the middle of the start bit
            repeat (BAUD_PHASE_CLKS / 2) @(posedge serial_vif.PCLK);
            #1ps;

            if (serial_vif.serial_out !== 1'b0)
                `uvm_fatal("SERIAL_TX", "Invalid UART start bit")

            // create the observed frame
            transaction = uart_serial_transaction::type_id::create("transaction");

            transaction.data = '0;
            transaction.parity_enable = frame_config.parity_enable;
            transaction.parity_odd = frame_config.parity_odd;
            transaction.two_stop_bits = frame_config.two_stop_bits;
            transaction.parity_error = 1'b0;
            transaction.framing_error = 1'b0;

            // sample the eight data bits at their centers
            for (int bit_index = 0; bit_index < 8; bit_index++) begin

                repeat (BAUD_PHASE_CLKS) @(posedge serial_vif.PCLK);
                #1ps;

                transaction.data[bit_index] = serial_vif.serial_out;

            end

            // sample and verify the optional parity bit
            if (transaction.parity_enable) begin

                repeat (BAUD_PHASE_CLKS) @(posedge serial_vif.PCLK);
                #1ps;

                transaction.parity_error = (serial_vif.serial_out !== ((^transaction.data) ^ transaction.parity_odd));

            end

            // verify the first stop bit
            repeat (BAUD_PHASE_CLKS) @(posedge serial_vif.PCLK);
            #1ps;

            if (serial_vif.serial_out !== 1'b1)
                transaction.framing_error = 1'b1;

            // verify the optional second stop bit
            if (transaction.two_stop_bits) begin

                repeat (BAUD_PHASE_CLKS) @(posedge serial_vif.PCLK);
                #1ps;

                if (serial_vif.serial_out !== 1'b1)
                    transaction.framing_error = 1'b1;

            end

            // publish the independently decoded frame
            observed_ap.write(transaction);

            `uvm_info("SERIAL_TX", $sformatf("TX frame observed: data=%08b parity_error=%b framing_error=%b",
                transaction.data, transaction.parity_error, transaction.framing_error), UVM_LOW)

        end

    endtask

endclass
