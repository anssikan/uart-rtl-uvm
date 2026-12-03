
class uart_functional_coverage extends uvm_component;

    `uvm_component_utils(uart_functional_coverage)

    // observed transactions only
    uvm_analysis_imp #(uart_apb_transaction, uart_functional_coverage) apb_imp;
    uvm_analysis_imp_uart_tx #(uart_serial_transaction, uart_functional_coverage) tx_imp;
    uvm_analysis_imp_uart_rx #(uart_serial_transaction, uart_functional_coverage) rx_imp;

    // verified test scenarios
    localparam int unsigned SCN_BACK_TO_BACK = 0;
    localparam int unsigned SCN_RESET_TX = 1;
    localparam int unsigned SCN_RESET_RX = 2;
    localparam int unsigned SCN_RESET_RECOVERY = 3;

    // ------------------------------------------------------------
    // UART frame coverage from serial monitors

    covergroup frame_cg with function sample(
        bit is_tx,
        logic [2:0] frame_config,
        bit parity_error,
        bit framing_error,
        logic [7:0] data
    );
        option.per_instance = 1;

        cp_direction: coverpoint is_tx {
            bins rx = {0};
            bins tx = {1};
        }

        cp_mode: coverpoint frame_config {
            bins mode_8n1 = {3'b000};
            bins mode_8n2 = {3'b100};
            bins mode_8e1 = {3'b001};
            bins mode_8e2 = {3'b101};
            bins mode_8o1 = {3'b011};
            bins mode_8o2 = {3'b111};
        }

        cp_parity_error: coverpoint parity_error {
            bins normal = {0};
            bins error = {1};
        }

        cp_framing_error: coverpoint framing_error {
            bins normal = {0};
            bins error = {1};
        }

        cp_data: coverpoint data {
            bins zeros = {8'b00000000};
            bins ones = {8'b11111111};
            bins alternating_a = {8'b01010101};
            bins alternating_b = {8'b10101010};
            bins other = default;
        }

        direction_mode: cross cp_direction, cp_mode;
    endgroup

    // ------------------------------------------------------------
    // APB operations and hardware status registers

    covergroup apb_cg with function sample(
        logic [7:0] address,
        bit is_write,
        bit slave_error
    );
        option.per_instance = 1;

        cp_address: coverpoint address {
            bins ctrl = {8'h00};
            bins txdata = {8'h04};
            bins rxdata = {8'h08};
            bins status = {8'h0C};
            bins error_status = {8'h10};
            bins irq_enable = {8'h14};
            bins irq_status = {8'h18};
            bins invalid_address = default;
        }

        cp_operation: coverpoint is_write {
            bins read_access = {0};
            bins write_access = {1};
        }

        cp_response: coverpoint slave_error {
            bins accepted = {0};
            bins rejected = {1};
        }

        operation_response: cross cp_operation, cp_response;
    endgroup

    covergroup fifo_status_cg with function sample(logic [1:0] status);
        option.per_instance = 1;
        cp_status: coverpoint status {
            bins tx_full_rx_empty = {2'b00};
            bins tx_ready_rx_empty = {2'b01};
            bins tx_full_rx_available = {2'b10};
            bins tx_ready_rx_available = {2'b11};
        }
    endgroup

    covergroup error_status_cg with function sample(logic [1:0] status);
        option.per_instance = 1;
        cp_status: coverpoint status {
            bins clear = {2'b00};
            bins framing = {2'b01};
            bins overrun = {2'b10};
            bins both = {2'b11};
        }
    endgroup

    covergroup irq_enable_cg with function sample(logic [3:0] enable_mask);
        option.per_instance = 1;
        cp_mask: coverpoint enable_mask {
            bins disabled = {4'b0000};
            bins rx_ready = {4'b0001};
            bins tx_ready = {4'b0010};
            bins framing = {4'b0100};
            bins overrun = {4'b1000};
            bins combined = default;
        }
    endgroup

    covergroup irq_status_cg with function sample(logic [3:0] status);
        option.per_instance = 1;
        cp_rx_ready: coverpoint status[0];
        cp_tx_ready: coverpoint status[1];
        cp_framing: coverpoint status[2];
        cp_overrun: coverpoint status[3];
    endgroup

    // ------------------------------------------------------------
    // timing scenarios sampled only after a successful RX check

    covergroup timing_cg with function sample(
        int unsigned bit_clocks,
        int unsigned start_offset
    );
        option.per_instance = 1;

        cp_bit_clocks: coverpoint bit_clocks {
            bins fast = {425};
            bins nominal = {434};
            bins slow = {443};
        }

        cp_start_offset: coverpoint start_offset {
            bins offset_0 = {0};
            bins offset_4 = {4};
            bins offset_9 = {9};
            bins offset_13 = {13};
            bins offset_18 = {18};
            bins offset_23 = {23};
            bins offset_27 = {27};
        }

        bit_clocks_offset: cross cp_bit_clocks, cp_start_offset;
    endgroup

    covergroup glitch_cg with function sample(int signed symbol);
        option.per_instance = 1;
        cp_glitch_symbol: coverpoint symbol {
            bins start_bit = {-2};
            bins data_bit_0 = {0};
            bins data_bit_7 = {7};
            bins parity_bit = {8};
            bins stop_bit = {9};
        }
    endgroup

    // scenarios are sampled only after their test assertions pass
    covergroup scenario_cg with function sample(int unsigned scenario);
        option.per_instance = 1;
        cp_scenario: coverpoint scenario {
            bins back_to_back = {SCN_BACK_TO_BACK};
            bins reset_during_tx = {SCN_RESET_TX};
            bins reset_during_rx = {SCN_RESET_RX};
            bins post_reset_recovery = {SCN_RESET_RECOVERY};
        }
    endgroup

    // ------------------------------------------------------------
    // TX idle coverage after the mode test passes

    covergroup tx_idle_cg with function sample(logic [2:0] frame_config);
        option.per_instance = 1;
        cp_mode: coverpoint frame_config {
            bins mode_8n1 = {3'b000};
            bins mode_8n2 = {3'b100};
            bins mode_8e1 = {3'b001};
            bins mode_8e2 = {3'b101};
            bins mode_8o1 = {3'b011};
            bins mode_8o2 = {3'b111};
        }
    endgroup

    // ------------------------------------------------------------
    // constructor

    function new(string name = "uart_functional_coverage", uvm_component parent = null);
        super.new(name, parent);

        apb_imp = new("apb_imp", this);
        tx_imp = new("tx_imp", this);
        rx_imp = new("rx_imp", this);

        frame_cg = new();
        apb_cg = new();
        fifo_status_cg = new();
        error_status_cg = new();
        irq_enable_cg = new();
        irq_status_cg = new();
        timing_cg = new();
        glitch_cg = new();
        scenario_cg = new();
        tx_idle_cg = new();
    endfunction

    // ------------------------------------------------------------
    // observed APB transaction

    function void write(uart_apb_transaction transaction);
        apb_cg.sample(transaction.address, transaction.is_write, transaction.slave_error);

        if (transaction.slave_error)
            return;

        if (transaction.is_write) begin
            if (transaction.address == 8'h14)
                irq_enable_cg.sample(transaction.write_data[3:0]);
            return;
        end

        case (transaction.address)
            8'h0C: fifo_status_cg.sample(transaction.read_data[1:0]);
            8'h10: error_status_cg.sample(transaction.read_data[1:0]);
            8'h18: irq_status_cg.sample(transaction.read_data[3:0]);
            default: begin
            end
        endcase
    endfunction

    // ------------------------------------------------------------
    // observed serial TX frame

    function void write_uart_tx(uart_serial_transaction transaction);
        frame_cg.sample(
            1'b1,
            {transaction.two_stop_bits, transaction.parity_odd, transaction.parity_enable},
            transaction.parity_error,
            transaction.framing_error,
            transaction.data
        );
    endfunction

    // ------------------------------------------------------------
    // observed serial RX frame

    function void write_uart_rx(uart_serial_transaction transaction);
        frame_cg.sample(
            1'b0,
            {transaction.two_stop_bits, transaction.parity_odd, transaction.parity_enable},
            transaction.parity_error,
            transaction.framing_error,
            transaction.data
        );
    endfunction

    // ------------------------------------------------------------
    // record passed test scenarios

    function void record_timing(int unsigned bit_clocks, int unsigned start_offset);
        timing_cg.sample(bit_clocks, start_offset);
    endfunction

    function void record_glitch(int signed symbol);
        glitch_cg.sample(symbol);
    endfunction

    function void record_scenario(int unsigned scenario);
        scenario_cg.sample(scenario);
    endfunction

    function void record_verified_tx_idle(logic [2:0] frame_config);
        tx_idle_cg.sample(frame_config);
    endfunction

endclass
