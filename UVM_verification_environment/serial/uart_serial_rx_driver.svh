
class uart_serial_rx_driver extends uvm_driver #(uart_serial_transaction);

    `uvm_component_utils(uart_serial_rx_driver)

    // UART serial interface
    virtual uart_serial_if serial_vif;

    // UART timing
    localparam int unsigned CLK_FREQ = 50_000_000;
    localparam int unsigned BAUD_RATE = 115_200;
    localparam int unsigned BAUD_PHASE_CLKS = (CLK_FREQ + BAUD_RATE / 2) / BAUD_RATE;

    // ------------------------------------------------------------
    // constructor

    function new(string name = "uart_serial_rx_driver", uvm_component parent = null);
        super.new(name, parent);
    endfunction

    // ------------------------------------------------------------
    // build phase

    function void build_phase(uvm_phase phase);

        super.build_phase(phase);

        if (!uvm_config_db#(virtual uart_serial_if)::get(this, "", "serial_vif", serial_vif) || serial_vif == null)
            `uvm_fatal("NO_SERIAL_VIF", "UART RX driver has no valid serial interface")

    endfunction

    // ------------------------------------------------------------
    // run phase

    task run_phase(uvm_phase phase);

        uart_serial_transaction transaction;

        // initialize the serial input
        serial_vif.serial_in = 1'b1;

        // wait for reset release
        wait (serial_vif.PRESETn == 1'b1);

        forever begin

            // request the next UART frame
            seq_item_port.get_next_item(transaction);

            // transmit the frame to the DUT
            drive_frame(transaction);

            // notify the sequencer
            seq_item_port.item_done();

        end

    endtask

    // ------------------------------------------------------------
    // UART frame transmission

    task drive_frame(uart_serial_transaction transaction);

        // do not begin a frame while reset is active
        wait (serial_vif.PRESETn == 1'b1);

        // cancel the ongoing frame if reset is asserted
        fork
            drive_frame_bits(transaction);
            @(negedge serial_vif.PRESETn);
        join_any

        disable fork;

        // always restore the UART idle level
        serial_vif.serial_in = 1'b1;

        if (!serial_vif.PRESETn)
            `uvm_info("SERIAL_RX_DRIVER", "UART frame aborted by reset", UVM_LOW)

    endtask

    // ------------------------------------------------------------
    // UART frame bit generation

    task drive_frame_bits(uart_serial_transaction transaction);

        logic parity_bit;
        int unsigned frame_bit_clocks;

        // use nominal timing unless an alternative is requested
        frame_bit_clocks = transaction.bit_clocks;

        if (frame_bit_clocks == 0)
            frame_bit_clocks = BAUD_PHASE_CLKS;

        // drive an isolated low pulse instead of a complete frame
        if (transaction.false_start_clocks != 0) begin

            if (transaction.false_start_clocks >= frame_bit_clocks / 2)
                `uvm_fatal("SERIAL_RX_DRIVER", "False-start pulse reaches the start-bit center")

            @(negedge serial_vif.PCLK);
            serial_vif.serial_in = 1'b0;

            repeat (transaction.false_start_clocks) @(negedge serial_vif.PCLK);

            serial_vif.serial_in = 1'b1;

            // allow the receiver to reject the false start
            repeat (frame_bit_clocks) @(negedge serial_vif.PCLK);

            return;

        end

        // calculate the parity bit with optional fault injection
        parity_bit = (^transaction.data) ^ transaction.parity_odd ^ transaction.inject_parity_error;

        // align the start bit to the falling clock edge
        @(negedge serial_vif.PCLK);

        repeat (transaction.start_offset_clocks) @(negedge serial_vif.PCLK);

        // start bit
        drive_symbol(1'b0, frame_bit_clocks, transaction.glitch_symbol == -2, transaction.glitch_start_clocks, transaction.glitch_length_clocks);

        // data bits, least significant bit first
        for (int bit_index = 0; bit_index < 8; bit_index++) begin

            drive_symbol(
                transaction.data[bit_index], frame_bit_clocks,
                transaction.glitch_symbol == bit_index,
                transaction.glitch_start_clocks,
                transaction.glitch_length_clocks
            );

        end

        // optional parity bit
        if (transaction.parity_enable) begin

            drive_symbol(parity_bit, frame_bit_clocks, transaction.glitch_symbol == 8, transaction.glitch_start_clocks, transaction.glitch_length_clocks);

        end

        // drive the first stop bit low when a framing error is requested
        drive_symbol(
            ~transaction.inject_framing_error,
            frame_bit_clocks,
            transaction.glitch_symbol == 9,
            transaction.glitch_start_clocks,
            transaction.glitch_length_clocks
        );

        // restore the idle level before the optional second stop bit
        serial_vif.serial_in = 1'b1;

        if (transaction.two_stop_bits)
            drive_symbol(~transaction.inject_second_stop_error, frame_bit_clocks, 1'b0, 0, 0);

        `uvm_info("SERIAL_RX_DRIVER", $sformatf("UART frame sent: data=%08b bit_clocks=%0d offset=%0d glitch_symbol=%0d parity_fault=%b framing_fault=%b",
            transaction.data, frame_bit_clocks, transaction.start_offset_clocks, transaction.glitch_symbol, transaction.inject_parity_error, transaction.inject_framing_error), UVM_LOW)

    endtask

    // ------------------------------------------------------------
    // drive one symbol with an optional short glitch

    task drive_symbol(
        input logic bit_value,
        input int unsigned frame_bit_clocks,
        input bit inject_glitch,
        input int unsigned glitch_start_clocks,
        input int unsigned glitch_length_clocks
    );

        serial_vif.serial_in = bit_value;

        if (inject_glitch) begin

            if (glitch_length_clocks == 0 || glitch_start_clocks + glitch_length_clocks >= frame_bit_clocks)
                `uvm_fatal("SERIAL_RX_DRIVER", "Invalid glitch timing")

            // drive the correct level before the glitch
            repeat (glitch_start_clocks) @(negedge serial_vif.PCLK);

            // temporarily invert the serial input
            serial_vif.serial_in = ~bit_value;
            repeat (glitch_length_clocks) @(negedge serial_vif.PCLK);

            // restore the correct level for the rest of the symbol
            serial_vif.serial_in = bit_value;
            repeat (frame_bit_clocks - glitch_start_clocks - glitch_length_clocks) @(negedge serial_vif.PCLK);
        end
        else begin
            repeat (frame_bit_clocks) @(negedge serial_vif.PCLK);
        end

    endtask

endclass
