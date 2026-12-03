
module uart_apb #(
    parameter int unsigned CLK_FREQ = 50_000_000,
    parameter int unsigned BAUD_RATE = 115_200,
    parameter int unsigned OVERSAMPLE_RATE = 16
) (
    input logic PCLK,
    input logic PRESETn,

    // APB slave interface
    input logic [7:0] PADDR,
    input logic PSEL,
    input logic PENABLE,
    input logic PWRITE,
    input logic [31:0] PWDATA,

    output logic [31:0] PRDATA,
    output logic PREADY,
    output logic PSLVERR,

    output logic irq,

    // serial pins
    input logic serial_in,
    output logic serial_out
);

    timeunit 1ns; timeprecision 1ps;

    // frame configuration registers
    logic ctrl_parity_enable;
    logic ctrl_parity_odd;
    logic ctrl_two_stop_bits;

    // APB transfer signals
    logic apb_write;
    logic apb_read;
    logic apb_invalid_access;

    // TX FIFO signals
    logic tx_fifo_write_valid;
    logic tx_fifo_ready;

    // RX FIFO signals
    logic rx_fifo_read_ready;
    logic rx_fifo_valid;
    logic [7:0] rx_fifo_data;
    logic rx_fifo_parity_error;

    // UART error events
    logic uart_framing_error_event;
    logic uart_rx_overrun_event;

    // stored error flags
    logic framing_error_sticky;
    logic rx_overrun_sticky;

    // interrupt signals
    logic [3:0] irq_enable;
    logic [3:0] irq_status;

    // ------------------------------------------------------------
    // APB transfer signals

    // no wait states
    assign PREADY = 1'b1;

    // transfers complete during the ACCESS phase
    assign apb_write = PSEL && PENABLE && PWRITE && PREADY;
    assign apb_read = PSEL && PENABLE && !PWRITE && PREADY;

    // write to the TX FIFO when TXDATA is written
    assign tx_fifo_write_valid = apb_write && (PADDR == 8'h04);

    // read from the RX FIFO when RXDATA is read and data is available
    assign rx_fifo_read_ready = apb_read && (PADDR == 8'h08) && rx_fifo_valid;

    // ------------------------------------------------------------
    // APB access validation

    always_comb begin
        apb_invalid_access = 1'b0;

        case (PADDR)

            // CTRL supports reads and writes
            8'h00: apb_invalid_access = 1'b0;

            // TXDATA is write only
            8'h04: apb_invalid_access = !PWRITE;

            // RXDATA is read only
            8'h08: apb_invalid_access = PWRITE;

            // STATUS is read only
            8'h0C: apb_invalid_access = PWRITE;

            // ERROR_STATUS supports reads and writes
            8'h10: apb_invalid_access = 1'b0;

            // IRQ_ENABLE supports reads and writes
            8'h14: apb_invalid_access = 1'b0;

            // IRQ_STATUS is read only
            8'h18: apb_invalid_access = PWRITE;

            // reject undefined addresses
            default: apb_invalid_access = 1'b1;

        endcase
    end

    // ------------------------------------------------------------
    // APB error response

    // report invalid accesses and FIFO transfer errors
    assign PSLVERR = (PSEL && PENABLE && PREADY && apb_invalid_access) ||
                     (tx_fifo_write_valid && !tx_fifo_ready) ||
                     (apb_read && (PADDR == 8'h08) && !rx_fifo_valid);

    // ------------------------------------------------------------
    // CTRL register

    always_ff @(posedge PCLK or negedge PRESETn) begin

        if (!PRESETn) begin
            ctrl_parity_enable <= 1'b0;
            ctrl_parity_odd <= 1'b0;
            ctrl_two_stop_bits <= 1'b0;
        end
        else begin

            // update frame settings when CTRL is written
            if (apb_write && (PADDR == 8'h00)) begin
                ctrl_parity_enable <= PWDATA[0];
                ctrl_parity_odd <= PWDATA[1];
                ctrl_two_stop_bits <= PWDATA[2];
            end
        end
    end

    // ------------------------------------------------------------
    // ERROR_STATUS flags

    always_ff @(posedge PCLK or negedge PRESETn) begin

        if (!PRESETn) begin
            framing_error_sticky <= 1'b0;
            rx_overrun_sticky <= 1'b0;
        end
        else begin

            // set on framing error, clear when writing one to bit 0
            // hardware SET takes priority over software clear
            if (uart_framing_error_event)
                framing_error_sticky <= 1'b1;
            else if (apb_write && (PADDR == 8'h10) && PWDATA[0])
                framing_error_sticky <= 1'b0;

            // set on RX overrun, clear when writing one to bit 1
            // hardware SET takes priority over software clear
            if (uart_rx_overrun_event)
                rx_overrun_sticky <= 1'b1;
            else if (apb_write && (PADDR == 8'h10) && PWDATA[1])
                rx_overrun_sticky <= 1'b0;
        end
    end

    // ------------------------------------------------------------
    // IRQ pending status

    // bit 0: RX FIFO contains data
    // bit 1: TX FIFO can accept data
    // bit 2: framing error has been recorded
    // bit 3: RX overrun has been recorded
    assign irq_status = {
        rx_overrun_sticky,
        framing_error_sticky,
        tx_fifo_ready,
        rx_fifo_valid
    };

    // interrupt when an enabled source is pending
    assign irq = |(irq_status & irq_enable);

    // ------------------------------------------------------------
    // IRQ enable register

    always_ff @(posedge PCLK or negedge PRESETn) begin

        if (!PRESETn) begin
            irq_enable <= 4'b0000;
        end
        else begin

            // update interrupt enables when IRQ_ENABLE is written
            if (apb_write && (PADDR == 8'h14))
                irq_enable <= PWDATA[3:0];
        end
    end

    // ------------------------------------------------------------
    // APB read data

    always_comb begin

        // return zero when no readable register is selected
        PRDATA = '0;

        if (PSEL && !PWRITE) begin

            case (PADDR)

                // CTRL register
                8'h00: begin
                    PRDATA[2:0] = {ctrl_two_stop_bits, ctrl_parity_odd, ctrl_parity_enable};
                end

                // RXDATA register
                8'h08: begin
                    PRDATA[7:0] = rx_fifo_data;
                    PRDATA[8] = rx_fifo_parity_error;
                end

                // STATUS register
                8'h0C: begin
                    PRDATA[0] = tx_fifo_ready;
                    PRDATA[1] = rx_fifo_valid;
                end

                // ERROR_STATUS register
                8'h10: begin
                    PRDATA[0] = framing_error_sticky;
                    PRDATA[1] = rx_overrun_sticky;
                end

                // IRQ_ENABLE register
                8'h14: begin
                    PRDATA[3:0] = irq_enable;
                end

                // IRQ_STATUS register
                8'h18: begin
                    PRDATA[3:0] = irq_status;
                end

                // return zero for undefined or unreadable addresses
                default: begin
                    PRDATA = '0;
                end

            endcase
        end
    end

    // ------------------------------------------------------------
    // UART core instantiation

    uart_top #(
        .CLK_FREQ(CLK_FREQ),
        .BAUD_RATE(BAUD_RATE),
        .OVERSAMPLE_RATE(OVERSAMPLE_RATE)
    ) uart_core (
        // shared clock and reset
        .clk(PCLK),
        .rst_n(PRESETn),

        // frame configuration
        .parity_enable(ctrl_parity_enable),
        .parity_odd(ctrl_parity_odd),
        .two_stop_bits(ctrl_two_stop_bits),

        // TX interface
        .tx_data(PWDATA[7:0]),
        .tx_valid(tx_fifo_write_valid),
        .tx_ready(tx_fifo_ready),

        // RX interface
        .rx_data(rx_fifo_data),
        .rx_valid(rx_fifo_valid),
        .rx_ready(rx_fifo_read_ready),

        // received parity metadata and error events
        .parity_error(rx_fifo_parity_error),
        .framing_error(uart_framing_error_event),
        .rx_overrun(uart_rx_overrun_event),

        // serial pins
        .serial_in(serial_in),
        .serial_out(serial_out)
    );

endmodule
