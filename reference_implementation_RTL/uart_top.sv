
module uart_top #(
    parameter int unsigned CLK_FREQ = 50_000_000,
    parameter int unsigned BAUD_RATE = 115_200,
    parameter int unsigned OVERSAMPLE_RATE = 16
) (
    input logic clk,
    input logic rst_n,

    // parity: enabled when parity_enable == 1
    // odd when enabled and parity_odd == 1,
    // even when enabled and parity_odd == 0,
    input logic parity_enable,
    input logic parity_odd,

    input logic two_stop_bits,

    input logic [7:0] tx_data,
    input logic tx_valid,
    output logic tx_ready,

    output logic [7:0] rx_data,
    output logic rx_valid,
    input logic rx_ready,

    output logic parity_error,
    output logic framing_error,
    output logic rx_overrun,

    input logic serial_in,
    output logic serial_out
);

    timeunit 1ns; timeprecision 1ps;

    // baud generator signals
    logic baud_tick;
    logic oversample_tick;

    // TX FIFO entry
    typedef struct packed {
        logic [7:0] data;
        logic parity_enable;
        logic parity_odd;
        logic two_stop_bits;
    } tx_fifo_entry_t;

    // TX FIFO and serializer signals
    tx_fifo_entry_t tx_fifo_write_entry;
    tx_fifo_entry_t tx_fifo_read_entry;
    logic tx_fifo_read_valid;
    logic tx_serializer_ready;

    // RX engine signals
    logic [7:0] rx_engine_data;
    logic rx_engine_valid;
    logic rx_engine_parity_error;

    // RX FIFO entry
    typedef struct packed {
        logic [7:0] data;
        logic parity_error;
    } rx_fifo_entry_t;

    // RX FIFO signals
    rx_fifo_entry_t rx_fifo_write_entry;
    rx_fifo_entry_t rx_fifo_read_entry;
    logic rx_fifo_write_ready;
    logic rx_fifo_read_valid;

    // ------------------------------------------------------------
    // fifo input data

    // store the data and settings together for TX
    always_comb begin
        tx_fifo_write_entry.data = tx_data;
        tx_fifo_write_entry.parity_enable = parity_enable;
        tx_fifo_write_entry.parity_odd = parity_odd;
        tx_fifo_write_entry.two_stop_bits = two_stop_bits;
    end

    // store the received data and parity error together for RX
    always_comb begin
        rx_fifo_write_entry.data = rx_engine_data;
        rx_fifo_write_entry.parity_error = rx_engine_parity_error;
    end

    // ------------------------------------------------------------
    // module instantiations

    // baud generator
    uart_baud_gen #(
        .CLK_FREQ(CLK_FREQ),
        .BAUD_RATE(BAUD_RATE),
        .OVERSAMPLE_RATE(OVERSAMPLE_RATE)
    ) baud_gen (
        .clk(clk),
        .rst_n(rst_n),
        .baud_tick(baud_tick),
        .oversample_tick(oversample_tick)
    );

    // TX FIFO
    uart_fifo #(
        .DATA_WIDTH(11),
        .DEPTH(4)
    ) tx_fifo (
        .clk(clk),
        .rst_n(rst_n),

        .write_data(tx_fifo_write_entry),
        .write_valid(tx_valid),
        .write_ready(tx_ready),

        .read_data(tx_fifo_read_entry),
        .read_valid(tx_fifo_read_valid),
        .read_ready(tx_serializer_ready)
    );

    // TX serializer
    uart_tx tx (
        .clk(clk),
        .rst_n(rst_n),
        .baud_tick(baud_tick),
        .parity_enable(tx_fifo_read_entry.parity_enable),
        .parity_odd(tx_fifo_read_entry.parity_odd),
        .two_stop_bits(tx_fifo_read_entry.two_stop_bits),
        .tx_data(tx_fifo_read_entry.data),
        .tx_valid(tx_fifo_read_valid),
        .tx_ready(tx_serializer_ready),
        .serial_out(serial_out)
    );

    // RX FIFO
    uart_fifo #(
        .DATA_WIDTH(9),
        .DEPTH(4)
    ) rx_fifo (
        .clk(clk),
        .rst_n(rst_n),

        .write_data(rx_fifo_write_entry),
        .write_valid(rx_engine_valid),
        .write_ready(rx_fifo_write_ready),

        .read_data(rx_fifo_read_entry),
        .read_valid(rx_fifo_read_valid),
        .read_ready(rx_ready)
    );

    // RX receiver
    uart_rx #(
        .CLK_FREQ(CLK_FREQ),
        .BAUD_RATE(BAUD_RATE),
        .OVERSAMPLE_RATE(OVERSAMPLE_RATE)
    ) rx (
        .clk(clk),
        .rst_n(rst_n),
        .oversample_tick(oversample_tick),
        .parity_enable(parity_enable),
        .parity_odd(parity_odd),
        .two_stop_bits(two_stop_bits),
        .serial_in(serial_in),
        .rx_data(rx_engine_data),
        .rx_valid(rx_engine_valid),
        .parity_error(rx_engine_parity_error),
        .framing_error(framing_error)
    );

    // ------------------------------------------------------------
    // rx overrun

    always_ff @(posedge clk or negedge rst_n) begin

        if (!rst_n) begin
            rx_overrun <= 1'b0;
        end
        else begin

            // pulse when a received frame cannot enter the RX FIFO
            if (rx_engine_valid && !rx_fifo_write_ready)
                rx_overrun <= 1'b1;
            else
                rx_overrun <= 1'b0;
        end
    end

    // ------------------------------------------------------------
    // rx output signals

    assign rx_data = rx_fifo_read_entry.data;
    assign rx_valid = rx_fifo_read_valid;
    assign parity_error = rx_fifo_read_entry.parity_error;

endmodule
