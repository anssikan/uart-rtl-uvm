
module uart_tx (
    input logic clk,
    input logic rst_n,

    input logic baud_tick,

    // parity: enabled when parity_enable == 1
    // odd when enabled and parity_odd == 1,
    // even when enabled and parity_odd == 0,
    input logic parity_enable,
    input logic parity_odd,

    input logic two_stop_bits,

    input logic [7:0] tx_data,
    input logic tx_valid,
    output logic tx_ready,
    output logic serial_out
);

    timeunit 1ns; timeprecision 1ps;

    // FSM states
    typedef enum logic [2:0] {
        IDLE,
        WAIT_START,
        START_BIT,
        DATA_BITS,
        PARITY_BIT,
        STOP_BIT
    } state_t;
    state_t state;

    // data shift register and counters
    logic [7:0] data_to_transmit;
    logic [2:0] data_bit_index;
    logic stop_bit_index;

    // current frame stored settings
    logic parity_enabled_for_frame;
    logic parity_bit_for_frame;
    logic two_stop_bits_for_frame;

    // ------------------------------------------------------------
    // ready to accept new data to transmit when idle

    assign tx_ready = (state == IDLE);

    // ------------------------------------------------------------
    // transmission state machine

    always_ff @(posedge clk or negedge rst_n) begin

        if (!rst_n) begin
            state <= IDLE;
            data_to_transmit <= '0;
            data_bit_index <= '0;
            parity_enabled_for_frame <= 1'b0;
            parity_bit_for_frame <= 1'b0;
            two_stop_bits_for_frame <= 1'b0;
            stop_bit_index <= 1'b0;
            serial_out <= 1'b1;
        end

        else begin
            case (state)

                IDLE: begin
                    // store the data and settings for a new frame
                    serial_out <= 1'b1;
                    if (tx_valid) begin
                        data_to_transmit <= tx_data;
                        data_bit_index <= '0;
                        parity_enabled_for_frame <= parity_enable;
                        // XOR of data bits for even, and inverted for odd parity
                        parity_bit_for_frame <= (^tx_data) ^ parity_odd;
                        two_stop_bits_for_frame <= two_stop_bits;
                        stop_bit_index <= 1'b0;
                        state <= WAIT_START;
                    end
                end

                WAIT_START: begin
                    // wait for the next baud tick before starting
                    if (baud_tick) begin
                        state <= START_BIT;
                    end
                end

                START_BIT: begin
                    // send the low start bit
                    serial_out <= 1'b0;
                    if (baud_tick) begin
                        state <= DATA_BITS;
                    end
                end

                DATA_BITS: begin
                    // send data LSB first, between bits 
                    serial_out <= data_to_transmit[0];
                    if (baud_tick) begin
                        if (data_bit_index == 3'd7) begin
                            // after last data bit
                            if (parity_enabled_for_frame)
                                state <= PARITY_BIT;
                            else
                                state <= STOP_BIT;
                        end
                        else begin
                            data_to_transmit <= data_to_transmit >> 1;
                            data_bit_index <= data_bit_index + 1'b1;
                        end
                    end
                end

                PARITY_BIT: begin
                    // send the stored parity bit
                    serial_out <= parity_bit_for_frame;
                    if (baud_tick) begin
                        state <= STOP_BIT;
                    end
                end

                STOP_BIT: begin
                    // send one or two high stop bits
                    serial_out <= 1'b1;
                    if (baud_tick) begin
                        if (two_stop_bits_for_frame && !stop_bit_index) begin
                            stop_bit_index <= 1'b1;
                        end
                        else begin
                            state <= IDLE;
                        end
                    end
                end

                default: begin
                    // return to idle if state is invalid
                    state <= IDLE;
                    serial_out <= 1'b1;
                end

            endcase
        end
    end

endmodule
