
module uart_rx #(
    parameter int unsigned CLK_FREQ = 50_000_000,
    parameter int unsigned BAUD_RATE = 115_200,
    parameter int unsigned OVERSAMPLE_RATE = 16
) (
    input logic clk,
    input logic rst_n,

    input logic oversample_tick,

    // parity: enabled when parity_enable == 1
    // odd when enabled and parity_odd == 1,
    // even when enabled and parity_odd == 0,
    input logic parity_enable,
    input logic parity_odd,

    input logic two_stop_bits,

    input logic serial_in,
    output logic [7:0] rx_data,
    output logic rx_valid,
    output logic parity_error,
    output logic framing_error
);

    timeunit 1ns; timeprecision 1ps;

    // FSM states
    typedef enum logic [2:0] {
        IDLE,
        START_BIT,
        DATA_BITS,
        PARITY_BIT,
        STOP_BIT
    } state_t;
    state_t state;

    // input synchronization signals
    logic rx_first_input_sample;
    logic rx_synchronized_input;
    logic rx_synchronized_previous;
    logic rx_falling_edge;

    // data buffer and counters
    logic [7:0] received_data_buffer;
    logic [2:0] data_bit_index;
    logic stop_bit_index;
    logic [$clog2(OVERSAMPLE_RATE+1)-1:0] oversample_cycle_index;

    // majority voting samples
    logic oversampling_first_sample;
    logic oversampling_second_sample;

    // current frame stored settings
    logic parity_enabled_for_frame;
    logic parity_odd_for_frame;
    logic two_stop_bits_for_frame;

    // current frame error flags
    logic parity_error_for_frame;
    logic stop_error_for_frame;

    // ------------------------------------------------------------
    // falling edge detection

    // detect a high to low transition on the synchronized input
    assign rx_falling_edge = rx_synchronized_previous && !rx_synchronized_input;

    // ------------------------------------------------------------
    // input synchronization

    // synchronize serial input and store previous value for edge detection
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_first_input_sample <= 1'b1;
            rx_synchronized_input <= 1'b1;
            rx_synchronized_previous <= 1'b1;
        end
        else begin
            rx_first_input_sample <= serial_in;
            rx_synchronized_input <= rx_first_input_sample;
            rx_synchronized_previous <= rx_synchronized_input;
        end
    end

    // ------------------------------------------------------------
    // reception state machine

    always_ff @(posedge clk or negedge rst_n) begin

        if (!rst_n) begin
            state <= IDLE;
            received_data_buffer <= '0;
            data_bit_index <= '0;
            stop_bit_index <= 1'b0;
            oversample_cycle_index <= '0;
            oversampling_first_sample <= 1'b0;
            oversampling_second_sample <= 1'b0;
            parity_enabled_for_frame <= 1'b0;
            parity_odd_for_frame <= 1'b0;
            two_stop_bits_for_frame <= 1'b0;
            parity_error_for_frame <= 1'b0;
            stop_error_for_frame <= 1'b0;
            rx_data <= '0;
            rx_valid <= 1'b0;
            parity_error <= 1'b0;
            framing_error <= 1'b0;
        end

        else begin
            // clear the output pulses each clock
            rx_valid <= 1'b0;
            parity_error <= 1'b0;
            framing_error <= 1'b0;

            case (state)

                IDLE: begin
                    // detect a possible start bit and store the frame settings
                    if (rx_falling_edge) begin
                        oversample_cycle_index <= '0;
                        data_bit_index <= '0;
                        stop_bit_index <= 1'b0;
                        parity_enabled_for_frame <= parity_enable;
                        parity_odd_for_frame <= parity_odd;
                        two_stop_bits_for_frame <= two_stop_bits;
                        parity_error_for_frame <= 1'b0;
                        stop_error_for_frame <= 1'b0;
                        state <= START_BIT;
                    end
                end

                START_BIT: begin
                    // check the possible start bit using three samples
                    if (oversample_tick) begin

                        // store the first two samples
                        if (oversample_cycle_index == $bits(oversample_cycle_index)'((OVERSAMPLE_RATE / 2) - 2))
                            oversampling_first_sample <= rx_synchronized_input;
                        if (oversample_cycle_index == $bits(oversample_cycle_index)'((OVERSAMPLE_RATE / 2) - 1))
                            oversampling_second_sample <= rx_synchronized_input;

                        // use the third sample to accept or reject the start bit
                        if (oversample_cycle_index == $bits(oversample_cycle_index)'(OVERSAMPLE_RATE / 2)) begin
                            oversample_cycle_index <= $bits(oversample_cycle_index)'(1);

                            if (((oversampling_first_sample & oversampling_second_sample) |
                                 (oversampling_first_sample & rx_synchronized_input) |
                                 (oversampling_second_sample & rx_synchronized_input)) == 1'b0)
                                state <= DATA_BITS;
                            else
                                state <= IDLE;
                        end
                        else begin
                            oversample_cycle_index <= oversample_cycle_index + 1'b1;
                        end
                    end
                end

                DATA_BITS: begin
                    // receive eight data bits LSB first using three samples
                    if (oversample_tick) begin

                        // store the first two samples
                        if (oversample_cycle_index == $bits(oversample_cycle_index)'(OVERSAMPLE_RATE - 2))
                            oversampling_first_sample <= rx_synchronized_input;
                        if (oversample_cycle_index == $bits(oversample_cycle_index)'(OVERSAMPLE_RATE - 1))
                            oversampling_second_sample <= rx_synchronized_input;

                        // store the majority result as the received data bit
                        if (oversample_cycle_index == $bits(oversample_cycle_index)'(OVERSAMPLE_RATE)) begin
                            received_data_buffer[data_bit_index] <=
                                (oversampling_first_sample & oversampling_second_sample) |
                                (oversampling_first_sample & rx_synchronized_input) |
                                (oversampling_second_sample & rx_synchronized_input);

                            oversample_cycle_index <= $bits(oversample_cycle_index)'(1);

                            if (data_bit_index == 3'd7) begin
                                // after the last data bit
                                if (parity_enabled_for_frame)
                                    state <= PARITY_BIT;
                                else
                                    state <= STOP_BIT;
                            end
                            else begin
                                data_bit_index <= data_bit_index + 1'b1;
                            end
                        end
                        else begin
                            oversample_cycle_index <= oversample_cycle_index + 1'b1;
                        end
                    end
                end

                PARITY_BIT: begin
                    // receive the parity bit using three samples
                    if (oversample_tick) begin

                        // store the first two samples
                        if (oversample_cycle_index == $bits(oversample_cycle_index)'(OVERSAMPLE_RATE - 2))
                            oversampling_first_sample <= rx_synchronized_input;
                        if (oversample_cycle_index == $bits(oversample_cycle_index)'(OVERSAMPLE_RATE - 1))
                            oversampling_second_sample <= rx_synchronized_input;

                        // compare the received majority with the expected parity
                        if (oversample_cycle_index == $bits(oversample_cycle_index)'(OVERSAMPLE_RATE)) begin
                            parity_error_for_frame <=
                                ((oversampling_first_sample & oversampling_second_sample) |
                                 (oversampling_first_sample & rx_synchronized_input) |
                                 (oversampling_second_sample & rx_synchronized_input))
                                != ((^received_data_buffer) ^ parity_odd_for_frame);

                            oversample_cycle_index <= $bits(oversample_cycle_index)'(1);
                            state <= STOP_BIT;
                        end
                        else begin
                            oversample_cycle_index <= oversample_cycle_index + 1'b1;
                        end
                    end
                end

                STOP_BIT: begin
                    // check one or two high stop bits using three samples
                    if (oversample_tick) begin

                        // store the first two samples
                        if (oversample_cycle_index == $bits(oversample_cycle_index)'(OVERSAMPLE_RATE - 2))
                            oversampling_first_sample <= rx_synchronized_input;
                        if (oversample_cycle_index == $bits(oversample_cycle_index)'(OVERSAMPLE_RATE - 1))
                            oversampling_second_sample <= rx_synchronized_input;

                        // check the stop bit using the third sample
                        if (oversample_cycle_index == $bits(oversample_cycle_index)'(OVERSAMPLE_RATE)) begin

                            // first stop bit when two are required
                            if (two_stop_bits_for_frame && !stop_bit_index) begin
                                stop_error_for_frame <= !(
                                    (oversampling_first_sample & oversampling_second_sample) |
                                    (oversampling_first_sample & rx_synchronized_input) |
                                    (oversampling_second_sample & rx_synchronized_input)
                                );

                                stop_bit_index <= 1'b1;
                                oversample_cycle_index <= $bits(oversample_cycle_index)'(1);
                            end

                            // second or only stop bit
                            else begin

                                // accept only if all required stop bits were valid
                                if (((oversampling_first_sample & oversampling_second_sample) |
                                     (oversampling_first_sample & rx_synchronized_input) |
                                     (oversampling_second_sample & rx_synchronized_input)) == 1'b1
                                     && !stop_error_for_frame) begin
                                    rx_data <= received_data_buffer;
                                    rx_valid <= 1'b1;
                                    parity_error <= parity_error_for_frame;
                                end
                                else begin
                                    // reject the frame if a stop bit was invalid
                                    framing_error <= 1'b1;
                                end

                                oversample_cycle_index <= '0;
                                state <= IDLE;
                            end
                        end
                        else begin
                            oversample_cycle_index <= oversample_cycle_index + 1'b1;
                        end
                    end
                end

                default: begin
                    // return to idle if state is invalid
                    state <= IDLE;
                end

            endcase
        end
    end

endmodule
