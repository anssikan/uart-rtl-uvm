module uart_fifo #(
    parameter int unsigned DATA_WIDTH = 8,
    parameter int unsigned DEPTH = 4
) (
    input logic clk,
    input logic rst_n,

    input logic [DATA_WIDTH-1:0] write_data,
    input logic write_valid,
    output logic write_ready,

    output logic [DATA_WIDTH-1:0] read_data,
    output logic read_valid,
    input logic read_ready
);

    timeunit 1ns; timeprecision 1ps;

    // pointer and count widths
    localparam int unsigned POINTER_WIDTH = (DEPTH > 1) ? $clog2(DEPTH) : 1;
    localparam int unsigned COUNT_WIDTH = $clog2(DEPTH + 1);

    // stored entries
    logic [DATA_WIDTH-1:0] memory [0:DEPTH-1];

    // pointers and entry count
    logic [POINTER_WIDTH-1:0] write_pointer;
    logic [POINTER_WIDTH-1:0] read_pointer;
    logic [COUNT_WIDTH-1:0] entry_count;

    // ------------------------------------------------------------
    // fifo output signals

    // data is available when the FIFO is not empty
    assign read_valid = (entry_count != '0);

    // accept writes when there is space or a read frees space
    always_comb begin
        if (entry_count < COUNT_WIDTH'(DEPTH))
            write_ready = 1'b1;
        else if (read_valid && read_ready)
            write_ready = 1'b1;
        else
            write_ready = 1'b0;

        // show the oldest entry, or zero when empty
        if (read_valid)
            read_data = memory[read_pointer];
        else
            read_data = '0;
    end

    // ------------------------------------------------------------
    // fifo storage and pointer updates

    always_ff @(posedge clk or negedge rst_n) begin

        if (!rst_n) begin
            write_pointer <= '0;
            read_pointer <= '0;
            entry_count <= '0;
        end
        else begin

            // store new data and advance write pointer
            if (write_valid && write_ready) begin
                memory[write_pointer] <= write_data;

                if (write_pointer == POINTER_WIDTH'(DEPTH - 1))
                    write_pointer <= '0;
                else
                    write_pointer <= write_pointer + 1'b1;
            end

            // advance read pointer when data is read
            if (read_valid && read_ready) begin
                if (read_pointer == POINTER_WIDTH'(DEPTH - 1))
                    read_pointer <= '0;
                else
                    read_pointer <= read_pointer + 1'b1;
            end

            // change the count only when writing or reading, but not if both
            if ((write_valid && write_ready) && !(read_valid && read_ready))
                entry_count <= entry_count + 1'b1;
            else if ((read_valid && read_ready) && !(write_valid && write_ready))
                entry_count <= entry_count - 1'b1;
        end
    end

endmodule
