
class uart_serial_sequencer extends uvm_sequencer #(uart_serial_transaction);

    `uvm_component_utils(uart_serial_sequencer)

    // constructor
    function new(string name = "uart_serial_sequencer", uvm_component parent = null);
        super.new(name, parent);
    endfunction

endclass
