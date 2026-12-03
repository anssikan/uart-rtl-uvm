
class uart_apb_sequencer extends uvm_sequencer #(uart_apb_transaction);

    `uvm_component_utils(uart_apb_sequencer)

    // constructor
    function new(string name = "uart_apb_sequencer", uvm_component parent = null);
        super.new(name, parent);
    endfunction

endclass
