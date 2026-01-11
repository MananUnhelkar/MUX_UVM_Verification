//DESIGN...
interface intf(input clk, rst);
  
  logic [3:0] ip1;
  logic [3:0] ip2;
  logic  sel;
  logic [3:0] op;
  
  clocking cb @(posedge clk);
    default input #(1) output #(1);
    input op;
    output ip1,ip2,sel;
  endclocking
  
  modport DUT(input clk,rst,ip1,ip2,sel, output op);
  modport TB(input clk,rst,op, output ip1,ip2,sel);
endinterface

module mux(intf vif);
   always @(*) begin
    if (vif.rst) begin
      vif.op = 4'b0;
    end
    else begin
      vif.op=vif.sel?vif.ip2:vif.ip1;
    end
  end
endmodule

//TESTBENCH...
/*2*1 mux verification is done using UVM in this i have use analysis fifo as TLM which is used to do broadcasting 

-- we have to set interface in tb module with config db and will get it wherever we need it.
-- in transaction class I have used do_copy and do_print method instead of using filed macros.
-- sequence will randomize the value of packet inside start_item() and finish_item().
-- function of driver is to to get packet from sequencer and drive it to DUT via interface in driver we have to get interface via config db, p2p conversiton is done in drive inside seq_item_port.get_next_item and seq_item_port.item_done()
-- monitor will get the pins from dut via interface and send it to scoreboard, we have to set interface in this via config db. I have set the analyisi port in monitor to transfer the packet it will send the packet with write method eg. analysis_fifo.write()
--scoreboard will get the packet with get method .get and peform the do_copy method.
-- in agent we have to connect sequence and driver.
-- in envrionment we have to declare agent and scoreboard and made connection between them.
-- in test we have to start all the components.

---IMP--- Object do not have phases we have to do operation in task, while component have phases */

`include "uvm_macros.svh"
import uvm_pkg ::*;

class transaction extends uvm_sequence_item;
  `uvm_object_utils(transaction)
  rand bit [3:0]ip1;
  rand bit [3:0]ip2;
  rand bit [3:0]sel;
  bit [3:0]op;
  
  function new(string name="transaction");
    super.new(name);
  endfunction
  
  function void do_copy(uvm_object rhs);
    transaction trans;
    super.do_copy(rhs);
    $cast(trans, rhs);
    this.ip1=trans.ip1;
    this.ip2=trans.ip2;
    this.sel=trans.sel;
    this.op=trans.op;
  endfunction 
  
  function void do_print(uvm_printer printer);
    super.do_print(printer);
    printer.print_field_int ("ip1",ip1,4,UVM_DEC);
    printer.print_field_int ("ip2",ip2,4,UVM_DEC);
    printer.print_field_int ("sel",sel,1,UVM_DEC);
    printer.print_field_int ("op",op,4,UVM_DEC);
  endfunction 
endclass

class my_sequence extends uvm_sequence #(transaction);
  `uvm_object_utils(my_sequence)
  transaction t_h;
  function new(string name="my_sequence");
    super.new(name);
  endfunction 
  
  task body();
    repeat (5)begin
      t_h=transaction::type_id::create("t_h");
      start_item(t_h);
      void'(t_h.randomize());
      finish_item(t_h);
    end
  endtask
endclass

class sequencer extends uvm_sequencer #(transaction);
  `uvm_component_utils(sequencer)
  function new(string name="sequencer", uvm_component parent=null);
    super.new(name, parent);
  endfunction
endclass

class driver extends uvm_driver #(transaction);
  `uvm_component_utils(driver)
  transaction t_h;
  virtual intf vif;
  funcdtion new(string name="driver", uvm_component parent=null);
    super.new(name,parent);
  endfunction
  
  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    t_h=transaction::type_id::create("t_h");
    if (!uvm_config_db #(virtual intf):: get(this,".","vif",vif)) begin
      `uvm_error("Driver","interface is not set")
    end
  endfunction
  
  task run_phase(uvm_phase phase);
    super.run_phase(phase);  
    forever begin
      @(vif.cb);
      seq_item_port.get_next_item(t_h);
      vif.cb.ip1<=t_h.ip1;
      vif.cb.ip2<=t_h.ip2;
      vif.cb.sel<=t_h.sel;
      seq_item_port.item_done();
    en
  endtask
endclass

class monitor extends uvm_monitor;
  `uvm_component_utils(monitor)
  transaction t_h;
  virtual intf vif;
  uvm_analysis_port #(transaction) analysis_fifo;
  function new(string name="monitor", uvm_component parent=null);
    super.new(name, parent);
  endfunction
  
  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
     analysis_fifo=new("analysis_fifo",this);
    if (!uvm_config_db #(virtual intf):: get(this,".","vif",vif))begin
      `uvm_error("Monitor","interface is not set")
    end
  endfunction
  
  task run_phase(uvm_phase phase);
    super.run_phase(phase);
    forever begin
      @(posedge vif.clk)
      t_h=transaction::type_id::create("t_h");
      t_h.ip1=vif.ip1;
      t_h.ip2=vif.ip2;
      t_h.sel=vif.sel;
      t_h.op=vif.op;
      analysis_fifo.write(t_h);
    end
  endtask
endclass

class agent extends uvm_agent;
  `uvm_component_utils(agent)
  sequencer sqr_h;
  driver d_h;
  monitor m_h;
  
  function new(string name="agent",uvm_component parent=null);
    super.new(name,parent);
  endfunction
  
  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    sqr_h=sequencer::type_id::create("sqr_h",this);
    d_h=driver::type_id::create("d_h",this);
    m_h=monitor::type_id::create("m_h",this);
  endfunction
  
  function void connect_phase(uvm_phase phase);
    super.connect_phase(phase);
    d_h.seq_item_port.connect(sqr_h.seq_item_export);
  endfunction
endclass


class scoreboard extends uvm_scoreboard;
  `uvm_component_utils(scoreboard)
  uvm_tlm_analysis_fifo #(transaction) tlm_fifo;
  transaction t_h;
  transaction ref_copy;
  bit [3:0]ref_model;
  
  function new(string name="scoreboard", uvm_component parent=null);
    super.new(name,parent);
  endfunction
  
  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    tlm_fifo=new("tlm_fifo",this);
    //t_h=transaction::type_id::create("t_h");
  endfunction
  
  task run_phase(uvm_phase phase);
    super.run_phase(phase);
    forever begin
      tlm_fifo.get(t_h);
      ref_copy=transaction::type_id::create("ref_copy",this);
      ref_copy.copy(t_h);
      ref_model= ref_copy.sel?ref_copy.ip2:ref_copy.ip1;
      if(ref_copy.op !== ref_model)begin
        `uvm_info("DUT","MISMATCHED",UVM_LOW)
        t_h.print();
      end
      else begin
        `uvm_info("DUT","MATCHED",UVM_LOW)
        t_h.print();
      end
    end
  endtask
endclass

class environment extends uvm_env;
  `uvm_component_utils(environment)
  agent a_h;
  scoreboard scb_h;
  
  function new(string name="environment", uvm_component parent=null);
    super.new(name,parent);
  endfunction
  
  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    scb_h=scoreboard::type_id::create("scb_h",this);
    a_h=agent::type_id::create("a_h",this);
  endfunction
  
  function void connect_phase(uvm_phase phase);
    super.connect_phase(phase);
    a_h.m_h.analysis_fifo.connect(scb_h.tlm_fifo.analysis_export);
  endfunction 
endclass

class test extends uvm_test;
  `uvm_component_utils(test)
  my_sequence seq_h;
  environment env_h;
  
  function new(string name="test",uvm_component parent=null);
    super.new(name,parent);
  endfunction
  
  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    seq_h=my_sequence::type_id::create("seq_h",this);
    env_h=environment::type_id::create("env_h",this);
  endfunction
  
  task run_phase(uvm_phase phase);
    super.run_phase(phase);
    phase.raise_objection(this);
    seq_h.start(env_h.a_h.sqr_h);
    #20;
    phase.drop_objection(this);
  endtask
endclass

module tb;
  bit clk,rst;
  always #5 clk=~clk;
  test t1;
  
  intf vif(clk,rst);
  mux dut_inst (.vif(vif));
  initial begin
    uvm_config_db #(virtual intf) ::set(null,"*","vif",vif);
    t1=new();
    run_test();
  end
endmodule
  
