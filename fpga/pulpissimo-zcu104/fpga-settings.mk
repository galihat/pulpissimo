export BOARD=zcu104
export XILINX_PART=xczu7ev-ffvc1156-2-e
export XILINX_BOARD=xilinx.com:zcu104:part0:1.1
export FC_CLK_PERIOD_NS=50
export PER_CLK_PERIOD_NS=44.2886   # 22.5792 MHz = MCLK I2S = 512 x 44.1 kHz (dulu 100 = 10 MHz)
export SLOW_CLK_PERIOD_NS=30517
#Must also change the localparam 'L2_BANK_SIZE' in pulp_soc.sv accordingly
export INTERLEAVED_BANK_SIZE=28672
#Must also change the localparam 'L2_BANK_SIZE_PRI' in pulp_soc.sv accordingly
export PRIVATE_BANK_SIZE=8192
$(info Setting environment variables for $(BOARD) board)

