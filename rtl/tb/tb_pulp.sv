// Copyright 2018 ETH Zurich and University of Bologna.
// Copyright and related rights are licensed under the Solderpad Hardware
// License, Version 0.51 (the "License"); you may not use this file except in
// compliance with the License.  You may obtain a copy of the License at
// http://solderpad.org/licenses/SHL-0.51. Unless required by applicable law
// or agreed to in writing, software, hardware and materials distributed under
// this License is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
// CONDITIONS OF ANY KIND, either express or implied. See the License for the
// specific language governing permissions and limitations under the License.

/*
 * tb_pulp.sv
 * Francesco Conti <fconti@iis.ee.ethz.ch>
 * Antonio Pullini <pullinia@iis.ee.ethz.ch>
 * Igor Loi <igor.loi@unibo.it>
 * Robert Balas <balasr@iis.ee.ethz.ch>
 */

// timeunit 1ps;
// timeprecision 1ps;

`define EXIT_SUCCESS  0
`define EXIT_FAIL     1
`define EXIT_ERROR   -1
//`define USE_DPI      1


module tb_pulp;

   parameter CONFIG_FILE = "NONE";

   /* simulation platform parameters */

   // Choose your core: 0 for RISCY, 1 for ZERORISCY
   parameter CORE_TYPE            = 0;
   // if RISCY is instantiated (CORE_TYPE == 0), RISCY_FPU enables the FPU
   parameter RISCY_FPU            = 1;

   // the following parameters can activate instantiation of the verification IPs for SPI, I2C and I2s
   // see the instructions in rtl/vip/{i2c_eeprom,i2s,spi_flash} to download the verification IPs
   parameter  USE_S25FS256S_MODEL = 0;
   parameter  USE_24FC1025_MODEL  = 0;
   parameter  USE_I2S_MODEL       = 0;
   parameter  USE_I2S_ADC_MODEL   = 1;   // model ADC ala UJI_MCLK_I2S -> pad_i2s0_sdi (SD0)

   // period of the external reference clock (32.769kHz)
   parameter  REF_CLK_PERIOD = 30517ns;

   // how L2 is loaded. valid values are "JTAG" or "STANDALONE", the latter works only when USE_S25FS256S_MODEL is 1
   parameter  LOAD_L2 = "JTAG";

   // enable DPI-based JTAG
   parameter  ENABLE_DPI = 0;

   // enable DPI-based peripherals
   parameter  ENABLE_DEV_DPI = 0;

   // enable DPI-based custom debug bridge
   parameter  ENABLE_EXTERNAL_DRIVER = 0;

   // enable DPI-based openocd debug bridge
   parameter ENABLE_OPENOCD = 0;

   // enable Debug Module Tests
   parameter ENABLE_DM_TESTS = 0;

   // use the pulp tap to access the bus
   parameter USE_PULP_BUS_ACCESS = 1;

   // UART baud rate in bps
   parameter  BAUDRATE = 625000;

   // use frequency-locked loop to generate internal clock
   parameter  USE_FLL = 1;

   // use camera verification IP
   parameter  USE_SDVT_CPI = 0;

   // files to be used to load the I2S verification IP, if instantiated
   parameter  I2S_FILENAME_0 = "i2s_buffer_0.hex";
   parameter  I2S_FILENAME_1 = "i2s_buffer_1.hex";
   parameter  I2S_FILENAME_2 = "i2s_buffer_2.hex";
   parameter  I2S_FILENAME_3 = "i2s_buffer_3.hex";

   // for PULPissimo, 1 core
   parameter NB_CORES = 1;

   // SPI standards, do not change
   parameter logic[1:0] SPI_STD     = 2'b00;
   parameter logic[1:0] SPI_QUAD_TX = 2'b01;
   parameter logic[1:0] SPI_QUAD_RX = 2'b10;

   // JTAG mux configuration, do not change
   parameter logic[1:0] JTAG_DPI    = 2'b01;
   parameter logic[1:0] JTAG_BRIDGE = 2'b10;

   // contains the program code
   string stimuli_file;

   /* simulation variables & flags */
   logic                 uart_tb_rx_en = 1'b0;
   logic                 uart_vip_rx_en = 1'b0;
   string                uart_drv_mon_sel = "TB";

   int                   num_stim;
   logic [95:0]          stimuli  [100000:0];                // array for the stimulus vectors

   logic [1:0]           jtag_mux = 2'b00;

   logic                 dev_dpi_en = 0;

   logic [255:0][31:0]   jtag_data;


   int                   exit_status = `EXIT_ERROR; // modelsim exit code, will be overwritten when successfull

   jtag_pkg::test_mode_if_t   test_mode_if = new;
   jtag_pkg::debug_mode_if_t  debug_mode_if = new;
   pulp_tap_pkg::pulp_tap_if_soc_t pulp_tap = new;

   /* system wires */
   // the w_/s_ prefixes are used to mean wire/tri-type and logic-type (respectively)

   logic                 s_rst_n = 1'b0;
   logic                 s_rst_dpi_n;
   wire                  w_rst_n;

   logic                 s_clk_ref;
   wire                  w_clk_ref;

   tri                   w_spi_master_sdio0;
   tri                   w_spi_master_sdio1;
   tri                   w_spi_master_sdio2;
   tri                   w_spi_master_sdio3;
   tri                   w_spi_master_csn0;
   tri                   w_spi_master_csn1;
   tri                   w_spi_master_sck;

   tri                   w_sdio_data0;

   wire                  w_i2c0_scl;
   wire                  w_i2c0_sda;

   tri                   w_i2c1_scl;
   tri                   w_i2c1_sda;

   logic [1:0]           s_padmode_spi_master = SPI_STD;

   tri                   w_uart_rx;
   tri                   w_uart_tx;

   wire                  w_cam_pclk;
   wire [7:0]            w_cam_data;
   wire                  w_cam_hsync;
   wire                  w_cam_vsync;

   // I2S 0
   wire                  w_i2s0_sck;
   wire                  w_i2s0_ws;
   wire                  w_i2s0_sdi;
   // I2S 1
   wire                  w_i2s1_sdi;
   // I2S TX -> DAC (Pmod I2S2 baris atas), lewat pad_sdio_data0..3 (Langkah 2)
   //   w_sdio_data0 = MCLK DAC, w_dac_ws = LRCK, w_dac_sck = SCLK, w_dac_sd = SDIN
   wire                  w_dac_ws;
   wire                  w_dac_sck;
   wire                  w_dac_sd;

   wire                  w_i2s_sck;
   wire                  w_i2s_ws;
   wire           [7:0]  w_i2s_data;

   wire                  w_trstn;
   wire                  w_tck;
   wire                  w_tdi;
   wire                  w_tms;
   wire                  w_tdo;

   logic                 s_vpi_trstn;
   logic                 s_vpi_tck;
   logic                 s_vpi_tdi;
   logic                 s_vpi_tms;

   wire                  w_bridge_trstn;
   wire                  w_bridge_tdo;
   wire                  w_bridge_tck;
   wire                  w_bridge_tdi;
   wire                  w_bridge_tms;

   logic                 s_trstn = 1'b0;
   logic                 s_tck   = 1'b0;
   logic                 s_tdi   = 1'b0;
   logic                 s_tms   = 1'b0;
   logic                 s_tdo;

   // jtag openocd bridge signals
   logic                sim_jtag_tck;
   logic                sim_jtag_tms;
   logic                sim_jtag_tdi;
   logic                sim_jtag_trstn;
   logic                sim_jtag_tdo;
   logic [31:0]         sim_jtag_exit;
   logic                sim_jtag_enable;

   // tmp signals for assignment to wires
   logic                tmp_rst_n;
   logic                tmp_clk_ref;
   logic                tmp_trstn;
   logic                tmp_tck;
   logic                tmp_tdi;
   logic                tmp_tms;
   logic                tmp_tdo;
   logic                tmp_bridge_tdo;



   wire w_master_i2s_sck;
   wire w_master_i2s_ws ;

   wire w_bootsel;
   logic s_bootsel;


   logic [8:0] jtag_conf_reg, jtag_conf_rego; //22bits but actually only the last 9bits are used


   `ifdef USE_DPI
   generate
      if (CONFIG_FILE != "NONE") begin

         CTRL     ctrl();
         JTAG     jtag();
         UART     uart();
         CPI      cpi();

         QSPI     qspi_0  ();
         QSPI_CS  qspi_0_csn [0:1]  ();

         GPIO     gpio_22();

         assign s_rst_dpi_n   = ~ctrl.reset;

         assign w_bridge_tck   = jtag.tck;
         assign w_bridge_tdi   = jtag.tdi;
         assign w_bridge_tms   = jtag.tms;
         assign w_bridge_trstn = jtag.trst;
         assign jtag.tdo       = w_bridge_tdo;

         assign w_uart_tx      = uart.tx;
         assign uart.rx        = w_uart_rx;

         assign w_spi_master_sdio0 = qspi_0.data_0_out;
         assign qspi_0.data_0_in = w_spi_master_sdio0;
         assign w_spi_master_sdio1 = qspi_0.data_1_out;
         assign qspi_0.data_1_in = w_spi_master_sdio1;
         assign w_spi_master_sdio2 = qspi_0.data_2_out;
         assign qspi_0.data_2_in = w_spi_master_sdio2;
         assign w_spi_master_sdio3 = qspi_0.data_3_out;
         assign qspi_0.data_3_in = w_spi_master_sdio3;
         assign qspi_0.sck = w_spi_master_sck;
         assign qspi_0_csn[0].csn = w_spi_master_csn0;
         assign qspi_0_csn[1].csn = w_spi_master_csn1;
         assign w_cam_pclk = cpi.pclk;
         assign w_cam_hsync = cpi.href;
         assign w_cam_vsync = cpi.vsync;
         assign w_cam_data[0] = cpi.data[0];
         assign w_cam_data[1] = cpi.data[1];
         assign w_cam_data[2] = cpi.data[2];
         assign w_cam_data[3] = cpi.data[3];
         assign w_cam_data[4] = cpi.data[4];
         assign w_cam_data[5] = cpi.data[5];
         assign w_cam_data[6] = cpi.data[6];
         assign w_cam_data[7] = cpi.data[7];

         assign w_sdio_data0  = gpio_22.data_out;


         initial
         begin

            automatic tb_driver::tb_driver i_tb_driver = new;

            qspi_0.data_0_out = 'bz;
            qspi_0.data_1_out = 'bz;
            qspi_0.data_2_out = 'bz;
            qspi_0.data_3_out = 'bz;

            i_tb_driver.register_qspim_itf(0, qspi_0, qspi_0_csn);
            i_tb_driver.register_uart_itf(0, uart);
            i_tb_driver.register_jtag_itf(0, jtag);
            i_tb_driver.register_cpi_itf(0, cpi);
            i_tb_driver.register_ctrl_itf(0, ctrl);
            i_tb_driver.register_gpio_itf(22, gpio_22);
            i_tb_driver.build_from_json(CONFIG_FILE);

         end

      end

   endgenerate
   `endif



   pullup sda0_pullup_i (w_i2c0_sda);
   pullup scl0_pullup_i (w_i2c0_scl);

   pullup sda1_pullup_i (w_i2c1_sda);
   pullup scl1_pullup_i (w_i2c1_scl);

   always_comb begin
      sim_jtag_enable = 1'b0;

      if (ENABLE_EXTERNAL_DRIVER) begin
         tmp_rst_n      = s_rst_dpi_n;
         tmp_clk_ref    = s_clk_ref;
         tmp_trstn      = w_bridge_trstn;
         tmp_tck        = w_bridge_tck;
         tmp_tdi        = w_bridge_tdi;
         tmp_tms        = w_bridge_tms;
         tmp_tdo        = w_tdo;
         tmp_bridge_tdo = w_tdo;

      end else if (ENABLE_OPENOCD) begin
         tmp_rst_n         = s_rst_n;
         tmp_clk_ref       = s_clk_ref;
         tmp_trstn         = sim_jtag_trstn;
         tmp_tck           = sim_jtag_tck;
         tmp_tdi           = sim_jtag_tdi;
         tmp_tms           = sim_jtag_tms;
         tmp_tdo           = w_tdo;
         tmp_bridge_tdo    = w_tdo;
         sim_jtag_enable = 1'b1;

      end else begin
         tmp_rst_n      = s_rst_n;
         tmp_clk_ref    = s_clk_ref;

         tmp_trstn      = s_trstn;
         tmp_tck        = s_tck;
         tmp_tdi        = s_tdi;
         tmp_tms        = s_tms;
         tmp_tdo        = w_tdo;
         tmp_bridge_tdo = w_tdo;

      end
   end

    assign w_rst_n      = tmp_rst_n;
    assign w_clk_ref    = tmp_clk_ref;
    assign s_cam_valid  = 1'b0;
    assign w_trstn      = tmp_trstn;
    assign w_tck        = tmp_tck;
    assign w_tdi        = tmp_tdi;
    assign w_tms        = tmp_tms;
    assign s_tdo        = tmp_tdo;
    assign w_bridge_tdo = tmp_bridge_tdo;
    assign sim_jtag_tdo = tmp_tdo;


   if (CONFIG_FILE == "NONE") begin
      assign w_uart_tx = w_uart_rx;
   end

   // TODO: this should be set depending on the desired boot mode (JTAG, FLASH)
   assign w_bootsel = s_bootsel;

   /* JTAG DPI-based verification IP */
   generate
      if(ENABLE_DPI == 1) begin
         jtag_dpi #(
            .TIMEOUT_COUNT ( 6'h2 )
         ) i_jtag (
            .clk_i    ( w_clk_ref          ),
            .enable_i ( jtag_mux == JTAG_DPI ),
            .tms_o    ( s_vpi_tms    ),
            .tck_o    ( s_vpi_tck    ),
            .trst_o   ( s_vpi_trstn  ),
            .tdi_o    ( s_vpi_tdi    ),
            .tdo_i    ( s_tdo        )
         );
      end
   endgenerate

   /* SPI flash model (not open-source, from Spansion) */
   generate
      if(USE_S25FS256S_MODEL == 1) begin
         s25fs256s #(
            .TimingModel   ( "S25FS256SAGMFI000_F_30pF" ),
            .mem_file_name ( "slm_files/flash_stim.slm" ),
            .UserPreload   (1)
         ) i_spi_flash_csn0 (
            .SI       ( w_spi_master_sdio0 ),
            .SO       ( w_spi_master_sdio1 ),
            .SCK      ( w_spi_master_sck   ),
            .CSNeg    ( w_spi_master_csn0  ),
            .WPNeg    ( w_spi_master_sdio2 ),
            .RESETNeg ( w_spi_master_sdio3 )
         );
      end
      else begin
         assign w_spi_master_sdio1 = 'z;
      end
   endgenerate

   if (CONFIG_FILE == "NONE") begin
      /* UART receiver */
      uart_tb_rx #(
         .BAUD_RATE ( BAUDRATE   ),
         .PARITY_EN ( 0          )
      ) i_rx_mod (
         .rx        ( w_uart_rx       ),
         .rx_en     ( uart_tb_rx_en ),
         .word_done (               )
      );
   end

   /* I2C memory models */
   if (USE_24FC1025_MODEL == 1) begin
      M24FC1025 i_i2c_mem_0 (
         .A0    ( 1'b0       ),
         .A1    ( 1'b0       ),
         .A2    ( 1'b1       ),
         .WP    ( 1'b0       ),
         .SDA   ( w_i2c0_sda ),
         .SCL   ( w_i2c0_scl ),
         .RESET ( 1'b0       )
      );
      M24FC1025 i_i2c_mem_1 (
         .A0    ( 1'b1       ),
         .A1    ( 1'b0       ),
         .A2    ( 1'b1       ),
         .WP    ( 1'b0       ),
         .SDA   ( w_i2c0_sda ),
         .SCL   ( w_i2c0_scl ),
         .RESET ( 1'b0       )
      );
   end

   if (!ENABLE_DEV_DPI && CONFIG_FILE == "NONE") begin

      /* CPI verification IP */
      if (!USE_SDVT_CPI) begin
         cam_vip #(
            .HRES       ( 320 ),
            .VRES       ( 240 )
         ) i_cam_vip (
            .cam_pclk_o  ( w_cam_pclk  ),
            .cam_vsync_o ( w_cam_vsync ),
            .cam_href_o  ( w_cam_hsync ),
            .cam_data_o  ( w_cam_data  )
         );
      end

      /* I2S verification IPs */
      if(USE_I2S_MODEL) begin
         i2s_vip #(
            .I2S_CHAN ( 0              ),
            .FILENAME ( I2S_FILENAME_0 )
         ) i_i2s_vip_ch0 (
            .A0     ( 1'b0          ),
            .A1     ( 1'b1          ),
            .SDA    ( w_i2c0_sda    ),
            .SCL    ( w_i2c0_scl    ),
            .sck_i  ( w_i2s_sck     ),
            .ws_i   ( w_i2s_ws      ),
            .data_o ( w_i2s_data[0] ),
            .sck_o  (               ),
            .ws_o   (               )
         );

         i2s_vip #(
            .I2S_CHAN ( 1              ),
            .FILENAME ( I2S_FILENAME_1 )
         )
         i_i2s_vip_ch1 (
            .A0     ( 1'b1          ),
            .A1     ( 1'b1          ),
            .SDA    ( w_i2c0_sda    ),
            .SCL    ( w_i2c0_scl    ),
            .sck_i  ( w_i2s_sck     ),
            .ws_i   ( w_i2s_ws      ),
            .data_o ( w_i2s_data[1] ),
            .sck_o  (               ),
            .ws_o   (               )
         );

         i2s_vip #(
            .I2S_CHAN ( 2              ),
            .FILENAME ( I2S_FILENAME_2 )
         ) i_i2s_CAM_MASTER_SLAVE (
            .A0     ( 1'b0              ),
            .A1     ( 1'b0              ),
            .SDA    ( w_i2c0_sda        ),
            .SCL    ( w_i2c0_scl        ),
            .sck_i  ( w_i2s_sck         ),
            .ws_i   ( w_i2s_ws          ),
            .data_o ( s_master_i2s_sdi0 ),
            .sck_o  ( w_master_i2s_sck  ),
            .ws_o   ( w_master_i2s_ws   )
         );

         i2s_vip #(
            .I2S_CHAN ( 3              ),
            .FILENAME ( I2S_FILENAME_3 )
         )
         i_i2s_CAM_SLAVE
            (
               .A0     ( 1'b1             ),
               .A1     ( 1'b0             ),
               .SDA    ( w_i2c0_sda       ),
               .SCL    ( w_i2c0_scl       ),
               .sck_i  ( s_slave_i2s_sck  ),
               .ws_i   ( s_slave_i2s_ws   ),
               .data_o ( s_slave_i2s_sdi1 ),
               .sck_o  (                  ),
               .ws_o   (                  )
            );
      end

   end

   // ------------------------------------------------------------------
   // Model ADC (CS5343/INMP441, mode slave), mengikuti tb_i2s_echo_top.sv
   // di UJI_MCLK_I2S. SCK/WS berasal dari PULP (pad_i2s0_sck/ws), data
   // dikirim ke pad_i2s0_sdi (SD0):
   //   24 bit rata kiri dalam slot 32 bit, bergantian
   //     WS=0 (kiri)  -> 24'h000123
   //     WS=1 (kanan) -> 24'h000ABC
   //   MSB keluar 1 SCK setelah WS berubah, data diubah di falling edge SCK.
   // ------------------------------------------------------------------
   if (USE_I2S_ADC_MODEL) begin : g_i2s_adc_model
      localparam int          SLOT   = 32;
      localparam logic [23:0] DATA_L = 24'h000123;
      localparam logic [23:0] DATA_R = 24'h000ABC;

      logic [SLOT-1:0] src_sr = '0;
      logic            ws_p   = 1'b0;
      logic            ws_pp  = 1'b0;
      logic            adc_sd = 1'b0;

      always @(posedge w_i2s0_sck) begin
         ws_pp <= ws_p;
         ws_p  <= w_i2s0_ws;
      end

      always @(negedge w_i2s0_sck) begin
         if (ws_p !== ws_pp)                      // WS berubah 1 SCK lalu -> word baru
            src_sr = (ws_p == 1'b0) ? {DATA_L, 8'h00} : {DATA_R, 8'h00};
         else
            src_sr = {src_sr[SLOT-2:0], 1'b0};
         adc_sd <= src_sr[SLOT-1];
      end

      assign w_i2s0_sdi = adc_sd;
   end

   // ------------------------------------------------------------------
   // Monitor + checker MCLK (Langkah 1)
   // MCLK keluar lewat pad_i2s1_sdi (lihat pad_control.sv), sumbernya
   // periph_clk_i uDMA I2S = clock yang sama dengan divider SCK/WS.
   // Yang diperiksa:
   //   (a) MCLK per periode SCK konstan       (= 2*(clk_div+1), mis. 8)
   //   (b) MCLK per periode WS  = MCLK_PER_WS_EXP (default 512 -> CS5343)
   //   (c) setiap transisi SCK jatuh di edge naik MCLK (bukti sefase)
   // Ringkasan dicetak di akhir simulasi (sebelum $stop) oleh
   // i2s_mclk_report(); kalau ada error, exit_status dijadikan FAIL.
   // ------------------------------------------------------------------
   localparam bit USE_I2S_MCLK_CHECK = 1;
   localparam int MCLK_PER_WS_EXP    = 512; // 0 = rasio MCLK/WS tidak dicek ketat
   localparam int MCLK_SKIP_FRAMES   = 2;   // frame WS awal yang diabaikan (start-up)
   localparam int MCLK_MAX_ERR_PRINT = 10;  // batas pesan error yang dicetak

   wire       w_i2s_mclk = w_i2s1_sdi;

   longint    mclk_cnt          = 0;   // jumlah edge naik MCLK
   realtime   mclk_t_pos        = 0;   // waktu edge naik MCLK terakhir
   realtime   mclk_period       = 0;   // periode MCLK terakhir

   realtime   sck_t_rise        = 0;
   realtime   sck_period_nom    = 0;
   longint    sck_mclk_at_rise  = 0;
   bit        sck_sync          = 0;   // 1 = SCK berjalan kontinu
   int        mclk_per_sck_ref  = -1;  // referensi MCLK/SCK
   int        sck_cnt_in_ws     = 0;

   longint    ws_mclk_at_rise   = -1;
   realtime   ws_t_rise         = 0;     // waktu WS naik terakhir (deteksi clock berhenti)
   int        ws_frames         = 0;
   int        mclk_per_ws_last  = -1;
   int        sck_per_ws_last   = -1;

   int        mclk_n_sck_chk    = 0, mclk_err_sck   = 0;
   int        mclk_n_ws_chk     = 0, mclk_err_ws    = 0;
   int        mclk_n_phase_chk  = 0, mclk_err_phase = 0;

   function automatic bit mclk_print_err(int n_err);
      return (n_err <= MCLK_MAX_ERR_PRINT);
   endfunction

   // (0) hitung MCLK
   always @(posedge w_i2s_mclk) begin
      if (USE_I2S_MCLK_CHECK) begin
         if (mclk_t_pos > 0) mclk_period = $realtime - mclk_t_pos;
         mclk_t_pos = $realtime;
         mclk_cnt++;
      end
   end

   // (a) MCLK per periode SCK
   always @(posedge w_i2s0_sck) begin
      if (USE_I2S_MCLK_CHECK) begin
         automatic realtime t  = $realtime;
         automatic int      n  = int'(mclk_cnt - sck_mclk_at_rise);
         if (sck_t_rise > 0) begin
            automatic realtime dt = t - sck_t_rise;
            if (sck_period_nom > 0 && dt > 4*sck_period_nom) begin
               // SCK sempat berhenti (i2s_stop / rekonfigurasi) -> sinkron ulang
               sck_sync         = 0;
               mclk_per_sck_ref = -1;
               ws_mclk_at_rise  = -1;
               ws_frames        = 0;
            end else begin
               if (sck_sync && ws_frames >= MCLK_SKIP_FRAMES) begin
                  mclk_n_sck_chk++;
                  if (mclk_per_sck_ref < 0)
                     mclk_per_sck_ref = n;
                  else if (n != mclk_per_sck_ref) begin
                     mclk_err_sck++;
                     if (mclk_print_err(mclk_err_sck))
                        $error("[MCLK] %t - MCLK/SCK = %0d, seharusnya %0d", t, n, mclk_per_sck_ref);
                  end
               end
               sck_sync = 1;
            end
            sck_period_nom = dt;
         end
         sck_t_rise       = t;
         sck_mclk_at_rise = mclk_cnt;
         sck_cnt_in_ws++;
      end
   end

   // (b) MCLK per periode WS (frame L+R)
   always @(posedge w_i2s0_ws) begin
      if (USE_I2S_MCLK_CHECK) begin
         // Frame > 2x normal = clock I2S sempat berhenti (i2s_stop lalu start lagi).
         // i2s_ws_gen tidak me-reset counter/WS saat berhenti, jadi frame ini dan
         // frame pertama sesudahnya terpotong/terpanjang -> tidak dinilai, hitung ulang.
         if (ws_t_rise > 0 && mclk_period > 0 && MCLK_PER_WS_EXP != 0 &&
             ($realtime - ws_t_rise) > 2.0*mclk_period*MCLK_PER_WS_EXP) begin
            ws_frames       = 0;
            ws_mclk_at_rise = -1;
         end
         ws_t_rise = $realtime;
         if (ws_mclk_at_rise >= 0 && sck_sync) begin
            automatic int n = int'(mclk_cnt - ws_mclk_at_rise);
            ws_frames++;
            if (ws_frames > MCLK_SKIP_FRAMES) begin
               mclk_n_ws_chk++;
               mclk_per_ws_last = n;
               sck_per_ws_last  = sck_cnt_in_ws;
               if (mclk_n_ws_chk == 1)
                  $display("[MCLK] %t - frame pertama: MCLK=%0.4f MHz, MCLK/SCK=%0d, SCK/WS=%0d, MCLK/WS=%0d, Fs=%0.1f Hz",
                           $realtime, 1.0e3/(mclk_period/1ns), mclk_per_sck_ref, sck_cnt_in_ws, n,
                           1.0e9/((mclk_period/1ns)*n));
               if (MCLK_PER_WS_EXP != 0 && n != MCLK_PER_WS_EXP) begin
                  mclk_err_ws++;
                  if (mclk_print_err(mclk_err_ws))
                     $error("[MCLK] %t - MCLK/WS = %0d, seharusnya %0d", $realtime, n, MCLK_PER_WS_EXP);
               end
            end
         end
         ws_mclk_at_rise = mclk_cnt;
         sck_cnt_in_ws   = 0;
      end
   end

   // (c) setiap transisi SCK harus jatuh di edge naik MCLK
   always @(w_i2s0_sck) begin
      if (USE_I2S_MCLK_CHECK && sck_sync && mclk_period > 0 &&
          ws_frames >= MCLK_SKIP_FRAMES && (w_i2s0_sck === 1'b0 || w_i2s0_sck === 1'b1)) begin
         automatic realtime d  = $realtime - mclk_t_pos;
         if (d <= 1.5*mclk_period) begin           // MCLK masih berjalan
            // jarak ke edge naik MCLK terdekat (toleransi 1/4 periode)
            automatic realtime ph = d - mclk_period*$floor(d/mclk_period + 0.5);
            mclk_n_phase_chk++;
            if (ph > mclk_period/4 || ph < -mclk_period/4) begin
               mclk_err_phase++;
               if (mclk_print_err(mclk_err_phase))
                  $error("[MCLK] %t - SCK berubah %0.3f ns dari edge naik MCLK (tidak sefase)",
                         $realtime, ph/1ns);
            end
         end
      end
   end

   function automatic void i2s_mclk_report();
      if (!USE_I2S_MCLK_CHECK) return;
      $display("[MCLK] ================ Ringkasan checker MCLK ================");
      if (mclk_cnt == 0) begin
         $display("[MCLK] PERINGATAN: tidak ada aktivitas MCLK di pad_i2s1_sdi");
         return;
      end
      $display("[MCLK] edge MCLK total     : %0d", mclk_cnt);
      $display("[MCLK] periode MCLK akhir  : %0.3f ns (%0.4f MHz)", mclk_period/1ns, 1.0e3/(mclk_period/1ns));
      $display("[MCLK] MCLK/SCK            : %0d   (cek %0d periode, error %0d)", mclk_per_sck_ref, mclk_n_sck_chk, mclk_err_sck);
      $display("[MCLK] SCK/WS              : %0d", sck_per_ws_last);
      $display("[MCLK] MCLK/WS             : %0d   (harap %0d, cek %0d frame, error %0d)",
               mclk_per_ws_last, MCLK_PER_WS_EXP, mclk_n_ws_chk, mclk_err_ws);
      if (mclk_per_ws_last > 0)
         $display("[MCLK] Fs (dari MCLK)      : %0.1f Hz", 1.0e9/((mclk_period/1ns)*mclk_per_ws_last));
      $display("[MCLK] fase SCK vs MCLK    : cek %0d transisi, error %0d", mclk_n_phase_chk, mclk_err_phase);
      if (mclk_n_ws_chk == 0)
         $display("[MCLK] PERINGATAN: belum ada frame WS lengkap yang dicek");
      if (mclk_err_sck + mclk_err_ws + mclk_err_phase > 0) begin
         $display("[MCLK] HASIL: GAGAL");
         exit_status = `EXIT_FAIL;
      end else if (mclk_n_ws_chk > 0)
         $display("[MCLK] HASIL: LULUS");
   endfunction

   // ------------------------------------------------------------------
   // Model DAC + checker TX (Langkah 2)
   // Meniru DAC (CS4344 di Pmod I2S2) seperti di UJI_MCLK_I2S: SCK/WS/MCLK
   // dari PULP (pad_sdio_data2/1/0), data diambil dari pad_sdio_data3.
   // Format I2S standar (sama dengan model ADC di atas):
   //   MSB masuk 1 SCK setelah WS berubah, data di-sample di edge naik SCK,
   //   slot 32 bit, WS=0 kiri, WS=1 kanan.
   // Program loopback mengirim lewat TX isi buffer hasil RX, jadi yang
   // diharapkan sampai di DAC adalah data model ADC:
   //   kiri  = {24'h000123, 8'h00} = 32'h00012300
   //   kanan = {24'h000ABC, 8'h00} = 32'h000ABC00
   //
   // Penilaian pakai "jendela data" (3 fase):
   //   IDLE awal  : nol = normal (TX belum mulai)
   //   DATA       : mulai di word bukan-nol pertama (harus di slot L), tepat
   //                DAC_EXP_WORDS slot berturut-turut, tiap slot harus benar:
   //                cocok / tertukar (data kanal sebelah) / salah / bolong (nol = underrun)
   //   IDLE akhir : nol = normal (TX diam), bukan-nol = "data ekstra" (data basi) -> error
   // MCLK/SCK dan MCLK/WS DAC dinilai hanya selama jendela data, supaya frame
   // terpotong saat clock nyala/mati tidak dihitung.
   // LULUS: cocok = DAC_EXP_WORDS, semua error 0, edge MCLK DAC = MCLK ADC.
   // ------------------------------------------------------------------
   localparam bit          USE_I2S_DAC_MODEL    = 1;
   localparam logic [31:0] DAC_EXP_L            = 32'h00012300;
   localparam logic [31:0] DAC_EXP_R            = 32'h000ABC00;
   localparam int          DAC_EXP_WORDS        = 16;  // = NB_ELEM di alfi/example/i2s_loopback/test.c
   localparam int          DAC_MCLK_PER_SCK_EXP = 8;   // 2*(clk_div+1), clk_div=3
   localparam int          DAC_PRINT_WORDS      = 20;  // word bukan-nol pertama yang dicetak
   localparam int          DAC_MAX_ERR_PRINT    = 10;

   wire w_dac_mclk = w_sdio_data0;

   // pengambilan bit
   logic [31:0] dac_sr        = '0;
   int          dac_bits      = 0;
   logic        dac_ws_prev   = 1'b0;
   int          dac_frames    = 0;      // jumlah transisi WS yang terlihat
   realtime     dac_t_sck     = 0;
   realtime     dac_sck_per   = 0;

   // jendela data
   int          dac_phase     = 0;      // 0 = idle awal, 1 = data, 2 = idle akhir
   int          dac_win_cnt   = 0;
   int          dac_n_words   = 0, dac_n_printed = 0;
   int          dac_idle_pre  = 0, dac_idle_post = 0;
   int          dac_n_match   = 0, dac_n_swap    = 0, dac_n_err = 0;
   int          dac_n_gap     = 0, dac_n_extra   = 0, dac_err_start = 0;

   // MCLK
   longint      dac_mclk_cnt     = 0;
   longint      dac_mclk_at_sck  = -1;
   longint      dac_mclk_at_ws   = -1;
   bit          dac_ws_prev_win  = 0;   // WS naik sebelumnya terjadi di dalam jendela data
   int          dac_mclk_per_sck = -1, dac_mclk_per_ws = -1;
   int          dac_n_sck_chk    = 0,  dac_err_sck     = 0;
   int          dac_n_ws_chk     = 0,  dac_err_ws      = 0;

   function automatic void dac_judge(logic [31:0] w, logic ch);
      automatic logic [31:0] exp   = (ch == 1'b0) ? DAC_EXP_L : DAC_EXP_R;
      automatic logic [31:0] other = (ch == 1'b0) ? DAC_EXP_R : DAC_EXP_L;
      if (w == exp)
         dac_n_match++;
      else if (w == 32'h0) begin
         dac_n_gap++;
         if (dac_n_gap <= DAC_MAX_ERR_PRINT)
            $error("[DAC] %t - slot %s kosong (nol) di tengah data = underrun", $realtime, ch ? "R" : "L");
      end else if (w == other) begin
         dac_n_swap++;
         if (dac_n_swap <= DAC_MAX_ERR_PRINT)
            $error("[DAC] %t - word 0x%08h masuk di kanal yang tertukar (slot %s)", $realtime, w, ch ? "R" : "L");
      end else begin
         dac_n_err++;
         if (dac_n_err <= DAC_MAX_ERR_PRINT)
            $error("[DAC] %t - word salah 0x%08h di slot %s, harap 0x%08h", $realtime, w, ch ? "R" : "L", exp);
      end
   endfunction

   always @(posedge w_dac_mclk) begin
      if (USE_I2S_DAC_MODEL) dac_mclk_cnt++;
   end

   always @(posedge w_dac_sck) begin
      if (USE_I2S_DAC_MODEL) begin
         automatic realtime t   = $realtime;
         automatic bit      gap = 0;
         // SCK sempat berhenti -> buang bit setengah jalan
         if (dac_t_sck > 0 && dac_sck_per > 0 && (t - dac_t_sck) > 4*dac_sck_per)
            gap = 1;
         else if (dac_t_sck > 0)
            dac_sck_per = t - dac_t_sck;
         dac_t_sck = t;
         if (gap) dac_bits = 0;

         // MCLK/SCK, hanya di dalam jendela data
         if (!gap && dac_phase == 1 && dac_mclk_at_sck >= 0) begin
            automatic int n = int'(dac_mclk_cnt - dac_mclk_at_sck);
            dac_n_sck_chk++;
            dac_mclk_per_sck = n;
            if (n != DAC_MCLK_PER_SCK_EXP) begin
               dac_err_sck++;
               if (dac_err_sck <= DAC_MAX_ERR_PRINT)
                  $error("[DAC] %t - MCLK/SCK = %0d, harap %0d", t, n, DAC_MCLK_PER_SCK_EXP);
            end
         end
         dac_mclk_at_sck = dac_mclk_cnt;

         // ambil bit
         dac_sr = {dac_sr[30:0], w_dac_sd};
         dac_bits++;
         if (w_dac_ws !== dac_ws_prev) begin
            // WS baru berubah: bit yang barusan masuk = LSB word sebelumnya
            dac_frames++;
            if (dac_bits == 32 && dac_frames > 1) begin
               automatic logic ch = dac_ws_prev;   // 0 = L, 1 = R
               dac_n_words++;
               if (dac_sr != 32'h0 && dac_n_printed < DAC_PRINT_WORDS) begin
                  dac_n_printed++;
                  $display("[DAC] %t - word %s = 0x%08h", t, ch ? "R" : "L", dac_sr);
               end
               case (dac_phase)
                  0: begin
                     if (dac_sr == 32'h0)
                        dac_idle_pre++;
                     else begin
                        dac_phase = 1;
                        $display("[DAC] %t - jendela data mulai di slot %s", t, ch ? "R" : "L");
                        if (ch != 1'b0) begin
                           dac_err_start++;
                           $error("[DAC] %t - word data pertama jatuh di slot R, harusnya slot L", t);
                        end
                        dac_judge(dac_sr, ch);
                        dac_win_cnt = 1;
                     end
                  end
                  1: begin
                     dac_judge(dac_sr, ch);
                     dac_win_cnt++;
                  end
                  default: begin
                     if (dac_sr == 32'h0)
                        dac_idle_post++;
                     else begin
                        dac_n_extra++;
                        if (dac_n_extra <= DAC_MAX_ERR_PRINT)
                           $error("[DAC] %t - data ekstra 0x%08h di slot %s setelah %0d word data (data basi?)",
                                  t, dac_sr, ch ? "R" : "L", DAC_EXP_WORDS);
                     end
                  end
               endcase
               if (dac_phase == 1 && dac_win_cnt >= DAC_EXP_WORDS) begin
                  dac_phase = 2;
                  $display("[DAC] %t - jendela data selesai (%0d slot)", t, dac_win_cnt);
               end
            end
            dac_bits    = 0;
            dac_ws_prev = w_dac_ws;
         end
      end
   end

   // MCLK/WS, hanya frame yang awal dan akhirnya di dalam jendela data
   // (WS berubah di edge turun SCK, fase jendela berubah di edge naik SCK -> tidak race)
   always @(posedge w_dac_ws) begin
      if (USE_I2S_DAC_MODEL) begin
         automatic bit in_win = (dac_phase == 1);
         if (in_win && dac_ws_prev_win && dac_mclk_at_ws >= 0) begin
            automatic int n = int'(dac_mclk_cnt - dac_mclk_at_ws);
            dac_n_ws_chk++;
            dac_mclk_per_ws = n;
            if (MCLK_PER_WS_EXP != 0 && n != MCLK_PER_WS_EXP) begin
               dac_err_ws++;
               if (dac_err_ws <= DAC_MAX_ERR_PRINT)
                  $error("[DAC] %t - MCLK/WS = %0d, harap %0d", $realtime, n, MCLK_PER_WS_EXP);
            end
         end
         dac_mclk_at_ws  = dac_mclk_cnt;
         dac_ws_prev_win = in_win;
      end
   end

   function automatic void i2s_dac_report();
      automatic int n_fail = 0;
      if (!USE_I2S_DAC_MODEL) return;
      $display("[DAC] ================ Ringkasan model DAC (TX) ================");
      $display("[DAC] slot diterima        : %0d (idle nol: %0d di awal, %0d di akhir)",
               dac_n_words, dac_idle_pre, dac_idle_post);
      if (dac_phase == 0)
         $display("[DAC] jendela data         : TIDAK ADA data sama sekali (TX tidak jalan?)");
      else
         $display("[DAC] jendela data         : %0d / %0d slot%s, mulai di slot %s",
                  dac_win_cnt, DAC_EXP_WORDS, (dac_phase == 1) ? " (BELUM LENGKAP, clock keburu mati)" : "",
                  dac_err_start ? "R (SALAH)" : "L (ok)");
      $display("[DAC] cocok                : %0d / %0d", dac_n_match, DAC_EXP_WORDS);
      $display("[DAC] tertukar kanal       : %0d", dac_n_swap);
      $display("[DAC] salah                : %0d", dac_n_err);
      $display("[DAC] bolong (underrun)    : %0d", dac_n_gap);
      $display("[DAC] data ekstra (basi)   : %0d", dac_n_extra);
      $display("[DAC] MCLK/SCK             : %0d   (harap %0d, cek %0d, error %0d)",
               dac_mclk_per_sck, DAC_MCLK_PER_SCK_EXP, dac_n_sck_chk, dac_err_sck);
      $display("[DAC] MCLK/WS              : %0d   (harap %0d, cek %0d frame, error %0d)",
               dac_mclk_per_ws, MCLK_PER_WS_EXP, dac_n_ws_chk, dac_err_ws);
      // MCLK DAC (sdio_data0) dan MCLK ADC (i2s1_sdi) satu sumber -> jumlah edge harus sama
      $display("[DAC] edge MCLK DAC / ADC  : %0d / %0d", dac_mclk_cnt, mclk_cnt);

      n_fail = dac_n_swap + dac_n_err + dac_n_gap + dac_n_extra + dac_err_start + dac_err_sck + dac_err_ws;
      if (dac_n_match != DAC_EXP_WORDS)               n_fail++;
      if (dac_n_sck_chk == 0 || dac_n_ws_chk == 0)     n_fail++;
      if (USE_I2S_MCLK_CHECK && (dac_mclk_cnt > mclk_cnt + 1 || mclk_cnt > dac_mclk_cnt + 1)) begin
         $display("[DAC] ERROR: jumlah edge MCLK DAC != MCLK ADC");
         n_fail++;
      end
      if (n_fail > 0) begin
         $display("[DAC] HASIL: GAGAL");
         exit_status = `EXIT_FAIL;
      end else
         $display("[DAC] HASIL: LULUS");
   endfunction

    // jtag calls from dpi
    SimJTAG #(
        .TICK_DELAY (1)
    )
    i_sim_jtag (
        .clock                ( w_clk_ref            ),
        .reset                ( ~s_rst_n             ),
        .enable               ( sim_jtag_enable      ),
        .init_done            ( s_rst_n              ),
        .jtag_TCK             ( sim_jtag_tck         ),
        .jtag_TMS             ( sim_jtag_tms         ),
        .jtag_TDI             ( sim_jtag_tdi         ),
        .jtag_TRSTn           ( sim_jtag_trstn       ),
        .jtag_TDO_data        ( sim_jtag_tdo         ),
        .jtag_TDO_driven      ( 1'b1                 ),
        .exit                 ( sim_jtag_exit        )
    );


   // PULPissimo chip (design under test)
   pulpissimo #(
      .CORE_TYPE ( CORE_TYPE ),
      .USE_FPU   ( RISCY_FPU )
   )
   i_dut (
      .pad_spim_sdio0     ( w_spi_master_sdio0 ),
      .pad_spim_sdio1     ( w_spi_master_sdio1 ),
      .pad_spim_sdio2     ( w_spi_master_sdio2 ),
      .pad_spim_sdio3     ( w_spi_master_sdio3 ),
      .pad_spim_csn0      ( w_spi_master_csn0  ),
      .pad_spim_csn1      ( w_spi_master_csn1  ),
      .pad_spim_sck       ( w_spi_master_sck   ),

      .pad_uart_rx        ( w_uart_tx          ),
      .pad_uart_tx        ( w_uart_rx          ),

      .pad_cam_pclk       ( w_cam_pclk         ),
      .pad_cam_hsync      ( w_cam_hsync        ),
      .pad_cam_data0      ( w_cam_data[0]      ),
      .pad_cam_data1      ( w_cam_data[1]      ),
      .pad_cam_data2      ( w_cam_data[2]      ),
      .pad_cam_data3      ( w_cam_data[3]      ),
      .pad_cam_data4      ( w_cam_data[4]      ),
      .pad_cam_data5      ( w_cam_data[5]      ),
      .pad_cam_data6      ( w_cam_data[6]      ),
      .pad_cam_data7      ( w_cam_data[7]      ),
      .pad_cam_vsync      ( w_cam_vsync        ),

      .pad_sdio_clk       (                    ),
      .pad_sdio_cmd       (                    ),
      .pad_sdio_data0     ( w_sdio_data0       ),
      .pad_sdio_data1     ( w_dac_ws           ),
      .pad_sdio_data2     ( w_dac_sck          ),
      .pad_sdio_data3     ( w_dac_sd           ),

      .pad_i2c0_sda       ( w_i2c0_sda         ),
      .pad_i2c0_scl       ( w_i2c0_scl         ),

      .pad_i2s0_sck       ( w_i2s0_sck         ),
      .pad_i2s0_ws        ( w_i2s0_ws          ),
      .pad_i2s0_sdi       ( w_i2s0_sdi         ),
      .pad_i2s1_sdi       ( w_i2s1_sdi         ),

      .pad_reset_n        ( w_rst_n            ),
      .pad_bootsel        ( w_bootsel          ),

      .pad_jtag_tck       ( w_tck              ),
      .pad_jtag_tdi       ( w_tdi              ),
      .pad_jtag_tdo       ( w_tdo              ),
      .pad_jtag_tms       ( w_tms              ),
      .pad_jtag_trst      ( w_trstn            ),

      .pad_xtal_in        ( w_clk_ref          )
   );

   tb_clk_gen #( .CLK_PERIOD(REF_CLK_PERIOD) ) i_ref_clk_gen (.clk_o(s_clk_ref) );

    initial begin: timing_format
        $timeformat(-9, 0, "ns", 9);
    end: timing_format

   // testbench driver process
   initial
      begin

         logic [1:0]  dm_op;
         logic [31:0] dm_data;
         logic [6:0]  dm_addr;
         logic        error;
         int         num_err;
         automatic logic [9:0]  FC_CORE_ID = {5'd31, 5'd0};

         int entry_point;
         logic [31:0] begin_l2_instr;

         error   = 1'b0;
         num_err = 0;

         // read entry point from commandline
         if ($value$plusargs("ENTRY_POINT=%h", entry_point))
             begin_l2_instr = entry_point;
         else
             begin_l2_instr = 32'h1C008080;
         $display("[TB] %t - Entry point is set to 0x%h", $realtime, begin_l2_instr);

         $display("[TB] %t - Asserting hard reset", $realtime);
         s_rst_n = 1'b0;

         #1ns

         uart_tb_rx_en  = 1'b1; // enable uart rx in testbench

         if (ENABLE_OPENOCD == 1) begin
            // Use openocd to interact with the simulation
            s_bootsel = 1'b1;
            $display("[TB] %t - Releasing hard reset", $realtime);
            s_rst_n = 1'b1;

         end else if (ENABLE_EXTERNAL_DRIVER == 1) begin
            // Use the pulp bridge to interact with the simulation
            #1us
               dev_dpi_en <= 1;

         end else begin
            // Use only the testbench to do the loading and running

            // determine if we want to load the binary with jtag or from flash
            if (LOAD_L2 == "STANDALONE")
               s_bootsel = 1'b0;
            else if (LOAD_L2 == "JTAG") begin
               s_bootsel = 1'b1;
            end

            if (LOAD_L2 == "JTAG") begin
               if (USE_FLL)
                  $display("[TB] %t - Using FLL", $realtime);
               else
                  $display("[TB] %t - Not using FLL", $realtime);

               if (USE_SDVT_CPI)
                  $display("[TB] %t - Using CAM SDVT", $realtime);
               else
                  $display("[TB] %t - Not using CAM SDVT", $realtime);

               // read in the stimuli vectors  == address_value
               if ($value$plusargs("stimuli=%s", stimuli_file)) begin
                  $display("Loading custom stimuli from %s", stimuli_file);
                  $readmemh(stimuli_file, stimuli);
               end else begin
                  $display("Loading default stimuli");
                  $readmemh("./vectors/stim.txt", stimuli);
               end

               // before starting the actual boot procedure we do some light
               // testing on the jtag link
               jtag_pkg::jtag_reset(s_tck, s_tms, s_trstn, s_tdi);
               jtag_pkg::jtag_softreset(s_tck, s_tms, s_trstn, s_tdi);
               #5us;

               jtag_pkg::jtag_bypass_test(s_tck, s_tms, s_trstn, s_tdi, s_tdo);
               #5us;

               jtag_pkg::jtag_get_idcode(s_tck, s_tms, s_trstn, s_tdi, s_tdo);
               #5us;

               test_mode_if.init(s_tck, s_tms, s_trstn, s_tdi);

               $display("[TB] %t - Enabling clock out via jtag", $realtime);

               // we are using a bootsel based booting method:
               // bootsel = 1'b1 means booting from jtag => bootrom makes us wait in a wfi/busy loop
               // bootsel = 1'b1 means booting from flash => start loading image from flash
               // This logic is handled in the bootrom which will read the bootsel signal value.
               //
               // This also means we are currently not relying on the jtag confreg to configure the booting behavior but it is still possible to use it.
               // When the confreg is not set then we will boot according to bootsel.
               // TODO: regression: we can't propgate our FLL settings like this. Needs sw changes (?)
               //
               // jtag_conf_reg = {USE_FLL ? 1'b0 : 1'b1, 6'b0, LOAD_L2 == "JTAG" ? 2'b10 : 2'b00};
               // test_mode_if.set_confreg(jtag_conf_reg, jtag_conf_rego,
               //     s_tck, s_tms, s_trstn, s_tdi, s_tdo);
               // $display("[TB] %t - jtag_conf_reg set to %x", $realtime, jtag_conf_reg);

               $display("[TB] %t - Releasing hard reset", $realtime);
               s_rst_n = 1'b1;

               //test if the PULP tap che write to the L2
               pulp_tap.init(s_tck, s_tms, s_trstn, s_tdi);

               $display("[TB] %t - Init PULP TAP", $realtime);

               pulp_tap.write32(begin_l2_instr, 1, 32'hABBAABBA,
                   s_tck, s_tms, s_trstn, s_tdi, s_tdo);

               $display("[TB] %t - Write32 PULP TAP", $realtime);

               #50us;
               pulp_tap.read32(begin_l2_instr, 1, jtag_data,
                   s_tck, s_tms, s_trstn, s_tdi, s_tdo);

               if(jtag_data[0] != 32'hABBAABBA)
                   $display("[JTAG] R/W test of L2 failed: %h != %h", jtag_data[0], 32'hABBAABBA);
               else
                   $display("[JTAG] R/W test of L2 succeeded");

               // From here on starts the actual jtag booting

               // Setup debug module and hart, halt hart and set dpc (return point
               // for boot).
               // Halting the fc hart transfers control of the program execution to
               // the debug module. This might take a bit until the debug request
               // signal is propagated so meanwhile the core is executing stuff
               // from the bootrom. For jtag booting (what we are doing right now),
               // bootsel is low so the code that is being executed in said bootrom
               // is only a busy wait or wfi until the debug unit grabs control.
               debug_mode_if.init_dmi_access(s_tck, s_tms, s_trstn, s_tdi);

               debug_mode_if.set_dmactive(1'b1, s_tck, s_tms, s_trstn, s_tdi, s_tdo);

               debug_mode_if.set_hartsel(FC_CORE_ID, s_tck, s_tms, s_trstn, s_tdi, s_tdo);

               $display("[TB] %t - Halting the Core", $realtime);
               debug_mode_if.halt_harts(s_tck, s_tms, s_trstn, s_tdi, s_tdo);

               $display("[TB] %t - Writing the boot address into dpc", $realtime);
               debug_mode_if.write_reg_abstract_cmd(riscv::CSR_DPC, begin_l2_instr,
                   s_tck, s_tms, s_trstn, s_tdi, s_tdo);

               // long debug module + jtag tests
               if(ENABLE_DM_TESTS == 1) begin
                  debug_mode_if.run_dm_tests(FC_CORE_ID, begin_l2_instr,
                                           error, num_err, s_tck, s_tms, s_trstn, s_tdi, s_tdo);
                  // we don't have any program to load so we finish the testing
                  if (num_err == 0) begin
                     exit_status = `EXIT_SUCCESS;
                  end else begin
                     exit_status = `EXIT_FAIL;
                     $error("Debug Module: %d tests failed", num_err);
                  end
                  $stop;
               end

               $display("[TB] %t - Loading L2", $realtime);
               if (USE_PULP_BUS_ACCESS) begin
                  // use pulp tap to load binary, put debug module in bypass
                  pulp_tap_pkg::load_L2(num_stim, stimuli, s_tck, s_tms, s_trstn, s_tdi, s_tdo);

               end else begin
                  // use debug module to load binary
                  debug_mode_if.load_L2(num_stim, stimuli, s_tck, s_tms, s_trstn, s_tdi, s_tdo);
               end

               // configure for debug module dmi access again
               debug_mode_if.init_dmi_access(s_tck, s_tms, s_trstn, s_tdi);

               // we have set dpc and loaded the binary, we can go now
               $display("[TB] %t - Resuming the CORE", $realtime);
               debug_mode_if.resume_harts(s_tck, s_tms, s_trstn, s_tdi, s_tdo);
            end

            if (ENABLE_DPI == 1) begin
               jtag_mux = JTAG_DPI;
            end


            #500us;

            // Select UART driver/monitor
            if ($value$plusargs("uart_drv_mon=%s", uart_drv_mon_sel)) begin
               if (uart_drv_mon_sel == "VIP") begin
                  uart_tb_rx_en = 1'b0;
                  uart_vip_rx_en = 1'b1;
               end
            end

            // make sure that we can drive the SSPI lines when not in use
            s_padmode_spi_master = SPI_QUAD_RX;

            // enable sb access for subsequent readMem calls
            debug_mode_if.set_sbreadonaddr(1'b1, s_tck, s_tms, s_trstn, s_tdi, s_tdo);

            // wait for end of computation signal
            $display("[TB] %t - Waiting for end of computation", $realtime);

            jtag_data[0] = 0;
            while(jtag_data[0][31] == 0) begin
               debug_mode_if.readMem(32'h1A1040A0, jtag_data[0], s_tck, s_tms, s_trstn, s_tdi, s_tdo);

               #50us;
            end

            if (jtag_data[0][30:0] == 0)
               exit_status = `EXIT_SUCCESS;
            else
               exit_status = `EXIT_FAIL;
            $display("[TB] %t - Received status core: 0x%h", $realtime, jtag_data[0][30:0]);

            i2s_mclk_report();
            i2s_dac_report();

            $stop;

         end
      end


   `ifndef USE_NETLIST
      /* File System access */
      logic r_stdout_pready;

      logic        fs_clk;
      logic        fs_rst_n;
      logic        fs_wen;
      logic [0:0]  fs_csn;
      logic [31:0] fs_add;
      logic [3:0]  fs_be;
      logic [31:0] fs_wdata;
      logic [31:0] fs_rdata;

      assign fs_clk = i_dut.soc_domain_i.pulp_soc_i.s_soc_clk;
      assign fs_rst_n = i_dut.soc_domain_i.pulp_soc_i.s_soc_rstn;

      assign fs_csn   = ~(i_dut.soc_domain_i.pulp_soc_i.soc_peripherals_i.s_stdout_bus.psel &
         i_dut.soc_domain_i.pulp_soc_i.soc_peripherals_i.s_stdout_bus.penable &
         r_stdout_pready);
      assign fs_wen   = ~i_dut.soc_domain_i.pulp_soc_i.soc_peripherals_i.s_stdout_bus.pwrite;
      assign fs_add   = i_dut.soc_domain_i.pulp_soc_i.soc_peripherals_i.s_stdout_bus.paddr;
      assign fs_wdata = i_dut.soc_domain_i.pulp_soc_i.soc_peripherals_i.s_stdout_bus.pwdata;
      assign fs_be    = 4'hF;
      assign i_dut.soc_domain_i.pulp_soc_i.soc_peripherals_i.s_stdout_bus.pready  = r_stdout_pready;
      assign i_dut.soc_domain_i.pulp_soc_i.soc_peripherals_i.s_stdout_bus.pslverr = 1'b0;
      assign i_dut.soc_domain_i.pulp_soc_i.soc_peripherals_i.s_stdout_bus.prdata  = fs_rdata;

      always_ff @(posedge fs_clk or negedge fs_rst_n) begin
         if(~fs_rst_n) begin
            r_stdout_pready <= 0;
         end
         else begin
            r_stdout_pready <= (i_dut.soc_domain_i.pulp_soc_i.soc_peripherals_i.s_stdout_bus.psel & i_dut.soc_domain_i.pulp_soc_i.soc_peripherals_i.s_stdout_bus.penable);
         end
      end

      tb_fs_handler #(
         .ADDR_WIDTH ( 32       ),
         .DATA_WIDTH ( 32       ),
         .NB_CORES   ( NB_CORES )
      ) i_fs_handler (
         .clk   ( fs_clk   ),
         .rst_n ( fs_rst_n ),
         .CSN   ( fs_csn   ),
         .WEN   ( fs_wen   ),
         .ADDR  ( fs_add   ),
         .WDATA ( fs_wdata ),
         .BE    ( fs_be    ),
         .RDATA ( fs_rdata )
      );
   `endif

   /* tracing */
   integer               IOFILE[NB_CORES];
   string                FILENAME[NB_CORES];
   string                FILE_ID;

   logic                 is_Read[NB_CORES];

   initial
      begin
         for(int index = 0; index < NB_CORES; index++) begin : _CREATE_IO_FILES_
            FILE_ID.itoa(index);
            FILENAME[index] = { "CORE_", FILE_ID, ".txt" };
            IOFILE[index]   = $fopen(FILENAME[index],"w");
            is_Read[index]  = 0;
         end
      end


endmodule // tb_pulp

// Local Variables:
// verilog-indent-level: 3
// End:
