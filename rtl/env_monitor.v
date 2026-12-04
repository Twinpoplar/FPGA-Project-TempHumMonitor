// ============================================================================
//  File    : env_monitor.v
//  Project : Smart Environmental Monitor  (Tang Nano 9K, GW1NR-LV9QN88PC6/I5)
//
//  Top level.  It reads the AHT20 temperature / humidity sensor over I2C,
//  compares the values with a comfort window and shows four lines of text
//  on a 128 x 64 SSD1306 OLED, also over I2C.
//
//  Screen layout (16 characters per line, 4 lines):
//
//      ENV MONITOR
//      TEMP 25.4 C
//      HUM  61.2 %
//      COMFORT
//
//  The two I2C devices share one bus.  The state machine below gives the
//  bus to one device at a time, so there is never a bus conflict:
//
//      sensor init -> display init -> first refresh
//      -> measure -> update text -> refresh -> wait 2 s -> measure -> ...
//
//  Wiring
//      SCL  pin 25  -> sensor SCL and OLED SCL
//      SDA  pin 26  -> sensor SDA and OLED SDA
//      3V3         -> sensor VCC and OLED VCC
//      GND         -> sensor GND and OLED GND
// ============================================================================

module env_monitor #(
    parameter integer SPEED = 1        // 1 = real time, >1 = faster (simulation)
) (
    input  wire clk,        // 27 MHz on-board oscillator, pin 52
    input  wire rst_n,      // button S1, active low, pin 4
    output wire scl,        // I2C clock,   pin 25
    inout  wire sda,        // I2C data,    pin 26
    output wire led         // heartbeat LED0, pin 10
);

    // ------------------------------------------------------------------
    // Comfort window, in tenths
    // ------------------------------------------------------------------
    localparam [11:0] TEMP_MIN = 12'd180;   // 18.0 C
    localparam [11:0] TEMP_MAX = 12'd270;   // 27.0 C
    localparam [11:0] HUM_MIN  = 12'd400;   // 40.0 %
    localparam [11:0] HUM_MAX  = 12'd650;   // 65.0 %

    localparam integer HOLD_CYCLES = 54_000_000 / SPEED;   // 2 s between measurements

    // ------------------------------------------------------------------
    // Power on reset.  The FPGA has no reset pin, so a short counter keeps
    // the whole design in reset for the first 2.4 ms after configuration.
    // Pressing S1 restarts the counter as well.
    // ------------------------------------------------------------------
    reg [15:0] por_cnt;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) por_cnt <= 16'd0;
        else if (por_cnt != 16'hFFFF) por_cnt <= por_cnt + 16'd1;
    end
    wire rst_n_i = rst_n & por_cnt[15];

    // ------------------------------------------------------------------
    // I2C master and the two devices
    // ------------------------------------------------------------------
    wire         s_go, d_go;
    wire [4:0]   s_wr_len, d_wr_len;
    wire [127:0] s_wr_data, d_wr_data;
    wire [3:0]   s_rd_len, d_rd_len;

    wire         m_go;
    wire [4:0]   m_wr_len;
    wire [127:0] m_wr_data;
    wire [3:0]   m_rd_len;
    wire [63:0]  m_rd_data;
    wire         m_busy, m_done, m_ack_err;

    wire         s_init_done, s_meas_done;
    wire [11:0]  s_temp10, s_hum10;
    wire         s_valid;

    wire         d_init_done, d_ref_done;

    wire [127:0] line0, line1, line2, line3;

    // ------------------------------------------------------------------
    // Which device owns the bus right now
    // ------------------------------------------------------------------
    reg bus_owner;                       // 0 = sensor, 1 = display
    always @(posedge clk or negedge rst_n_i) begin
        if (!rst_n_i)      bus_owner <= 1'b0;
        else if (s_go)     bus_owner <= 1'b0;
        else if (d_go)     bus_owner <= 1'b1;
    end

    wire m_sel = m_busy ? bus_owner : d_go;

    assign m_go      = m_sel ? d_go      : s_go;
    assign m_wr_len  = m_sel ? d_wr_len  : s_wr_len;
    assign m_wr_data = m_sel ? d_wr_data : s_wr_data;
    assign m_rd_len  = m_sel ? d_rd_len  : s_rd_len;

    // ------------------------------------------------------------------
    // The three blocks
    // ------------------------------------------------------------------
    reg s_init_req, s_meas_req, d_init_req, d_ref_req;

    aht20_sensor #(.SPEED(SPEED)) u_sensor (
        .clk        (clk),
        .rst_n      (rst_n_i),
        .init_req   (s_init_req),
        .init_done  (s_init_done),
        .meas_req   (s_meas_req),
        .meas_done  (s_meas_done),
        .temp10     (s_temp10),
        .hum10      (s_hum10),
        .valid      (s_valid),
        .m_go       (s_go),
        .m_wr_len   (s_wr_len),
        .m_wr_data  (s_wr_data),
        .m_rd_len   (s_rd_len),
        .m_rd_data  (m_rd_data),
        .m_done     (m_done),
        .m_ack_err  (m_ack_err)
    );

    ssd1306_display #(.SPEED(SPEED)) u_display (
        .clk        (clk),
        .rst_n      (rst_n_i),
        .init_req   (d_init_req),
        .init_done  (d_init_done),
        .ref_req    (d_ref_req),
        .ref_done   (d_ref_done),
        .line0      (line0),
        .line1      (line1),
        .line2      (line2),
        .line3      (line3),
        .m_go       (d_go),
        .m_wr_len   (d_wr_len),
        .m_wr_data  (d_wr_data),
        .m_rd_len   (d_rd_len),
        .m_done     (m_done),
        .m_ack_err  (m_ack_err)
    );

    i2c_master #(.CLK_HZ(27_000_000), .I2C_HZ(100_000)) u_i2c (
        .clk      (clk),
        .rst_n    (rst_n_i),
        .go       (m_go),
        .wr_len   (m_wr_len),
        .wr_data  (m_wr_data),
        .rd_len   (m_rd_len),
        .rd_data  (m_rd_data),
        .busy     (m_busy),
        .done     (m_done),
        .ack_err  (m_ack_err),
        .scl      (scl),
        .sda      (sda)
    );

    // ==================================================================
    // Text of the four lines
    // ==================================================================
    reg [11:0] disp_t10;         // value that is currently on the screen
    reg [11:0] disp_h10;
    reg        disp_ok;          // the last measurement was good
    reg        measured;         // at least one measurement has been taken

    // ---- digits of the temperature, in tenths -------------------------
    wire [3:0] t_hund = disp_t10 / 12'd100;      // 0 .. 15
    wire [6:0] t_rest = disp_t10 % 12'd100;      // 0 .. 99, needs 7 bits
    wire [3:0] t_tens = t_rest / 7'd10;          // 0 .. 9
    wire [3:0] t_ones = t_rest % 7'd10;          // 0 .. 9

    // ---- digits of the humidity ---------------------------------------
    wire [3:0] h_hund = disp_h10 / 12'd100;
    wire [6:0] h_rest = disp_h10 % 12'd100;
    wire [3:0] h_tens = h_rest / 7'd10;
    wire [3:0] h_ones = h_rest % 7'd10;

    // ---- ASCII characters, a leading hundred becomes a space ----------
    wire [7:0] c_th = (t_hund != 4'd0) ? (8'h30 + {4'd0, t_hund}) : 8'h20;
    wire [7:0] c_tt = 8'h30 + {4'd0, t_tens};
    wire [7:0] c_to = 8'h30 + {4'd0, t_ones};

    wire [7:0] c_hh = (h_hund != 4'd0) ? (8'h30 + {4'd0, h_hund}) : 8'h20;
    wire [7:0] c_ht = 8'h30 + {4'd0, h_tens};
    wire [7:0] c_ho = 8'h30 + {4'd0, h_ones};

    // ---- status word --------------------------------------------------
    reg [2:0] status;
    always @(*) begin
        if (!measured)               status = 3'd6;
        else if (!disp_ok)           status = 3'd5;
        else if (disp_t10 < TEMP_MIN) status = 3'd1;
        else if (disp_t10 > TEMP_MAX) status = 3'd2;
        else if (disp_h10 < HUM_MIN)  status = 3'd3;
        else if (disp_h10 > HUM_MAX)  status = 3'd4;
        else                          status = 3'd0;
    end

    localparam [127:0] TXT_OK    = {"COMFORT",    {9{8'h20}}};
    localparam [127:0] TXT_COLD  = {"TOO COLD",   {8{8'h20}}};
    localparam [127:0] TXT_HOT   = {"TOO HOT",    {9{8'h20}}};
    localparam [127:0] TXT_DRY   = {"TOO DRY",    {9{8'h20}}};
    localparam [127:0] TXT_WET   = {"TOO WET",    {9{8'h20}}};
    localparam [127:0] TXT_ERR   = {"SENSOR ERR", {6{8'h20}}};
    localparam [127:0] TXT_WAIT  = {"STARTING",   {8{8'h20}}};

    assign line0 = {"ENV MONITOR", {5{8'h20}}};
    assign line1 = {"TEMP ", c_th, c_tt, 8'h2E, c_to, " C", {5{8'h20}}};
    assign line2 = {"HUM  ", c_hh, c_ht, 8'h2E, c_ho, " %", {5{8'h20}}};
    assign line3 = (status == 3'd0) ? TXT_OK   :
                   (status == 3'd1) ? TXT_COLD :
                   (status == 3'd2) ? TXT_HOT  :
                   (status == 3'd3) ? TXT_DRY  :
                   (status == 3'd4) ? TXT_WET  :
                   (status == 3'd5) ? TXT_ERR  : TXT_WAIT;

    // ==================================================================
    // Main sequence
    // ==================================================================
    localparam [2:0]
        T_INIT_SENSOR  = 3'd0,
        T_INIT_DISPLAY = 3'd1,
        T_FIRST_REFRESH= 3'd2,
        T_MEASURE      = 3'd3,
        T_LATCH        = 3'd4,
        T_REFRESH      = 3'd5,
        T_HOLD         = 3'd6;

    reg [2:0]  tst;
    reg [25:0] hold_cnt;

    always @(posedge clk or negedge rst_n_i) begin
        if (!rst_n_i) begin
            tst        <= T_INIT_SENSOR;
            hold_cnt   <= 26'd0;
            s_init_req <= 1'b0;
            d_init_req <= 1'b0;
            s_meas_req <= 1'b0;
            d_ref_req  <= 1'b0;
            disp_t10   <= 12'd0;
            disp_h10   <= 12'd0;
            disp_ok    <= 1'b0;
            measured   <= 1'b0;
        end
        else begin
            case (tst)

            // ---- initialise the sensor once --------------------------
            T_INIT_SENSOR: begin
                s_init_req <= 1'b1;
                if (s_init_done) begin
                    s_init_req <= 1'b0;
                    tst        <= T_INIT_DISPLAY;
                end
            end

            // ---- initialise the display once -------------------------
            T_INIT_DISPLAY: begin
                d_init_req <= 1'b1;
                if (d_init_done) begin
                    d_init_req <= 1'b0;
                    tst        <= T_FIRST_REFRESH;
                end
            end

            // ---- show the empty screen -------------------------------
            T_FIRST_REFRESH: begin
                d_ref_req <= 1'b1;
                if (d_ref_done) begin
                    d_ref_req <= 1'b0;
                    tst       <= T_MEASURE;
                end
            end

            // ---- one measurement -------------------------------------
            T_MEASURE: begin
                s_meas_req <= 1'b1;
                if (s_meas_done) begin
                    s_meas_req <= 1'b0;
                    tst        <= T_LATCH;
                end
            end

            // ---- copy the result into the text registers --------------
            T_LATCH: begin
                disp_t10 <= s_temp10;
                disp_h10 <= s_hum10;
                disp_ok  <= s_valid;
                measured <= 1'b1;
                tst      <= T_REFRESH;
            end

            // ---- redraw the screen ------------------------------------
            T_REFRESH: begin
                d_ref_req <= 1'b1;
                if (d_ref_done) begin
                    d_ref_req <= 1'b0;
                    hold_cnt  <= 26'd0;
                    tst       <= T_HOLD;
                end
            end

            // ---- wait two seconds -------------------------------------
            T_HOLD: begin
                if (hold_cnt == HOLD_CYCLES - 1) tst <= T_MEASURE;
                else hold_cnt <= hold_cnt + 26'd1;
            end

            default: tst <= T_INIT_SENSOR;

            endcase
        end
    end

    // ==================================================================
    // Heartbeat LED: 1 Hz while the sensor answers, 5 Hz after an error
    // ==================================================================
    localparam integer HB_OK  = 13_500_000 / SPEED;
    localparam integer HB_ERR =  2_700_000 / SPEED;

    wire [24:0] hb_limit = disp_ok ? HB_OK[24:0] : HB_ERR[24:0];

    reg [24:0] hb_cnt;
    reg        led_r;

    always @(posedge clk or negedge rst_n_i) begin
        if (!rst_n_i) begin
            hb_cnt <= 25'd0;
            led_r  <= 1'b1;               // LED off, the pin is active low
        end
        else if (hb_cnt == hb_limit - 1) begin
            hb_cnt <= 25'd0;
            led_r  <= ~led_r;
        end
        else begin
            hb_cnt <= hb_cnt + 25'd1;
        end
    end

    assign led = led_r;

endmodule
