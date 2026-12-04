// ============================================================================
//  File    : aht20_sensor.v
//  Project : Smart Environmental Monitor (Tang Nano 9K)
//
//  Driver for the AHT20 temperature / humidity sensor.
//
//  The AHT20 speaks I2C at address 0x38 (7 bit), so the byte on the bus is
//     0x70  when the FPGA writes,  0x71  when the FPGA reads.
//
//  One measurement takes three I2C transactions and two waits:
//
//     1. send  0x70 0xAC 0x33 0x00            "please measure"
//     2. wait  80 ms                          the sensor is busy
//     3. read  0x71 -> 6 bytes                status + 20 bit RH + 20 bit T
//
//  The six bytes are laid out like this (bit 0 of the 20 bit value is the
//  least significant one that the sensor sends last):
//
//     byte 0 : status       bit 7 = 1 -> still busy, bit 3 = 1 -> calibrated
//     byte 1 : RH[19:12]
//     byte 2 : RH[11:4]
//     byte 3 : RH[3:0] in the high nibble, T[19:16] in the low nibble
//     byte 4 : T[15:8]
//     byte 5 : T[7:0]
//
//  Conversion, straight from the data sheet:
//     RH [%]    = RH20 * 100  / 2^20
//     T  [C]    = T20  * 200  / 2^20 - 50
//
//  To avoid floating point numbers the design works in tenths:
//     hum10  = RH20 * 1000 / 2^20       0 .. 1000  (0.1 % resolution)
//     temp10 = T20  * 2000 / 2^20 - 500 0 .. 1500  (0.1 C resolution)
//  A multiplication by 2^20 is just a shift by 20 bits.
// ============================================================================

module aht20_sensor #(
    parameter integer SPEED = 1        // 1 = real time, >1 = faster (simulation)
) (
    input  wire         clk,
    input  wire         rst_n,

    input  wire         init_req,      // hold high until init_done
    output reg          init_done,     // one clock pulse

    input  wire         meas_req,      // hold high until meas_done
    output reg          meas_done,     // one clock pulse

    output reg  [11:0]  temp10,        // temperature in 0.1 C
    output reg  [11:0]  hum10,         // humidity in 0.1 %
    output reg          valid,         // 1 = the last measurement is good

    // ---- to the shared I2C master ------------------------------------
    output reg          m_go,
    output reg  [4:0]   m_wr_len,
    output reg  [127:0] m_wr_data,
    output reg  [3:0]   m_rd_len,
    input  wire [63:0]  m_rd_data,
    input  wire         m_done,
    input  wire         m_ack_err
);

    // ------------------------------------------------------------------
    // Wait times, counted in 27 MHz clock cycles
    // ------------------------------------------------------------------
    localparam integer WAIT_POWER =   2_700_000 / SPEED;   // 100 ms after power up
    localparam integer WAIT_INIT  =     540_000 / SPEED;   //  20 ms after the init command
    localparam integer WAIT_MEAS  =   2_160_000 / SPEED;   //  80 ms measurement time

    localparam [3:0]
        A_IDLE      = 4'd0,
        A_POWER     = 4'd1,   // wait for the sensor supply to settle
        A_INIT_GO   = 4'd2,   // send 0xBE 0x08 0x00
        A_INIT_WAIT = 4'd3,   // wait for the I2C transaction
        A_INIT_HOLD = 4'd4,   // wait 20 ms
        A_TRIG_GO   = 4'd5,   // send 0xAC 0x33 0x00
        A_TRIG_WAIT = 4'd6,
        A_MEAS_HOLD = 4'd7,   // wait 80 ms
        A_READ_GO   = 4'd8,   // read 6 bytes
        A_READ_WAIT = 4'd9,
        A_CONVERT   = 4'd10,
        A_DONE      = 4'd11;

    reg [3:0]  st;
    reg [23:0] dly;                     // delay counter

    // ------------------------------------------------------------------
    // Only the rising edge of a request starts a job.  A level would start
    // the same job again while the top level is still holding the request.
    // ------------------------------------------------------------------
    reg init_req_d, meas_req_d;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            init_req_d <= 1'b0;
            meas_req_d <= 1'b0;
        end
        else begin
            init_req_d <= init_req;
            meas_req_d <= meas_req;
        end
    end
    wire init_start = init_req & ~init_req_d;
    wire meas_start = meas_req & ~meas_req_d;

    // ------------------------------------------------------------------
    // Conversion helper signals.  These are pure wires, they only become
    // registers when A_CONVERT stores the result.
    // ------------------------------------------------------------------
    wire [7:0]  b0   = m_rd_data[47:40];                       // status
    wire [19:0] rh20 = {m_rd_data[39:32], m_rd_data[31:24], m_rd_data[23:20]};
    wire [19:0] t20  = {m_rd_data[19:16], m_rd_data[15:8],  m_rd_data[7:0]};

    wire [31:0] rh_prod = rh20 * 32'd1000;   // 20 bit * 10 bit
    wire [31:0] t_prod  = t20  * 32'd2000;   // 20 bit * 11 bit

    wire [11:0] rh_calc = rh_prod[31:20];    // divide by 2^20
    wire [11:0] t_calc  = t_prod[31:20];

    // ------------------------------------------------------------------
    // Main state machine
    // ------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st        <= A_IDLE;
            dly       <= 24'd0;
            m_go      <= 1'b0;
            m_wr_len  <= 5'd0;
            m_wr_data <= 128'd0;
            m_rd_len  <= 4'd0;
            init_done <= 1'b0;
            meas_done <= 1'b0;
            temp10    <= 12'd0;
            hum10     <= 12'd0;
            valid     <= 1'b0;
        end
        else begin
            init_done <= 1'b0;          // both done signals are one cycle pulses
            meas_done <= 1'b0;

            case (st)

            // ----------------------------------------------------------
            A_IDLE: begin
                m_go <= 1'b0;
                if (init_start) begin
                    dly <= 24'd0;
                    st  <= A_POWER;
                end
                else if (meas_start) begin
                    st  <= A_TRIG_GO;
                end
            end

            // ----------------------------------------------------------
            A_POWER: begin
                if (dly == WAIT_POWER - 1) begin
                    dly <= 24'd0;
                    st  <= A_INIT_GO;
                end
                else dly <= dly + 24'd1;
            end

            // ----------------------------------------------------------
            // 0x70 0xBE 0x08 0x00 : initialise / calibrate
            // ----------------------------------------------------------
            A_INIT_GO: begin
                m_go      <= 1'b1;
                m_wr_len  <= 5'd4;
                m_wr_data <= {8'h70, 8'hBE, 8'h08, 8'h00, 96'd0};
                m_rd_len  <= 4'd0;
                st        <= A_INIT_WAIT;
            end

            A_INIT_WAIT: begin
                m_go <= 1'b0;
                if (m_done) begin
                    dly <= 24'd0;
                    st  <= A_INIT_HOLD;
                end
            end

            A_INIT_HOLD: begin
                if (dly == WAIT_INIT - 1) begin
                    init_done <= 1'b1;
                    st        <= A_IDLE;
                end
                else dly <= dly + 24'd1;
            end

            // ----------------------------------------------------------
            // 0x70 0xAC 0x33 0x00 : trigger one measurement
            // ----------------------------------------------------------
            A_TRIG_GO: begin
                m_go      <= 1'b1;
                m_wr_len  <= 5'd4;
                m_wr_data <= {8'h70, 8'hAC, 8'h33, 8'h00, 96'd0};
                m_rd_len  <= 4'd0;
                st        <= A_TRIG_WAIT;
            end

            A_TRIG_WAIT: begin
                m_go <= 1'b0;
                if (m_done) begin
                    dly <= 24'd0;
                    st  <= A_MEAS_HOLD;
                end
            end

            A_MEAS_HOLD: begin
                if (dly == WAIT_MEAS - 1) begin
                    dly <= 24'd0;
                    st  <= A_READ_GO;
                end
                else dly <= dly + 24'd1;
            end

            // ----------------------------------------------------------
            // 0x71 then six bytes from the sensor
            // ----------------------------------------------------------
            A_READ_GO: begin
                m_go      <= 1'b1;
                m_wr_len  <= 5'd1;
                m_wr_data <= {8'h71, 120'd0};
                m_rd_len  <= 4'd6;
                st        <= A_READ_WAIT;
            end

            A_READ_WAIT: begin
                m_go <= 1'b0;
                if (m_done) st <= A_CONVERT;
            end

            // ----------------------------------------------------------
            A_CONVERT: begin
                m_rd_len  <= 4'd0;
                temp10    <= (t_calc >= 12'd500) ? (t_calc - 12'd500) : 12'd0;
                hum10     <= rh_calc;
                valid     <= (~m_ack_err) & (~b0[7]);
                st        <= A_DONE;
            end

            A_DONE: begin
                meas_done <= 1'b1;
                st        <= A_IDLE;
            end

            default: st <= A_IDLE;

            endcase
        end
    end

endmodule
