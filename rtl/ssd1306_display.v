// ============================================================================
//  File    : ssd1306_display.v
//  Project : Smart Environmental Monitor (Tang Nano 9K)
//
//  Driver for the 0.96 inch 128 x 64 dot OLED with an SSD1306 controller.
//  The module answers at I2C address 0x3C (7 bit), so the byte on the bus is
//     0x78  when the FPGA writes.
//
//  After 0x78 the SSD1306 expects a "control byte":
//     0x00  the following bytes are commands
//     0x40  the following bytes are pixel data
//
//  The screen is organised in 8 pages of 8 pixel rows.  One page is 128
//  pixels wide, so 128 data bytes fill one page completely.  This design
//  uses "page addressing mode": before each page the FPGA sends
//     command 0xB0 + page      select the page
//     command 0x00             column address, low nibble   (column 0)
//     command 0x10             column address, high nibble  (column 0)
//
//  Text: the first four pages hold the characters of line 0, the next two
//  pages line 1, and so on.  Every character is 8 pixel wide and 16 pixel
//  high, so one line is 16 characters and the screen shows 4 lines.
// ============================================================================

module ssd1306_display #(
    parameter integer SPEED = 1        // 1 = real time, >1 = faster (simulation)
) (
    input  wire         clk,
    input  wire         rst_n,

    input  wire         init_req,      // hold high until init_done
    output reg          init_done,     // one clock pulse

    input  wire         ref_req,       // hold high until ref_done
    output reg          ref_done,      // one clock pulse

    input  wire [127:0] line0,         // 16 characters, most significant byte first
    input  wire [127:0] line1,
    input  wire [127:0] line2,
    input  wire [127:0] line3,

    // ---- to the shared I2C master ------------------------------------
    output reg          m_go,
    output reg  [4:0]   m_wr_len,
    output reg  [127:0] m_wr_data,
    output reg  [3:0]   m_rd_len,
    input  wire         m_done,
    input  wire         m_ack_err
);

    localparam integer WAIT_POWER = 2_700_000 / SPEED;   // 100 ms after power up

    // ------------------------------------------------------------------
    // States
    // ------------------------------------------------------------------
    localparam [3:0]
        D_IDLE      = 4'd0,
        D_POWER     = 4'd1,
        D_INIT_GO   = 4'd2,
        D_INIT_WAIT = 4'd3,
        D_INIT_END  = 4'd4,
        D_PAGE_GO   = 4'd5,
        D_PAGE_WAIT = 4'd6,
        D_CELL_LOAD = 4'd7,
        D_CELL_BYTE = 4'd8,
        D_CHAR_GO   = 4'd9,
        D_CHAR_WAIT = 4'd10,
        D_NEXT      = 4'd11,
        D_DONE      = 4'd12;

    reg [3:0]   st;
    reg [23:0]  dly;
    reg [3:0]   init_idx;
    reg [2:0]   page;
    reg [3:0]   cell_idx;
    reg [3:0]   byte_idx;
    reg [7:0]   cur_ch;
    reg [63:0]  data_sr;      // the 8 pixel bytes of one character
    reg [127:0] line_sr;      // the 16 characters of the current line

    // Only the rising edge of a request starts a job
    reg init_req_d, ref_req_d;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            init_req_d <= 1'b0;
            ref_req_d  <= 1'b0;
        end
        else begin
            init_req_d <= init_req;
            ref_req_d  <= ref_req;
        end
    end
    wire init_start = init_req & ~init_req_d;
    wire ref_start  = ref_req  & ~ref_req_d;

    // ------------------------------------------------------------------
    // The font ROM
    // ------------------------------------------------------------------
    wire [3:0] fnt_idx = {byte_idx[2:0], page[0]};
    wire [7:0] fnt_out;
    font8x16 u_font (
        .ch   (cur_ch),
        .idx  (fnt_idx),
        .dout (fnt_out)
    );

    // ------------------------------------------------------------------
    // Initialisation command table.  init_len counts the bytes that go on
    // the bus: 0x78, 0x00 and one or two command bytes.
    // ------------------------------------------------------------------
    reg [7:0] init_cmd;
    reg [7:0] init_arg;
    reg [4:0] init_len;

    always @(*) begin
        init_arg = 8'h00;
        init_len = 5'd3;
        case (init_idx)
            4'd0:  init_cmd = 8'hAE;                        // display off
            4'd1:  begin init_cmd = 8'hD5; init_arg = 8'h80; init_len = 5'd4; end  // clock divide
            4'd2:  begin init_cmd = 8'hA8; init_arg = 8'h3F; init_len = 5'd4; end  // multiplex 1/64
            4'd3:  begin init_cmd = 8'hD3; init_arg = 8'h00; init_len = 5'd4; end  // display offset 0
            4'd4:  init_cmd = 8'h40;                        // start line 0
            4'd5:  begin init_cmd = 8'h8D; init_arg = 8'h14; init_len = 5'd4; end  // charge pump on
            4'd6:  begin init_cmd = 8'h20; init_arg = 8'h02; init_len = 5'd4; end  // page addressing
            4'd7:  init_cmd = 8'hA1;                        // segment remap
            4'd8:  init_cmd = 8'hC8;                        // COM scan direction
            4'd9:  begin init_cmd = 8'hDA; init_arg = 8'h12; init_len = 5'd4; end  // COM pins
            4'd10: begin init_cmd = 8'h81; init_arg = 8'hCF; init_len = 5'd4; end  // contrast
            4'd11: begin init_cmd = 8'hD9; init_arg = 8'hF1; init_len = 5'd4; end  // pre charge
            4'd12: begin init_cmd = 8'hDB; init_arg = 8'h40; init_len = 5'd4; end  // VCOMH
            4'd13: init_cmd = 8'hA4;                        // display follows RAM
            4'd14: init_cmd = 8'hA6;                        // normal (not inverted)
            4'd15: init_cmd = 8'hAF;                        // display on
            default: begin init_cmd = 8'hAE; init_len = 5'd3; end
        endcase
    end

    // ------------------------------------------------------------------
    // Main state machine
    // ------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st        <= D_IDLE;
            dly       <= 24'd0;
            init_idx  <= 4'd0;
            page      <= 3'd0;
            cell_idx      <= 4'd0;
            byte_idx  <= 4'd0;
            cur_ch    <= 8'h20;
            data_sr   <= 64'd0;
            line_sr   <= 128'd0;
            m_go      <= 1'b0;
            m_wr_len  <= 5'd0;
            m_wr_data <= 128'd0;
            m_rd_len  <= 4'd0;
            init_done <= 1'b0;
            ref_done  <= 1'b0;
        end
        else begin
            init_done <= 1'b0;
            ref_done  <= 1'b0;

            case (st)

            // ----------------------------------------------------------
            D_IDLE: begin
                m_go <= 1'b0;
                if (init_start) begin
                    dly      <= 24'd0;
                    init_idx <= 4'd0;
                    st       <= D_POWER;
                end
                else if (ref_start) begin
                    page <= 3'd0;
                    cell_idx <= 4'd0;
                    st   <= D_PAGE_GO;
                end
            end

            // ----------------------------------------------------------
            D_POWER: begin
                if (dly == WAIT_POWER - 1) begin
                    dly <= 24'd0;
                    st  <= D_INIT_GO;
                end
                else dly <= dly + 24'd1;
            end

            // ----------------------------------------------------------
            // Send the 16 initialisation commands, one transaction each
            // ----------------------------------------------------------
            D_INIT_GO: begin
                m_go      <= 1'b1;
                m_wr_len  <= init_len;
                m_wr_data <= {8'h78, 8'h00, init_cmd, init_arg, 96'd0};
                m_rd_len  <= 4'd0;
                st        <= D_INIT_WAIT;
            end

            D_INIT_WAIT: begin
                m_go <= 1'b0;
                if (m_done) begin
                    if (init_idx == 4'd15) st <= D_INIT_END;
                    else begin
                        init_idx <= init_idx + 4'd1;
                        st       <= D_INIT_GO;
                    end
                end
            end

            D_INIT_END: begin
                init_done <= 1'b1;
                st        <= D_IDLE;
            end

            // ----------------------------------------------------------
            // Select the page and set the column pointer to column 0
            // ----------------------------------------------------------
            D_PAGE_GO: begin
                m_go      <= 1'b1;
                m_wr_len  <= 5'd5;
                m_wr_data <= {8'h78, 8'h00, 8'hB0 | page, 8'h00, 8'h10, 88'd0};
                m_rd_len  <= 4'd0;
                st        <= D_PAGE_WAIT;
            end

            D_PAGE_WAIT: begin
                m_go <= 1'b0;
                if (m_done) begin
                    case (page[2:1])                 // which text line
                        2'd0:    line_sr <= line0;
                        2'd1:    line_sr <= line1;
                        2'd2:    line_sr <= line2;
                        default: line_sr <= line3;
                    endcase
                    cell_idx <= 4'd0;
                    st   <= D_CELL_LOAD;
                end
            end

            // ----------------------------------------------------------
            // Take the next character out of the line shift register
            // ----------------------------------------------------------
            D_CELL_LOAD: begin
                cur_ch  <= line_sr[127:120];
                line_sr <= {line_sr[119:0], 8'h00};
                data_sr <= 64'd0;
                byte_idx <= 4'd0;
                st      <= D_CELL_BYTE;
            end

            // ----------------------------------------------------------
            // Eight font bytes make the eight pixel columns of one character
            // ----------------------------------------------------------
            D_CELL_BYTE: begin
                data_sr <= {data_sr[55:0], fnt_out};
                if (byte_idx == 4'd7) begin
                    st <= D_CHAR_GO;
                end
                else begin
                    byte_idx <= byte_idx + 4'd1;
                end
            end

            D_CHAR_GO: begin
                m_go      <= 1'b1;
                m_wr_len  <= 5'd10;              // 0x78, 0x40 and 8 pixel bytes
                m_wr_data <= {8'h78, 8'h40, data_sr, 48'd0};
                m_rd_len  <= 4'd0;
                st        <= D_CHAR_WAIT;
            end

            D_CHAR_WAIT: begin
                m_go <= 1'b0;
                if (m_done) begin
                    if (cell_idx == 4'd15) st <= D_NEXT;
                    else begin
                        cell_idx <= cell_idx + 4'd1;
                        st   <= D_CELL_LOAD;
                    end
                end
            end

            // ----------------------------------------------------------
            D_NEXT: begin
                if (page == 3'd7) begin
                    st <= D_DONE;
                end
                else begin
                    page <= page + 3'd1;
                    st   <= D_PAGE_GO;
                end
            end

            D_DONE: begin
                ref_done <= 1'b1;
                st       <= D_IDLE;
            end

            default: st <= D_IDLE;

            endcase
        end
    end

endmodule
