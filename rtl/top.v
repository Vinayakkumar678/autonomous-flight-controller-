`timescale 1ns/1ps
//==============================================================================
// top.v  Tang Nano 9K  MPU6050 + BMP280 + dual VL53L0X + GPS NEO-6M + Servo
// OSS CAD Suite (Yosys/nextpnr/Apycula)
//
// UART TX pin17 115200 baud. GPS RX pin35 9600 baud.
//
// Output every ~500ms:
//   AX:+DDDDD AY:+DDDDD AZ:+DDDDD GX:+DDDDD GY:+DDDDD GZ:+DDDDD\r\n
//   TP:DDDDDDD PR:DDDDDDD\r\n
//   VA:DDDDD VB:DDDDD SA:DDD\r\n
//   GP:HHMMSS LA:DDMM.MMMM[N/S] LO:DDDMM.MMMM[E/W] SP:DDD.D\r\n
//
// Wiring:
//   SCL=pin42  SDA=pin41
//   XSHUT_A=pin68  XSHUT_B=pin69
//   GPS_TX->FPGA_RX=pin35  (GPS transmits NMEA at 9600 baud)
//   SERVO_PWM=pin71  (50Hz PWM, 0.5-2.5ms pulse)
//==============================================================================
module backup (
    input  wire       clk,
    input  wire       rst_n,
    inout  wire       scl_pin,
    inout  wire       sda_pin,
    output wire       uart_tx,
    input  wire       gps_rx,
    output wire       xshut_a,
    output wire       xshut_b,
    output wire       servo_pwm,
    output wire [5:0] led
);

//------------------------------------------------------------------------------
// Reset sync
//------------------------------------------------------------------------------
reg rs0=1, rs1=1;
always @(posedge clk) begin rs0<=~rst_n; rs1<=rs0; end
wire rst = rs1;

//------------------------------------------------------------------------------
// I2C pads
//------------------------------------------------------------------------------
wire scl_i,scl_o,scl_t,sda_i,sda_o,sda_t;
assign scl_pin=scl_t?1'bz:scl_o; assign scl_i=scl_pin;
assign sda_pin=sda_t?1'bz:sda_o; assign sda_i=sda_pin;

//------------------------------------------------------------------------------
// i2c_master
//------------------------------------------------------------------------------
reg  [6:0] i_addr;
reg        i_start,i_read,i_write,i_wm,i_stop,i_valid;
wire       i_ready;
reg  [7:0] i_wd; reg i_wv,i_wl; wire i_wready;
wire [7:0] i_rd; wire i_rvalid; reg i_rready; wire i_rlast;
wire       i_busy, i_mack;

i2c_master u_i2c(
    .clk(clk),.rst(rst),
    .s_axis_cmd_address(i_addr),
    .s_axis_cmd_start(i_start),
    .s_axis_cmd_read(i_read),
    .s_axis_cmd_write(i_write),
    .s_axis_cmd_write_multiple(i_wm),
    .s_axis_cmd_stop(i_stop),
    .s_axis_cmd_valid(i_valid),
    .s_axis_cmd_ready(i_ready),
    .s_axis_data_tdata(i_wd),
    .s_axis_data_tvalid(i_wv),
    .s_axis_data_tready(i_wready),
    .s_axis_data_tlast(i_wl),
    .m_axis_data_tdata(i_rd),
    .m_axis_data_tvalid(i_rvalid),
    .m_axis_data_tready(i_rready),
    .m_axis_data_tlast(i_rlast),
    .scl_i(scl_i),.scl_o(scl_o),.scl_t(scl_t),
    .sda_i(sda_i),.sda_o(sda_o),.sda_t(sda_t),
    .busy(i_busy),.bus_control(),.bus_active(),
    .missed_ack(i_mack),
    .prescale(16'd67),
    .stop_on_idle(1'b0)
);
wire cf = i_valid & i_ready;
wire wf = i_wv    & i_wready;

//------------------------------------------------------------------------------
// UART TX 115200 @ 27MHz
//------------------------------------------------------------------------------
reg [7:0] u_d; reg u_send; reg u_busy;
reg [7:0] u_shift; reg [3:0] u_bit; reg [7:0] u_div; reg u_tx;
assign uart_tx=u_tx;
initial begin u_busy=0;u_tx=1;u_bit=0;u_div=0;u_shift=0;u_send=0;u_d=0; end
always @(posedge clk) begin
    if(rst) begin u_busy<=0;u_tx<=1;u_bit<=0;u_div<=0;
    end else if(!u_busy&&u_send) begin
        u_busy<=1;u_shift<=u_d;u_tx<=0;u_bit<=0;u_div<=0;
    end else if(u_busy) begin
        if(u_div<8'd233) u_div<=u_div+8'd1;
        else begin u_div<=0;
            if(u_bit<4'd8) begin u_tx<=u_shift[0];u_shift<={1'b1,u_shift[7:1]};u_bit<=u_bit+4'd1; end
            else begin u_tx<=1;u_busy<=0; end
        end
    end
end

//------------------------------------------------------------------------------
// Message sender: fill mb[0..ml-1], pulse ms=1. Wait !mbusy.
//------------------------------------------------------------------------------
reg [7:0] mb[0:79]; reg [6:0] ml; reg ms; reg mbusy; reg [6:0] mi;
initial begin mbusy=0;mi=0;ml=0;ms=0;u_send=0;u_d=0; end
always @(posedge clk) begin
    if(rst) begin mbusy<=0;u_send<=0;mi<=0;
    end else begin
        u_send<=0;
        if(!mbusy&&ms) begin mbusy<=1;mi<=0;
        end else if(mbusy&&!u_busy&&!u_send) begin
            u_d<=mb[mi]; u_send<=1;
            if(mi==ml-7'd1) mbusy<=0; else mi<=mi+7'd1;
        end
    end
end

//------------------------------------------------------------------------------
// GPS UART RX 9600 @ 27MHz
// Receives NMEA sentences, stores in gps_buf, signals gps_rdy on \n
//------------------------------------------------------------------------------
localparam GPS_DIV = 16'd2812;  // 27MHz / 9600

reg [15:0] g_div=0;
reg [3:0]  g_bit=0;
reg [7:0]  g_shift=0;
reg        g_busy=0;
reg        gps_rx_r=1;

// 2-FF sync for GPS RX
reg gps_s0=1, gps_s1=1;
always @(posedge clk) begin gps_s0<=gps_rx; gps_s1<=gps_s0; end

// NMEA sentence buffer (128 chars max)
reg [7:0]  gps_buf[0:127];
reg [6:0]  gps_wptr=0;   // write pointer
reg        gps_rdy=0;    // new sentence ready
reg        gps_ovf=0;    // overflow flag

always @(posedge clk) begin
    if(rst) begin g_div<=0;g_bit<=0;g_busy<=0;gps_wptr<=0;gps_rdy<=0; end
    else begin
        gps_rdy<=0;
        if(!g_busy) begin
            // Idle: watch for start bit (falling edge)
            if(!gps_s1) begin
                g_busy<=1;
                g_div<=GPS_DIV>>1; // sample at middle of first bit
                g_bit<=0;
                g_shift<=0;
            end
        end else begin
            if(g_div>0) g_div<=g_div-16'd1;
            else begin
                g_div<=GPS_DIV;
                if(g_bit<4'd8) begin
                    g_shift<={gps_s1,g_shift[7:1]};
                    g_bit<=g_bit+4'd1;
                end else begin
                    // Stop bit received, byte complete = g_shift
                    g_busy<=0;
                    if(g_shift==8'h0A) begin
                        // LF = end of sentence
                        gps_rdy<=1;
                        gps_wptr<=0;
                    end else if(g_shift!=8'h0D) begin
                        // Store (ignore CR)
                        if(gps_wptr<7'd127) begin
                            gps_buf[gps_wptr]<=g_shift;
                            gps_wptr<=gps_wptr+7'd1;
                        end else begin
                            gps_ovf<=1;
                            gps_wptr<=0;
                        end
                    end
                end
            end
        end
    end
end

//------------------------------------------------------------------------------
// GPS sentence parser
// Parses $GPRMC sentences when gps_rdy pulses
// Extracts: time, status, lat, lat_hem, lon, lon_hem, speed
// Stores as raw ASCII chars for direct printing
//
// $GPRMC,HHMMSS.ss,A,DDMM.MMMM,N,DDDMM.MMMM,E,SSS.S,TTT.T,DDMMYY,*XX
// field:  0       1  2 3        4 5           6 7     8     9
//------------------------------------------------------------------------------

// GPS data stored as ASCII for direct print
reg [7:0] gps_time[0:5];   // HHMMSS
reg [7:0] gps_lat[0:8];    // DDMM.MMMM
reg       gps_lat_n;        // 1=N 0=S
reg [7:0] gps_lon[0:9];    // DDDMM.MMMM
reg       gps_lon_e;        // 1=E 0=W
reg [7:0] gps_spd[0:4];    // SSS.S
reg       gps_valid=0;      // A=active

// Parser state machine -- runs asynchronously on gps_rdy
reg [6:0] pp=0;    // parse pointer into gps_buf
reg [3:0] pf=0;    // current field number
reg [3:0] fc=0;    // char index within field
reg       parsing=0;

always @(posedge clk) begin
    if(rst) begin
        parsing<=0; gps_valid<=0; pp<=0; pf<=0; fc<=0;
    end else if(gps_rdy && !parsing) begin
        // Check if sentence is $GPRMC
        if(gps_buf[0]==8'h24 &&  // $
           gps_buf[1]==8'h47 &&  // G
           gps_buf[2]==8'h50 &&  // P
           gps_buf[3]==8'h52 &&  // R
           gps_buf[4]==8'h4D &&  // M
           gps_buf[5]==8'h43) begin  // C
            parsing<=1; pp<=7'd7; pf<=4'd1; fc<=4'd0;
            // Field 0 ($GPRMC) skip -- start parsing from field 1 (time)
        end
    end else if(parsing) begin
        if(pp>=gps_wptr || gps_buf[pp]==8'h2A) begin
            // End of sentence or checksum marker
            parsing<=0;
        end else if(gps_buf[pp]==8'h2C) begin
            // Comma: advance to next field
            pp<=pp+7'd1; pf<=pf+4'd1; fc<=4'd0;
        end else begin
            // Store char into appropriate field buffer
            case(pf)
            4'd1: begin // time HHMMSS.ss -- store first 6 chars
                if(fc<4'd6 && gps_buf[pp]!=8'h2E) begin
                    gps_time[fc]<=gps_buf[pp]; fc<=fc+4'd1;
                end
                pp<=pp+7'd1;
            end
            4'd2: begin // status A/V
                gps_valid<=(gps_buf[pp]==8'h41); // 'A'
                pp<=pp+7'd1; fc<=fc+4'd1;
            end
            4'd3: begin // latitude DDMM.MMMM (9 chars including dot)
                if(fc<4'd9) begin
                    gps_lat[fc]<=gps_buf[pp]; fc<=fc+4'd1;
                end
                pp<=pp+7'd1;
            end
            4'd4: begin // N/S
                gps_lat_n<=(gps_buf[pp]==8'h4E); // 'N'
                pp<=pp+7'd1; fc<=fc+4'd1;
            end
            4'd5: begin // longitude DDDMM.MMMM (10 chars including dot)
                if(fc<4'd10) begin
                    gps_lon[fc]<=gps_buf[pp]; fc<=fc+4'd1;
                end
                pp<=pp+7'd1;
            end
            4'd6: begin // E/W
                gps_lon_e<=(gps_buf[pp]==8'h45); // 'E'
                pp<=pp+7'd1; fc<=fc+4'd1;
            end
            4'd7: begin // speed SSS.S (up to 5 chars)
                if(fc<4'd5) begin
                    gps_spd[fc]<=gps_buf[pp]; fc<=fc+4'd1;
                end
                pp<=pp+7'd1;
            end
            default: pp<=pp+7'd1;
            endcase
        end
    end
end

//------------------------------------------------------------------------------
// Decimal conversion helpers (combinational functions)
//------------------------------------------------------------------------------

// Signed 16-bit -> sign + 5 decimal digits (6 bytes: sign d4 d3 d2 d1 d0)
function [47:0] S16;
    input [15:0] v;
    reg [15:0] a;
    begin
        a = v[15] ? (~v + 16'd1) : v;
        S16[47:40] = v[15] ? 8'h2D : 8'h2B;
        S16[39:32] = 8'h30 + (a / 16'd10000); a = a % 16'd10000;
        S16[31:24] = 8'h30 + (a / 16'd1000);  a = a % 16'd1000;
        S16[23:16] = 8'h30 + (a / 16'd100);   a = a % 16'd100;
        S16[15:8]  = 8'h30 + (a / 16'd10);    a = a % 16'd10;
        S16[7:0]   = 8'h30 + a;
    end
endfunction

// Unsigned 24-bit -> 7 decimal digits
function [55:0] U24;
    input [23:0] v;
    reg [23:0] a;
    begin
        a = v;
        U24[55:48] = 8'h30 + (a / 24'd1000000); a = a % 24'd1000000;
        U24[47:40] = 8'h30 + (a / 24'd100000);  a = a % 24'd100000;
        U24[39:32] = 8'h30 + (a / 24'd10000);   a = a % 24'd10000;
        U24[31:24] = 8'h30 + (a / 24'd1000);    a = a % 24'd1000;
        U24[23:16] = 8'h30 + (a / 24'd100);     a = a % 24'd100;
        U24[15:8]  = 8'h30 + (a / 24'd10);      a = a % 24'd10;
        U24[7:0]   = 8'h30 + a;
    end
endfunction

// Unsigned 16-bit -> 5 decimal digits
function [39:0] U16;
    input [15:0] v;
    reg [15:0] a;
    begin
        a = v;
        U16[39:32] = 8'h30 + (a / 16'd10000); a = a % 16'd10000;
        U16[31:24] = 8'h30 + (a / 16'd1000);  a = a % 16'd1000;
        U16[23:16] = 8'h30 + (a / 16'd100);   a = a % 16'd100;
        U16[15:8]  = 8'h30 + (a / 16'd10);    a = a % 16'd10;
        U16[7:0]   = 8'h30 + a;
    end
endfunction

//------------------------------------------------------------------------------
// Servo Motor Sweep (0 to 180 degrees, continuous back-and-forth)
//
// 50Hz PWM @ 27MHz: period = 540,000 clocks = 20ms
// Pulse range: 0.5ms (0°) = 13,500 clocks  to  2.5ms (180°) = 67,500 clocks
// Each degree = 300 clocks of pulse width
// Angle increments/decrements by 1° every 20ms => full sweep in 3.6s
//------------------------------------------------------------------------------
reg [19:0] pwm_cnt = 0;
reg [7:0]  angle = 0;
reg        angle_dir = 1;   // 1=sweeping up (0->180), 0=sweeping down (180->0)

wire [16:0] pulse_width = 17'd13500 + {9'b0, angle} * 17'd300;
assign servo_pwm = (pwm_cnt < pulse_width) ? 1'b1 : 1'b0;

always @(posedge clk) begin
    if (rst) begin
        pwm_cnt   <= 0;
        angle     <= 0;
        angle_dir <= 1;
    end else begin
        if (pwm_cnt < 20'd539_999) begin
            pwm_cnt <= pwm_cnt + 20'd1;
        end else begin
            pwm_cnt <= 0;
            // Advance angle by 1° every 20ms
            if (angle_dir) begin
                if (angle < 8'd180) angle <= angle + 8'd1;
                else angle_dir <= 0;
            end else begin
                if (angle > 8'd0) angle <= angle - 8'd1;
                else angle_dir <= 1;
            end
        end
    end
end

//------------------------------------------------------------------------------
// Format registers (module-level, Yosys compatible)
//------------------------------------------------------------------------------
reg [47:0] f_ax,f_ay,f_az,f_gx,f_gy,f_gz;
reg [55:0] f_tp,f_pr;
reg [39:0] f_va,f_vb;
reg [39:0] f_ang;

//------------------------------------------------------------------------------
// Sensor data
//------------------------------------------------------------------------------
reg [15:0] ax,ay,az,gx,gy,gz;
reg [23:0] btp,bpr;
reg [15:0] vla,vlb;

reg xsa=0,xsb=0;
assign xshut_a=xsa; assign xshut_b=xsb;

//------------------------------------------------------------------------------
// VL53L0X init ROM
//------------------------------------------------------------------------------
reg [7:0] vr[0:7],vv[0:7];
initial begin
    vr[0]=8'h88;vv[0]=8'h00; vr[1]=8'h80;vv[1]=8'h01;
    vr[2]=8'hFF;vv[2]=8'h01; vr[3]=8'h00;vv[3]=8'h00;
    vr[4]=8'h91;vv[4]=8'h3C; vr[5]=8'h00;vv[5]=8'h01;
    vr[6]=8'hFF;vv[6]=8'h00; vr[7]=8'h80;vv[7]=8'h00;
end

reg [7:0] rb[0:13];
reg [3:0] bidx=0;

//------------------------------------------------------------------------------
// Timing
//------------------------------------------------------------------------------
localparam [26:0]
    T500MS = 27'd13_500_000,
    T200MS = 27'd5_400_000,
    T33MS  = 27'd891_000,
    T10MS  = 27'd270_000;

wire wdog = (cnt >= 27'd810_000);

//------------------------------------------------------------------------------
// FSM states
//------------------------------------------------------------------------------
localparam [6:0]
    S_BOOT        = 7'd0,
    S_MPU_W_C     = 7'd1,  S_MPU_W_D0    = 7'd2,
    S_MPU_W_D1    = 7'd3,  S_MPU_W_WAIT  = 7'd4,
    S_BMP_I_C     = 7'd5,  S_BMP_I_D0    = 7'd6,
    S_BMP_I_D1    = 7'd7,  S_BMP_I_WAIT  = 7'd8,
    S_VL_OFF      = 7'd9,  S_VL_A_ON     = 7'd10,
    S_VLA_RA_C    = 7'd11, S_VLA_RA_D0   = 7'd12,
    S_VLA_RA_D1   = 7'd13, S_VLA_RA_WAIT = 7'd14,
    S_VLA_IN_C    = 7'd15, S_VLA_IN_D0   = 7'd16,
    S_VLA_IN_D1   = 7'd17, S_VLA_IN_WAIT = 7'd18,
    S_VLA_IN_NX   = 7'd19,
    S_VLB_ON      = 7'd20, S_VLB_IN_C    = 7'd21,
    S_VLB_IN_D0   = 7'd22, S_VLB_IN_D1   = 7'd23,
    S_VLB_IN_WAIT = 7'd24, S_VLB_IN_NX   = 7'd25,
    S_BOOTMSG     = 7'd26, S_BOOTMSG_W   = 7'd27,
    S_IDLE        = 7'd28,
    S_MPU_P_C     = 7'd29, S_MPU_P_D     = 7'd30,
    S_MPU_P_WAIT  = 7'd31, S_MPU_R_C     = 7'd32,
    S_MPU_R_D     = 7'd33, S_MPU_STORE   = 7'd34,
    S_BMP_P_C     = 7'd35, S_BMP_P_D     = 7'd36,
    S_BMP_P_WAIT  = 7'd37, S_BMP_R_C     = 7'd38,
    S_BMP_R_D     = 7'd39, S_BMP_STORE   = 7'd40,
    S_VLA_T_C     = 7'd41, S_VLA_T_D0    = 7'd42,
    S_VLA_T_D1    = 7'd43, S_VLA_T_WAIT  = 7'd44,
    S_VLA_MWAIT   = 7'd45, S_VLA_P_C     = 7'd46,
    S_VLA_P_D     = 7'd47, S_VLA_P_WAIT  = 7'd48,
    S_VLA_R_C     = 7'd49, S_VLA_R_D     = 7'd50,
    S_VLA_STORE   = 7'd51,
    S_VLB_T_C     = 7'd52, S_VLB_T_D0    = 7'd53,
    S_VLB_T_D1    = 7'd54, S_VLB_T_WAIT  = 7'd55,
    S_VLB_MWAIT   = 7'd56, S_VLB_P_C     = 7'd57,
    S_VLB_P_D     = 7'd58, S_VLB_P_WAIT  = 7'd59,
    S_VLB_R_C     = 7'd60, S_VLB_R_D     = 7'd61,
    S_VLB_STORE   = 7'd62,
    S_FMT         = 7'd63,
    S_PRT_MPU     = 7'd64, S_PRT_MPU_W   = 7'd65,
    S_PRT_BMP     = 7'd66, S_PRT_BMP_W   = 7'd67,
    S_PRT_VL      = 7'd68, S_PRT_VL_W    = 7'd69,
    S_PRT_GPS     = 7'd70, S_PRT_GPS_W   = 7'd71,
    S_PAUSE       = 7'd72;

reg [6:0] state=S_BOOT;
reg [26:0] cnt=0;
reg [2:0]  vi=0;

initial begin
    i_addr=0;i_start=0;i_read=0;i_write=0;i_wm=0;i_stop=0;i_valid=0;
    i_wd=0;i_wv=0;i_wl=0;i_rready=0;
    ms=0;ml=0;
    ax=0;ay=0;az=0;gx=0;gy=0;gz=0;
    btp=0;bpr=0;vla=0;vlb=0;vi=0;bidx=0;
    f_ax=0;f_ay=0;f_az=0;f_gx=0;f_gy=0;f_gz=0;
    f_tp=0;f_pr=0;f_va=0;f_vb=0;f_ang=0;
end

//------------------------------------------------------------------------------
// Main FSM
//------------------------------------------------------------------------------
always @(posedge clk) begin
    if(rst) begin
        state<=S_BOOT; cnt<=0;
        i_valid<=0; i_wv<=0; i_rready<=0;
        ms<=0; xsa<=0; xsb<=0;
    end else begin
        i_valid<=0; i_wv<=0; ms<=0;
        cnt<=cnt+27'd1;

        case(state)

        S_BOOT: begin
            xsa<=0; xsb<=0;
            if(cnt>=T500MS) begin cnt<=0; state<=S_MPU_W_C; end
        end

        //======================================================================
        // MPU6050 wake: write 0x00 to register 0x6B
        //======================================================================
        S_MPU_W_C: begin
            i_addr<=7'h68;i_start<=1;i_read<=0;i_write<=0;i_wm<=1;i_stop<=1;i_valid<=1;
            if(cf||wdog) begin cnt<=0; state<=S_MPU_W_D0; end
        end
        S_MPU_W_D0: begin
            i_wd<=8'h6B;i_wl<=0;i_wv<=1;
            if(wf||wdog) begin cnt<=0; state<=S_MPU_W_D1; end
        end
        S_MPU_W_D1: begin
            i_wd<=8'h00;i_wl<=1;i_wv<=1;
            if(wf||wdog) begin cnt<=0; state<=S_MPU_W_WAIT; end
        end
        S_MPU_W_WAIT: begin
            if(!i_busy||wdog) begin cnt<=0; state<=S_BMP_I_C; end
        end

        //======================================================================
        // BMP280 init: write 0xB7 to register 0xF4
        //======================================================================
        S_BMP_I_C: begin
            i_addr<=7'h76;i_start<=1;i_read<=0;i_write<=0;i_wm<=1;i_stop<=1;i_valid<=1;
            if(cf||wdog) begin cnt<=0; state<=S_BMP_I_D0; end
        end
        S_BMP_I_D0: begin
            i_wd<=8'hF4;i_wl<=0;i_wv<=1;
            if(wf||wdog) begin cnt<=0; state<=S_BMP_I_D1; end
        end
        S_BMP_I_D1: begin
            i_wd<=8'hB7;i_wl<=1;i_wv<=1;
            if(wf||wdog) begin cnt<=0; state<=S_BMP_I_WAIT; end
        end
        S_BMP_I_WAIT: begin
            if(!i_busy||wdog) begin cnt<=0; state<=S_VL_OFF; end
        end

        //======================================================================
        // VL53L0X XSHUT sequencing
        //======================================================================
        S_VL_OFF: begin
            xsa<=0;xsb<=0;
            if(cnt>=T10MS) begin cnt<=0; state<=S_VL_A_ON; end
        end
        S_VL_A_ON: begin
            xsa<=1;xsb<=0;
            if(cnt>=T10MS) begin cnt<=0; state<=S_VLA_RA_C; end
        end

        // VLA address reassign (0x29 -> 0x30)
        S_VLA_RA_C: begin
            i_addr<=7'h29;i_start<=1;i_read<=0;i_write<=0;i_wm<=1;i_stop<=1;i_valid<=1;
            if(cf||wdog) begin cnt<=0; state<=S_VLA_RA_D0; end
        end
        S_VLA_RA_D0: begin
            i_wd<=8'h8A;i_wl<=0;i_wv<=1;
            if(wf||wdog) begin cnt<=0; state<=S_VLA_RA_D1; end
        end
        S_VLA_RA_D1: begin
            i_wd<=8'h30;i_wl<=1;i_wv<=1;
            if(wf||wdog) begin cnt<=0; state<=S_VLA_RA_WAIT; end
        end
        S_VLA_RA_WAIT: begin
            if(!i_busy||wdog) begin vi<=0; cnt<=0; state<=S_VLA_IN_C; end
        end

        // VLA init ROM (8 register writes at address 0x30)
        S_VLA_IN_C: begin
            i_addr<=7'h30;i_start<=1;i_read<=0;i_write<=0;i_wm<=1;i_stop<=1;i_valid<=1;
            if(cf||wdog) begin cnt<=0; state<=S_VLA_IN_D0; end
        end
        S_VLA_IN_D0: begin
            i_wd<=vr[vi];i_wl<=0;i_wv<=1;
            if(wf||wdog) begin cnt<=0; state<=S_VLA_IN_D1; end
        end
        S_VLA_IN_D1: begin
            i_wd<=vv[vi];i_wl<=1;i_wv<=1;
            if(wf||wdog) begin cnt<=0; state<=S_VLA_IN_WAIT; end
        end
        S_VLA_IN_WAIT: begin
            if(!i_busy||wdog) begin cnt<=0; state<=S_VLA_IN_NX; end
        end
        S_VLA_IN_NX: begin
            if(vi==3'd7) begin cnt<=0; state<=S_VLB_ON; end
            else begin vi<=vi+3'd1; cnt<=0; state<=S_VLA_IN_C; end
        end

        // VLB enable + init (at default address 0x29)
        S_VLB_ON: begin
            xsb<=1;
            if(cnt>=T10MS) begin vi<=0; cnt<=0; state<=S_VLB_IN_C; end
        end
        S_VLB_IN_C: begin
            i_addr<=7'h29;i_start<=1;i_read<=0;i_write<=0;i_wm<=1;i_stop<=1;i_valid<=1;
            if(cf||wdog) begin cnt<=0; state<=S_VLB_IN_D0; end
        end
        S_VLB_IN_D0: begin
            i_wd<=vr[vi];i_wl<=0;i_wv<=1;
            if(wf||wdog) begin cnt<=0; state<=S_VLB_IN_D1; end
        end
        S_VLB_IN_D1: begin
            i_wd<=vv[vi];i_wl<=1;i_wv<=1;
            if(wf||wdog) begin cnt<=0; state<=S_VLB_IN_WAIT; end
        end
        S_VLB_IN_WAIT: begin
            if(!i_busy||wdog) begin cnt<=0; state<=S_VLB_IN_NX; end
        end
        S_VLB_IN_NX: begin
            if(vi==3'd7) begin cnt<=0; state<=S_BOOTMSG; end
            else begin vi<=vi+3'd1; cnt<=0; state<=S_VLB_IN_C; end
        end

        //======================================================================
        // Boot message "BOOT OK\r\n"
        //======================================================================
        S_BOOTMSG: begin
            if(!mbusy) begin
                mb[0]<=8'h42;mb[1]<=8'h4F;mb[2]<=8'h4F;mb[3]<=8'h54;
                mb[4]<=8'h20;mb[5]<=8'h4F;mb[6]<=8'h4B;
                mb[7]<=8'h0D;mb[8]<=8'h0A;
                ml<=7'd9; ms<=1; state<=S_BOOTMSG_W;
            end
        end
        S_BOOTMSG_W: begin
            if(!mbusy) begin cnt<=0; state<=S_IDLE; end
        end

        //======================================================================
        // Idle: wait 200ms between polling cycles
        //======================================================================
        S_IDLE: begin
            if(cnt>=T200MS) begin cnt<=0; state<=S_MPU_P_C; end
        end

        //======================================================================
        // MPU6050 read 14 bytes from register 0x3B
        //======================================================================
        S_MPU_P_C: begin
            i_addr<=7'h68;i_start<=1;i_read<=0;i_write<=1;i_wm<=0;i_stop<=0;i_valid<=1;
            if(cf||wdog) begin cnt<=0; state<=S_MPU_P_D; end
        end
        S_MPU_P_D: begin
            i_wd<=8'h3B;i_wl<=1;i_wv<=1;
            if(wf||wdog) begin cnt<=0; state<=S_MPU_P_WAIT; end
        end
        S_MPU_P_WAIT: begin
            if(!i_busy||wdog) begin bidx<=0; cnt<=0; state<=S_MPU_R_C; end
        end
        S_MPU_R_C: begin
            i_addr<=7'h68;i_start<=0;i_read<=1;i_write<=0;i_wm<=0;
            i_stop<=(bidx==4'd13)?1'b1:1'b0;
            i_valid<=1;
            if(cf||wdog) begin i_rready<=1; cnt<=0; state<=S_MPU_R_D; end
        end
        S_MPU_R_D: begin
            i_rready<=1;
            if(i_rvalid) begin
                i_rready<=0; rb[bidx]<=i_rd;
                if(bidx==4'd13) begin cnt<=0; state<=S_MPU_STORE; end
                else begin bidx<=bidx+4'd1; cnt<=0; state<=S_MPU_R_C; end
            end else if(wdog) begin i_rready<=0; cnt<=0; state<=S_MPU_STORE; end
        end
        S_MPU_STORE: begin
            ax<={rb[0],rb[1]};ay<={rb[2],rb[3]};az<={rb[4],rb[5]};
            gx<={rb[8],rb[9]};gy<={rb[10],rb[11]};gz<={rb[12],rb[13]};
            cnt<=0; state<=S_BMP_P_C;
        end

        //======================================================================
        // BMP280 read 6 bytes from register 0xF7
        //======================================================================
        S_BMP_P_C: begin
            i_addr<=7'h76;i_start<=1;i_read<=0;i_write<=1;i_wm<=0;i_stop<=0;i_valid<=1;
            if(cf||wdog) begin cnt<=0; state<=S_BMP_P_D; end
        end
        S_BMP_P_D: begin
            i_wd<=8'hF7;i_wl<=1;i_wv<=1;
            if(wf||wdog) begin cnt<=0; state<=S_BMP_P_WAIT; end
        end
        S_BMP_P_WAIT: begin
            if(!i_busy||wdog) begin bidx<=0; cnt<=0; state<=S_BMP_R_C; end
        end
        S_BMP_R_C: begin
            i_addr<=7'h76;i_start<=0;i_read<=1;i_write<=0;i_wm<=0;
            i_stop<=(bidx==4'd5)?1'b1:1'b0;
            i_valid<=1;
            if(cf||wdog) begin i_rready<=1; cnt<=0; state<=S_BMP_R_D; end
        end
        S_BMP_R_D: begin
            i_rready<=1;
            if(i_rvalid) begin
                i_rready<=0; rb[bidx]<=i_rd;
                if(bidx==4'd5) begin cnt<=0; state<=S_BMP_STORE; end
                else begin bidx<=bidx+4'd1; cnt<=0; state<=S_BMP_R_C; end
            end else if(wdog) begin i_rready<=0; cnt<=0; state<=S_BMP_STORE; end
        end
        S_BMP_STORE: begin
            bpr<={rb[0],rb[1],rb[2]};
            btp<={rb[3],rb[4],rb[5]};
            cnt<=0; state<=S_VLA_T_C;
        end

        //======================================================================
        // VL53L0X-A: trigger single-shot, wait 33ms, read 2 bytes from 0x1E
        //======================================================================
        S_VLA_T_C: begin
            i_addr<=7'h30;i_start<=1;i_read<=0;i_write<=0;i_wm<=1;i_stop<=1;i_valid<=1;
            if(cf||wdog) begin cnt<=0; state<=S_VLA_T_D0; end
        end
        S_VLA_T_D0: begin
            i_wd<=8'h00;i_wl<=0;i_wv<=1;
            if(wf||wdog) begin cnt<=0; state<=S_VLA_T_D1; end
        end
        S_VLA_T_D1: begin
            i_wd<=8'h01;i_wl<=1;i_wv<=1;
            if(wf||wdog) begin cnt<=0; state<=S_VLA_T_WAIT; end
        end
        S_VLA_T_WAIT: begin
            if(!i_busy||wdog) begin cnt<=0; state<=S_VLA_MWAIT; end
        end
        S_VLA_MWAIT: begin
            if(cnt>=T33MS) begin cnt<=0; state<=S_VLA_P_C; end
        end
        S_VLA_P_C: begin
            i_addr<=7'h30;i_start<=1;i_read<=0;i_write<=1;i_wm<=0;i_stop<=0;i_valid<=1;
            if(cf||wdog) begin cnt<=0; state<=S_VLA_P_D; end
        end
        S_VLA_P_D: begin
            i_wd<=8'h1E;i_wl<=1;i_wv<=1;
            if(wf||wdog) begin cnt<=0; state<=S_VLA_P_WAIT; end
        end
        S_VLA_P_WAIT: begin
            if(!i_busy||wdog) begin bidx<=0; cnt<=0; state<=S_VLA_R_C; end
        end
        S_VLA_R_C: begin
            i_addr<=7'h30;i_start<=0;i_read<=1;i_write<=0;i_wm<=0;
            i_stop<=(bidx==4'd1)?1'b1:1'b0;
            i_valid<=1;
            if(cf||wdog) begin i_rready<=1; cnt<=0; state<=S_VLA_R_D; end
        end
        S_VLA_R_D: begin
            i_rready<=1;
            if(i_rvalid) begin
                i_rready<=0; rb[bidx]<=i_rd;
                if(bidx==4'd1) begin cnt<=0; state<=S_VLA_STORE; end
                else begin bidx<=bidx+4'd1; cnt<=0; state<=S_VLA_R_C; end
            end else if(wdog) begin i_rready<=0; cnt<=0; state<=S_VLA_STORE; end
        end
        S_VLA_STORE: begin
            vla<={rb[0],rb[1]};
            cnt<=0; state<=S_VLB_T_C;
        end

        //======================================================================
        // VL53L0X-B: trigger single-shot, wait 33ms, read 2 bytes from 0x1E
        //======================================================================
        S_VLB_T_C: begin
            i_addr<=7'h29;i_start<=1;i_read<=0;i_write<=0;i_wm<=1;i_stop<=1;i_valid<=1;
            if(cf||wdog) begin cnt<=0; state<=S_VLB_T_D0; end
        end
        S_VLB_T_D0: begin
            i_wd<=8'h00;i_wl<=0;i_wv<=1;
            if(wf||wdog) begin cnt<=0; state<=S_VLB_T_D1; end
        end
        S_VLB_T_D1: begin
            i_wd<=8'h01;i_wl<=1;i_wv<=1;
            if(wf||wdog) begin cnt<=0; state<=S_VLB_T_WAIT; end
        end
        S_VLB_T_WAIT: begin
            if(!i_busy||wdog) begin cnt<=0; state<=S_VLB_MWAIT; end
        end
        S_VLB_MWAIT: begin
            if(cnt>=T33MS) begin cnt<=0; state<=S_VLB_P_C; end
        end
        S_VLB_P_C: begin
            i_addr<=7'h29;i_start<=1;i_read<=0;i_write<=1;i_wm<=0;i_stop<=0;i_valid<=1;
            if(cf||wdog) begin cnt<=0; state<=S_VLB_P_D; end
        end
        S_VLB_P_D: begin
            i_wd<=8'h1E;i_wl<=1;i_wv<=1;
            if(wf||wdog) begin cnt<=0; state<=S_VLB_P_WAIT; end
        end
        S_VLB_P_WAIT: begin
            if(!i_busy||wdog) begin bidx<=0; cnt<=0; state<=S_VLB_R_C; end
        end
        S_VLB_R_C: begin
            i_addr<=7'h29;i_start<=0;i_read<=1;i_write<=0;i_wm<=0;
            i_stop<=(bidx==4'd1)?1'b1:1'b0;
            i_valid<=1;
            if(cf||wdog) begin i_rready<=1; cnt<=0; state<=S_VLB_R_D; end
        end
        S_VLB_R_D: begin
            i_rready<=1;
            if(i_rvalid) begin
                i_rready<=0; rb[bidx]<=i_rd;
                if(bidx==4'd1) begin cnt<=0; state<=S_VLB_STORE; end
                else begin bidx<=bidx+4'd1; cnt<=0; state<=S_VLB_R_C; end
            end else if(wdog) begin i_rready<=0; cnt<=0; state<=S_VLB_STORE; end
        end
        S_VLB_STORE: begin
            vlb<={rb[0],rb[1]};
            cnt<=0; state<=S_FMT;
        end

        //======================================================================
        // Format: convert all sensor values + angle to decimal strings
        //======================================================================
        S_FMT: begin
            f_ax<=S16(ax); f_ay<=S16(ay); f_az<=S16(az);
            f_gx<=S16(gx); f_gy<=S16(gy); f_gz<=S16(gz);
            f_tp<=U24(btp[23:4]>>0);
            f_pr<=U24(bpr[23:4]>>0);
            f_va<=U16(vla);
            f_vb<=U16(vlb);
            f_ang<=U16({8'b0, angle});
            state<=S_PRT_MPU;
        end

        //======================================================================
        // Print MPU: AX:+DDDDD AY:+DDDDD AZ:+DDDDD GX:+DDDDD GY:+DDDDD GZ:+DDDDD\r\n
        //======================================================================
        S_PRT_MPU: begin
            if(!mbusy) begin
                mb[0] <=8'h41;mb[1] <=8'h58;mb[2] <=8'h3A; // AX:
                mb[3] <=f_ax[47:40];mb[4] <=f_ax[39:32];   // sign+d4
                mb[5] <=f_ax[31:24];mb[6] <=f_ax[23:16];   // d3 d2
                mb[7] <=f_ax[15:8]; mb[8] <=f_ax[7:0];     // d1 d0
                mb[9] <=8'h20;
                mb[10]<=8'h41;mb[11]<=8'h59;mb[12]<=8'h3A; // AY:
                mb[13]<=f_ay[47:40];mb[14]<=f_ay[39:32];
                mb[15]<=f_ay[31:24];mb[16]<=f_ay[23:16];
                mb[17]<=f_ay[15:8]; mb[18]<=f_ay[7:0];
                mb[19]<=8'h20;
                mb[20]<=8'h41;mb[21]<=8'h5A;mb[22]<=8'h3A; // AZ:
                mb[23]<=f_az[47:40];mb[24]<=f_az[39:32];
                mb[25]<=f_az[31:24];mb[26]<=f_az[23:16];
                mb[27]<=f_az[15:8]; mb[28]<=f_az[7:0];
                mb[29]<=8'h20;
                mb[30]<=8'h47;mb[31]<=8'h58;mb[32]<=8'h3A; // GX:
                mb[33]<=f_gx[47:40];mb[34]<=f_gx[39:32];
                mb[35]<=f_gx[31:24];mb[36]<=f_gx[23:16];
                mb[37]<=f_gx[15:8]; mb[38]<=f_gx[7:0];
                mb[39]<=8'h20;
                mb[40]<=8'h47;mb[41]<=8'h59;mb[42]<=8'h3A; // GY:
                mb[43]<=f_gy[47:40];mb[44]<=f_gy[39:32];
                mb[45]<=f_gy[31:24];mb[46]<=f_gy[23:16];
                mb[47]<=f_gy[15:8]; mb[48]<=f_gy[7:0];
                mb[49]<=8'h20;
                mb[50]<=8'h47;mb[51]<=8'h5A;mb[52]<=8'h3A; // GZ:
                mb[53]<=f_gz[47:40];mb[54]<=f_gz[39:32];
                mb[55]<=f_gz[31:24];mb[56]<=f_gz[23:16];
                mb[57]<=f_gz[15:8]; mb[58]<=f_gz[7:0];
                mb[59]<=8'h0D;mb[60]<=8'h0A;
                ml<=7'd61; ms<=1; state<=S_PRT_MPU_W;
            end
        end
        S_PRT_MPU_W: begin
            if(!mbusy) state<=S_PRT_BMP;
        end

        //======================================================================
        // Print BMP: TP:DDDDDDD PR:DDDDDDD\r\n
        //======================================================================
        S_PRT_BMP: begin
            if(!mbusy) begin
                mb[0]<=8'h54;mb[1]<=8'h50;mb[2]<=8'h3A; // TP:
                mb[3]<=f_tp[55:48];mb[4]<=f_tp[47:40];
                mb[5]<=f_tp[39:32];mb[6]<=f_tp[31:24];
                mb[7]<=f_tp[23:16];mb[8]<=f_tp[15:8];mb[9]<=f_tp[7:0];
                mb[10]<=8'h20;
                mb[11]<=8'h50;mb[12]<=8'h52;mb[13]<=8'h3A; // PR:
                mb[14]<=f_pr[55:48];mb[15]<=f_pr[47:40];
                mb[16]<=f_pr[39:32];mb[17]<=f_pr[31:24];
                mb[18]<=f_pr[23:16];mb[19]<=f_pr[15:8];mb[20]<=f_pr[7:0];
                mb[21]<=8'h0D;mb[22]<=8'h0A;
                ml<=7'd23; ms<=1; state<=S_PRT_BMP_W;
            end
        end
        S_PRT_BMP_W: begin
            if(!mbusy) state<=S_PRT_VL;
        end

        //======================================================================
        // Print VL + Servo Angle: VA:DDDDD VB:DDDDD SA:DDD\r\n
        //======================================================================
        S_PRT_VL: begin
            if(!mbusy) begin
                mb[0]<=8'h56;mb[1]<=8'h41;mb[2]<=8'h3A; // VA:
                mb[3]<=f_va[39:32];mb[4]<=f_va[31:24];
                mb[5]<=f_va[23:16];mb[6]<=f_va[15:8];mb[7]<=f_va[7:0];
                mb[8]<=8'h20;
                mb[9]<=8'h56;mb[10]<=8'h42;mb[11]<=8'h3A; // VB:
                mb[12]<=f_vb[39:32];mb[13]<=f_vb[31:24];
                mb[14]<=f_vb[23:16];mb[15]<=f_vb[15:8];mb[16]<=f_vb[7:0];
                mb[17]<=8'h20;
                mb[18]<=8'h53;mb[19]<=8'h41;mb[20]<=8'h3A; // SA:
                mb[21]<=f_ang[23:16];mb[22]<=f_ang[15:8];mb[23]<=f_ang[7:0]; // 3-digit angle
                mb[24]<=8'h0D;mb[25]<=8'h0A;
                ml<=7'd26; ms<=1; state<=S_PRT_VL_W;
            end
        end
        S_PRT_VL_W: begin
            if(!mbusy) state<=S_PRT_GPS;
        end

        //======================================================================
        // Print GPS: GP:HHMMSS LA:DDMM.MMMM[N] LO:DDDMM.MMMM[E] SP:DDD.D\r\n
        // or GP:NOFIX if gps_valid=0
        //======================================================================
        S_PRT_GPS: begin
            if(!mbusy) begin
                if(!gps_valid) begin
                    // "GP:NOFIX\r\n"
                    mb[0]<=8'h47;mb[1]<=8'h50;mb[2]<=8'h3A; // GP:
                    mb[3]<=8'h4E;mb[4]<=8'h4F;              // NO
                    mb[5]<=8'h46;mb[6]<=8'h49;mb[7]<=8'h58; // FIX
                    mb[8]<=8'h0D;mb[9]<=8'h0A;
                    ml<=7'd10;
                end else begin
                    // "GP:HHMMSS LA:DDMM.MMMM[N/S] LO:DDDMM.MMMM[E/W] SP:DDD.D\r\n"
                    mb[0]<=8'h47;mb[1]<=8'h50;mb[2]<=8'h3A; // GP:
                    mb[3]<=gps_time[0];mb[4]<=gps_time[1];  // HH
                    mb[5]<=gps_time[2];mb[6]<=gps_time[3];  // MM
                    mb[7]<=gps_time[4];mb[8]<=gps_time[5];  // SS
                    mb[9]<=8'h20;
                    mb[10]<=8'h4C;mb[11]<=8'h41;mb[12]<=8'h3A; // LA:
                    mb[13]<=gps_lat[0];mb[14]<=gps_lat[1];  // DD
                    mb[15]<=gps_lat[2];mb[16]<=gps_lat[3];  // MM
                    mb[17]<=gps_lat[4];                      // .
                    mb[18]<=gps_lat[5];mb[19]<=gps_lat[6];  // MM
                    mb[20]<=gps_lat[7];mb[21]<=gps_lat[8];  // MM
                    mb[22]<=gps_lat_n?8'h4E:8'h53;          // N/S
                    mb[23]<=8'h20;
                    mb[24]<=8'h4C;mb[25]<=8'h4F;mb[26]<=8'h3A; // LO:
                    mb[27]<=gps_lon[0];mb[28]<=gps_lon[1];  // DDD
                    mb[29]<=gps_lon[2];mb[30]<=gps_lon[3];  // MM
                    mb[31]<=gps_lon[4];                      // .
                    mb[32]<=gps_lon[5];mb[33]<=gps_lon[6];  // MM
                    mb[34]<=gps_lon[7];mb[35]<=gps_lon[8];  // MM
                    mb[36]<=gps_lon[9];                      // M
                    mb[37]<=gps_lon_e?8'h45:8'h57;          // E/W
                    mb[38]<=8'h20;
                    mb[39]<=8'h53;mb[40]<=8'h50;mb[41]<=8'h3A; // SP:
                    mb[42]<=gps_spd[0];mb[43]<=gps_spd[1];  // DDD
                    mb[44]<=gps_spd[2];mb[45]<=gps_spd[3];  // .D
                    mb[46]<=gps_spd[4];
                    mb[47]<=8'h0D;mb[48]<=8'h0A;
                    ml<=7'd49;
                end
                ms<=1; state<=S_PRT_GPS_W;
            end
        end
        S_PRT_GPS_W: begin
            if(!mbusy) begin cnt<=0; state<=S_PAUSE; end
        end

        //======================================================================
        // Pause 200ms then restart sensor polling loop
        //======================================================================
        S_PAUSE: begin
            if(cnt>=T200MS) begin cnt<=0; state<=S_IDLE; end
        end

        default: begin state<=S_BOOT; cnt<=0; end
        endcase
    end
end

//------------------------------------------------------------------------------
// LEDs
//------------------------------------------------------------------------------
reg [24:0] hbc=0; reg hb=0;
always @(posedge clk)
    if(hbc==25'd13_500_000) begin hbc<=0;hb<=~hb; end
    else hbc<=hbc+25'd1;

assign led[0]=~(state>=S_IDLE);
assign led[1]=~i_busy;
assign led[2]=~i_mack;
assign led[3]=~mbusy;
assign led[4]=~gps_valid;   // on = GPS fix acquired
assign led[5]=~hb;
endmodule