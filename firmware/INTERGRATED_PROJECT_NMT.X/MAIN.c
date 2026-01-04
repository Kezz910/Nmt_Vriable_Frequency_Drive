// ============= NGUYEN MINH TUAN - 42101451 =====================
// ================= INTERGRATED PROJECT =========================
// ======== SYSTEM HEADER ===============
#define FCY 30000000UL
#include <xc.h>
#include <libpic30.h>
#include <stdint.h>

// =============APPLICATION HEADER =========================
#include "ssd1306.h"
#include "oled_ui.h"
#include "uart.h"

// =================== Configuration =================
_FOSC(CSW_FSCM_OFF & FRC_PLL16);   // Fosc = 7.5*16=120MHz, Fcy=30MHz
_FWDT(WDT_OFF);
_FBORPOR(MCLR_DIS);

extern volatile uint32_t time_ms;
// ======================== global variable ================== 
static volatile uint8_t  cut1 = 0, cut2 = 20, cut3 = 40; // 120°
static volatile float    g_fout_hz = 0.0f;
static volatile float    g_scale   = 0.0f;               // = f/60 for ISR 

// Sine table (60 var )
static const uint16_t sine_table[60] = {
  1500,1626,1750,1870,1988,2100,2206,2302,2392,2470,2540,2596,
  2642,2674,2694,2700,2694,2674,2642,2596,2540,2470,2392,2302,
  2206,2100,1988,1870,1750,1626,1500,1374,1250,1130,1012, 900,
   794, 698, 608, 530, 460, 404, 358, 326, 306, 300, 306, 326,
   358, 404, 460, 530, 608, 698, 794, 900,1012,1130,1250,1374 };

// =================== QEI ===================
volatile float rpm = 0.0f; 
static float  Ts  = 0.01f;    // 10 ms

// =================== FUNCTION CREATES PWM 10KZ ===================

static void timer1_init(void) {
    T1CON = 0; 
    TMR1  = 0;
    T1CONbits.TCKPS = 1;     // prescale 1:8
    PR1 = 1041;              // 60 Hz => 62500/60 - 1
    _T1IP = 5;
    _T1IF = 0;
    _T1IE = 1;
    T1CONbits.TON = 1;
}
//================== HANDLE SPEED_SET SIGNAL ==================
static void T1_PROCESSING(int16_t speed_set) {
    
    if(speed_set<=0)
    {
        g_fout_hz=0;
        g_scale=0;             
        return;                
    }    
    
    float fout = ((speed_set * 4.0f) / 120.0f);

    uint16_t PR1_new = (uint16_t)(62500.0f / fout - 1.0f); 

    static uint16_t PR1_old = 0xFFFF;
    if ((PR1_new > (PR1_old + 2)) || (PR1_new + 2 < PR1_old)) {
        _T1IE = 0;
        T1CONbits.TON = 0;
        PR1 = PR1_new;
        TMR1 = 0;
        _T1IF = 0;
        T1CONbits.TON = 1;
        _T1IE = 1;
        PR1_old = PR1_new;
    }

    g_fout_hz = fout;
    g_scale   = fout * (1.0f/54.0f);  
}

//==================== INITIALIZE MCPWM =============
static void mcpwm_init(void) {
    PTCONbits.PTEN   = 0;
    PTCONbits.PTCKPS = 0b00;     // 1:1
    PTCONbits.PTMOD  = 0b10;     // Up/Down
    PTCONbits.PTOPS  = 0;
    PTPER            = 1500;     // 10 kHz (center-aligned)
    PTMR             = 0;

    PWMCON1bits.PMOD1 = 0;  PWMCON1bits.PEN1H = 1;  PWMCON1bits.PEN1L = 1;
    PWMCON1bits.PMOD2 = 0;  PWMCON1bits.PEN2H = 1;  PWMCON1bits.PEN2L = 1;
    PWMCON1bits.PMOD3 = 0;  PWMCON1bits.PEN3H = 1;  PWMCON1bits.PEN3L = 1;

    PWMCON2bits.UDIS  = 0;
    PWMCON2bits.IUE   = 0;
    PWMCON2bits.OSYNC = 1;

    DTCON1bits.DTAPS = 0b10; // 4*Tcy
    DTCON1bits.DTA   = 8;

    PTCONbits.PTEN = 1;
}

static uint16_t VF_CONTROL(uint8_t e, float scale) {
    int32_t y = (int32_t)sine_table[e] - 1500;
    y = 1500 + (int32_t)(scale * y);
    if (y < 0) y = 0;
    if (y > 3000) y = 3000;
    return (uint16_t)y;
}
//============= INITIALIZE ENCODER MODULE ===========
static void QEI_init(void)
{
    ADPCFGbits.PCFG4 = 1; // RB4 digital
    ADPCFGbits.PCFG5 = 1; // RB5 digital
    TRISBbits.TRISB4 = 1; // input signal from encoder 
    TRISBbits.TRISB5 = 1; // input signal from encoder 
    
    DFLTCON = 0x0000;
    MAXCNT = 0xFFFF;
    POSCNT = 0x0000;
    
    QEICON = 0;
    QEICONbits.QEIM = 0b111; // 4x, no index
    
    IFS2bits.QEIIF = 0;
    IEC2bits.QEIIE = 0;   // ?o theo Timer2
}

static void timer2_init (void) // 10 ms to calculate encoder 
{
    T2CON = 0; 
    TMR2  = 0; 
    T2CONbits.TCKPS = 0b10; // 1:64
    PR2   = 4688;           // ~10 ms
    IPC1bits.T2IP = 1;
    IFS0bits.T2IF = 0; 
    IEC0bits.T2IE = 1; 
    T2CONbits.TON = 1; 
}
volatile uint32_t tick=0;

void __attribute__((__interrupt__, __auto_psv__)) _T3Interrupt(void)
{
    IFS0bits.T3IF = 0;
    tick++;
}
void timer3_init(void)
{
    T3CONbits.TCKPS = 0b10;   // 1:64
    PR3 = 468;                // ~1 ms @ 30MHz
    TMR3 = 0;
    IFS0bits.T3IF = 0;
    IEC0bits.T3IE = 1;
    T3CONbits.TON = 1;
}

//============================ AGORITHM ==========================
#define MODE_FAR 0
#define MODE_NEAR 1
#define THRESHOLD 200 // nguong de tach biet mode FAR va NEAR 
#define ERROR_MIN 30 // tuc la 10hz toi thieu 300rpm thi ERROR_MIN la 30 
#define ERROR_RATIO 0.2f //10% set_point 

static float  errorsum = 0.0f;
volatile float kp_far=0.25f;
volatile float ki_far =0.06f;

volatile float kp_near=0.016f;
volatile float ki_near=0.148f;  

static volatile uint8_t pi_mode=MODE_FAR;
static int16_t speed_cmd=300; // speed from HMI , díplay OLED  
static int16_t speed_set=300;
static int16_t last_speed=300; 

static volatile int8_t g_dir = +1; // clarify the direction 

// ================= Called when update new speed value =============
// new_speed_cmd: setpoint sign - unsign 
static void PI_NEW_SETPOINT(int16_t new_speed_cmd)
{
    speed_cmd = new_speed_cmd;
    if (new_speed_cmd >= 0)
        g_dir = +1;
    else
        g_dir = -1;
    
    int16_t new_speed = new_speed_cmd;
    if (new_speed < 0)
        new_speed = -new_speed;

    int16_t step = new_speed - last_speed;
    if (step < 0) step = -step;

    last_speed = new_speed;
    speed_set  = new_speed;

    // reset intergral 
    errorsum = 0.0f;
    if (step >= THRESHOLD)
    {
        pi_mode = MODE_FAR;
    }
    else
    {
        pi_mode = MODE_NEAR;
    }
}

// =================== PI ===================
void agorithm_PI(void)   /// main
{
    float rpm_used = rpm;
    if (rpm_used < 0.0f) rpm_used = -rpm_used;
    float error = (float)speed_set - rpm_used;
    // ========== FAR-> NEAR when error gain around 10% compared to setpoint =====
    if(pi_mode==MODE_FAR)
    { 
        float abs_error=(error>=0.0f) ? error : -error; 
        
        float thr = ERROR_RATIO * (float)speed_set; // 0.1 = 10%
        if(thr<30) thr=30;  // at least 30 
        
        if((speed_set>0) && (abs_error <thr))
        {
            pi_mode = MODE_NEAR; 
            errorsum = 0.0f; // get rid of old intergral , avoid overshoot 
        }        
    }    
    
    float kp_use,ki_use; 
    
    if(pi_mode==MODE_FAR)
    {
        kp_use=kp_far;
        ki_use=ki_far;
    }    
    else  
    {
        kp_use=kp_near;
        ki_use=ki_near;
    }    
    
    errorsum += error * Ts;
    
    if (errorsum > 1000.0f) { errorsum = 1000.0f; }
    if (errorsum < -1000.0f){ errorsum = -1000.0f; }
   
    float adjustment = kp_use*error + ki_use*errorsum; 
    float speed_PI = (float)speed_set + adjustment;

    if (speed_PI <= 0.0f)    speed_PI = 0.0f;
    if (speed_PI >= 1800.0f) speed_PI = 1800.0f;
    
    T1_PROCESSING((int16_t)speed_PI);
    
}

// =================== ISR ===================
void __attribute__((__interrupt__, __auto_psv__)) _T2Interrupt(void)
{
    IFS0bits.T2IF = 0;
    static int16_t pre = 0; 
    int16_t now    = POSCNT; 
    int16_t xunght = now - pre; 
    pre = now; 
    rpm = (float)(xunght * 60.0f) / (4000.0f * Ts);
}

void __attribute__((__interrupt__, __auto_psv__)) _T1Interrupt(void) {
    _T1IF = 0;

    if (g_scale <= 0.0f) 
    {
        PDC1 = 0;
        PDC2 = 0;
        PDC3 = 0;
        return;
    }

    float scale = g_scale;
    PDC1 = VF_CONTROL(cut1, scale);
    PDC2 = VF_CONTROL(cut2, scale);
    PDC3 = VF_CONTROL(cut3, scale);

    if (g_dir >= 0)
    {
        if (++cut1 >= 60) cut1 = 0;
        if (++cut2 >= 60) cut2 = 0;
        if (++cut3 >= 60) cut3 = 0;
    }
    else
    {
        if (cut1 == 0) cut1 = 59; else --cut1;
        if (cut2 == 0) cut2 = 59; else --cut2;
        if (cut3 == 0) cut3 = 59; else --cut3;
    }
}




// ====================== OLED UI ======================
volatile int32_t g_set_rpm_ui   = 0;
volatile int32_t g_speed_rpm_ui = 0;
volatile uint32_t  g_error_pct_ui = 0;
volatile uint32_t g_mode_ui    = 0;

volatile uint32_t g_kp1_ui = 0;
volatile uint32_t g_ki1_ui = 0;
volatile uint32_t g_kp2_ui = 0;
volatile uint32_t g_ki2_ui = 0;

static uint32_t last_hmi_tx = 0;     

//======================= TIME 5s ======================
// =================== MANY SPEED LEVELS ===================
volatile uint8_t  is_run_seq     = 0;    
volatile uint8_t  spd_idx        = 0;    
volatile uint32_t last_sw_tick   = 0;    


// =================== MAIN ===================
int main(void)
{
    // --- I2C + OLED ---
    I2C_Init();
    if(!I2C_ScanAndPickSSD1306()) while(1); // check OLED
    OLED_Init();

    oled_ui_reset();
    oled_ui_set_throttle_ms(100); // ~10 Hz

    oled_ui_add_field(1, 0, "SPEED SET", 72, 56, OLED_FMT_I32_DEC,  &g_set_rpm_ui);
    oled_ui_add_field(3, 0, "ACTUAL SPEED", 88, 40, OLED_FMT_I32_DEC,  &g_speed_rpm_ui);
    oled_ui_add_field(5, 0, "ERROR%", 56, 80, OLED_FMT_U32_DEC,  &g_error_pct_ui);;
    
    oled_ui_add_field(7, 0, "a", 16, 12, OLED_FMT_U32_DEC, &g_kp1_ui); // a = kp1
    oled_ui_add_field(7, 38, "b", 50, 12, OLED_FMT_U32_DEC, &g_ki1_ui);// b = ki1    
    oled_ui_add_field(7, 66, "c", 76, 12, OLED_FMT_U32_DEC, &g_kp2_ui); // c = kp2
    oled_ui_add_field(7, 94, "d", 106, 12, OLED_FMT_U32_DEC, &g_ki2_ui); // d = ki2

    oled_ui_draw_labels();  

    mcpwm_init();
    timer1_init();
    QEI_init();
    timer2_init();
    timer3_init();
    UART1_Init(115200); // UART1 for HMI
    UART2_Init(115200); // UART2 for PC 
    agorithm_PI();   

   
while(1)
{   
    float rpm_snap;
    
    // ================= UART: has frame -> flag_run / flag_stop =================
    UART1_TASK();
    UART2_TASK();


    if (flag_stop)
    {
        flag_stop   = 0;
        is_run_seq  = 0;        // stop sequence 
        PI_NEW_SETPOINT(0);
        g_datalog_enable = 0;
        
    }

    // ================= RECEIVE SEQUENCE " RUN,{speed_set},|Time|Single/repeat "=================
    if (flag_run)
    {
        flag_run = 0;

        if (speed_number > 0)
        {
            spd_idx     = 0;                    
            is_run_seq  = 1;                  
            PI_NEW_SETPOINT(speed_six[spd_idx]);          
            last_sw_tick = tick;            
        }
        else
        {

            is_run_seq = 0;
            PI_NEW_SETPOINT(0);
            
        }
    }
    if (is_run_seq)
    {
        uint32_t dt = tick - last_sw_tick;   
        if (dt > time_ms)
        {
            last_sw_tick += time_ms;   

            spd_idx++;                         

            if (spd_idx >= speed_number)
            {   
                if(g_repeat_mode)
                {
                    spd_idx=0;
                    PI_NEW_SETPOINT(speed_six[spd_idx]);
                }   
                else
                {
                    is_run_seq = 0;
                    PI_NEW_SETPOINT(0);
                    g_datalog_enable = 0;
                    UART2_SEND_DONE();
                }
                    
            }
            else
            {
                PI_NEW_SETPOINT(speed_six[spd_idx]);
            }
        }
    }

    
    agorithm_PI();
    
    if ((tick - last_hmi_tx) >= 8u)      
    {
        last_hmi_tx = tick;


        rpm_snap = rpm;

        int16_t rpm_i16;
        if (rpm_snap >= 0.0f)
            rpm_i16 = (int16_t)(rpm_snap + 0.5f);
        else
            rpm_i16 = (int16_t)(rpm_snap - 0.5f);

        int16_t set_i16 = speed_cmd;
        
        int16_t rpm_i16_abs = rpm_i16;
        if(rpm_i16_abs<0) rpm_i16_abs = -rpm_i16_abs;
        uint16_t fre =(uint16_t)(rpm_i16_abs*4)/120;
        uint16_t voltage = 3.67*fre;
        if(fre>=54) voltage = 200;

        UART_SEND_RPM(rpm_i16);     
        UART_SEND_SET(set_i16);     
        UART_SEND_HZ(fre);
        UART_SEND_VOLTAGE(voltage);
        UART_SEND_GAUGE(rpm_i16);
   
        UART_SEND_WAVE(rpm_i16, set_i16);
        if(g_datalog_enable)
        {    
            UART2_SEND_WAVE(rpm_i16, set_i16);
        }
    }


    // ================= UPDATE UI =================
    rpm_snap = rpm;

    g_set_rpm_ui = (int32_t)speed_cmd;   

    if (rpm_snap >= 0.0f)
        g_speed_rpm_ui = (int32_t)(rpm_snap + 0.5f);
    else
        g_speed_rpm_ui = (int32_t)(rpm_snap - 0.5f);

    if (speed_set <= 0)
    {
        g_error_pct_ui = 0;
    }
    else
    {
        float rpm_abs = (rpm_snap < 0.0f) ? -rpm_snap : rpm_snap;
        float abs_err = (float)speed_set - rpm_abs;
        if (abs_err < 0.0f) abs_err = -abs_err;

        float pct = (abs_err * 100.0f) / (float)speed_set;
        if (pct < 0.0f)  pct = 0.0f;
        if (pct > 99.0f) pct = 99.0f;

        g_error_pct_ui = (uint32_t)(pct + 0.5f);
    }
    g_kp1_ui = (uint32_t)(kp_far  * 10.0f + 0.5f);
    g_ki1_ui = (uint32_t)(ki_far  * 10.0f + 0.5f);
    g_kp2_ui = (uint32_t)(kp_near * 10.0f + 0.5f);
    g_ki2_ui = (uint32_t)(ki_near * 10.0f + 0.5f);
     oled_ui_refresh(10);
  }
}
    

