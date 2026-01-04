#include <xc.h>
#include <string.h>
#include <stdlib.h>
#include "uart.h"

// =================== GLOBAL VARIABLES FOR PROGRAM ===================
volatile int16_t speed_six[MAX];
volatile uint8_t speed_number = 0;

volatile uint32_t time_ms = 5000u;

volatile uint8_t flag_run  = 0;
volatile uint8_t flag_stop = 0;

volatile uint8_t g_repeat_mode = 0;
volatile uint8_t g_datalog_enable = 0;

// =================== BUFFER & STATE FOR UART ==============
static volatile char    u1_buf[BUF_LENGTH];
static volatile uint8_t u1_idx       = 0;
static volatile uint8_t u1_ff_count  = 0;
static volatile uint8_t u1_frame_ok  = 0;

// UART2: PC, finish '\n'
static volatile char    u2_buf[BUF_LENGTH];
static volatile uint8_t u2_idx      = 0;
static volatile uint8_t u2_frame_ok = 0;

// =================== INITIALIZE UART1 (HMI) ======================
void UART1_Init(uint32_t baud)
{
    U1MODEbits.ALTIO = 1;      // ALTERNATIVE UART 
    TRISCbits.TRISC13 = 0;     // TX
    TRISCbits.TRISC14 = 1;     // RX

    uint32_t brg = (FCY / (16UL * baud)) - 1UL;
    U1BRG = brg;

    U1MODEbits.PDSEL = 0;      // 8N1
    U1MODEbits.STSEL = 0;

    IEC0bits.U1RXIE = 1;       // enable RX interrupt
    IPC2bits.U1RXIP = 5;

    U1MODEbits.UARTEN = 1;
    U1STAbits.UTXEN   = 1;
}

// =================== INITIALIZE UART2 (PC) =======================

void UART2_Init(uint32_t baud)
{
    U2MODE = 0;
    U2STA  = 0;

    TRISFbits.TRISF5 = 0;      // TX
    TRISFbits.TRISF4 = 1;      // RX

    uint32_t brg = (FCY / (16UL * baud)) - 1UL;
    U2BRG = brg;

    U2MODEbits.PDSEL = 0;      // 8N1
    U2MODEbits.STSEL = 0;

    U2STAbits.URXISEL = 0;     

    IFS1bits.U2RXIF = 0;
    IEC1bits.U2RXIE = 1;
    IPC6bits.U2RXIP = 5;

    U2MODEbits.UARTEN = 1;
    U2STAbits.UTXEN   = 1;
}


// =================== SEND TO HMI (UART1) ======================
void UART_BYTE(uint8_t b)
{
    while (U1STAbits.UTXBF);
    U1TXREG = b;
}

void UART_STRING(const char *s)
{
    while (*s)
        UART_BYTE((uint8_t)*s++);
}

void UART_ENDING(void)
{
    UART_BYTE(0xFF);
    UART_BYTE(0xFF);
    UART_BYTE(0xFF);
}

// =================== SEND TO PC (UART2) ============
void UART2_BYTE(uint8_t b)
{
    while (U2STAbits.UTXBF);
    U2TXREG = b;
}

void UART2_STRING(const char *s)
{
    while (*s)
        UART2_BYTE((uint8_t)*s++);
}

// =================== ISR UART1: COMBINE FRAME HMI =================
void __attribute__((__interrupt__, __auto_psv__)) _U1RXInterrupt(void)
{
    IFS0bits.U1RXIF = 0;

    while (U1STAbits.URXDA)
    {
        uint8_t b = U1RXREG;

        if (b == 0xFF)
        {
            if (++u1_ff_count == 3)
            {
                if (u1_idx < BUF_LENGTH) u1_buf[u1_idx] = '\0';
                u1_frame_ok = 1;
                u1_ff_count = 0;
                u1_idx      = 0;
            }
            continue;
        }
        u1_ff_count = 0;

        if (u1_idx < BUF_LENGTH - 1)
            u1_buf[u1_idx++] = (char)b;
        else
            u1_idx = 0;    // overflow -> reset
    }
}
static void parse_runst(char *frame);

// =================== ISR UART2: COMBINE FRAME PC ==================
void __attribute__((__interrupt__, __auto_psv__)) _U2RXInterrupt(void)
{
    IFS1bits.U2RXIF = 0;

    while (U2STAbits.URXDA)
    {
        uint8_t b = U2RXREG;

        if (b == '\n')
        {
            if (u2_idx > 0 && u2_idx < BUF_LENGTH)
            {
                if (u2_buf[u2_idx-1] == '\r') 
                    u2_idx--;                

                u2_buf[u2_idx] = '\0';       

                // === PROCESS FRAME 
                parse_runst((char*)u2_buf);
            }

            u2_idx = 0;  
            continue;
        }

        if (u2_idx < BUF_LENGTH - 1)
        {
            u2_buf[u2_idx++] = (char)b;
        }
        else
        {
            // overflow -> reset
            u2_idx = 0;
        }
    }
}
static float parse_float_simple(const char **p_in)
{
    const char *p = *p_in;
    int sign = 1;

    if (*p == '-') { sign = -1; p++; }
    else if (*p == '+') { p++; }

    long int_part = 0;
    while (*p >= '0' && *p <= '9')
    {
        int_part = int_part * 10 + (*p - '0');
        p++;
    }

    float value = (float)int_part;

    if (*p == '.')
    {
        p++;
        float frac = 0.0f;
        float base = 0.1f;

        while (*p >= '0' && *p <= '9')
        {
            frac += base * (float)(*p - '0');
            base *= 0.1f;
            p++;
        }
        value += frac;
    }

    *p_in = p;  
    return (float)(sign) * value;
}


// =================== PARSE RUN / ST ==================
static void parse_runst(char *frame)
{   
     if (strncmp(frame, "PI,", 3) == 0)
    {
        const char *p = frame + 3;

        // kp_far
        kp_far = parse_float_simple(&p);
        if (*p == ',') p++;

        // ki_far
        ki_far = parse_float_simple(&p);
        if (*p == ',') p++;

        // kp_near
        kp_near = parse_float_simple(&p);
        if (*p == ',') p++;

        // ki_near
        ki_near = parse_float_simple(&p);
   

        return;   
    }
    // ST
    if (strncmp(frame, "ST", 2) == 0)
    {
        flag_stop = 1;
        return;
    }

    // RUN,xxx,yyy,...
    if (strncmp(frame, "RUN", 3) == 0)
    {
        char *p = strchr(frame, ',');
        if (!p) return;
        p++;   

        uint8_t n = 0;

        while (*p && n < MAX)
        {
         
            if (*p == '|') break;

            long val = strtol(p, &p, 10);   
            speed_six[n++] = (int16_t)val;

            if (*p == ',')
            {
                p++;      
                continue;
            }
            else
            {
                break;   
            }
        }
           
        if (*p == '|')
        {
            p++; 
            long t = strtol(p, &p, 10);   

            if (t <= 0)      t = 1000;    
            if (t > 60000L)  t = 60000L;  

            time_ms = (uint32_t)t;
            
            if(*p == '|')
            {
                p++;
                char m = *p;
                
                if(m == 'R' || m == 'r') g_repeat_mode = 1;
                else g_repeat_mode = 0;
            }    
            else g_repeat_mode = 0;
        }
        else g_repeat_mode = 0;
        if (n > 0)
        {
            speed_number = n;
            flag_run     = 1;
            g_datalog_enable = 1;
        }
    }
}

// =================== TASK FOR UART ========================
void UART1_TASK(void)
{
    if (!u1_frame_ok) return;
    u1_frame_ok = 0;
    parse_runst((char*)u1_buf);
}

void UART2_TASK(void)
{
}

static void u16_to_str(uint16_t v, char *out)
{
    char  tmp[6];
    int8_t i = 0;

    if (v == 0)
    {
        out[0] = '0';
        out[1] = '\0';
        return;
    }

    while (v > 0 && i < 5)
    {
        tmp[i++] = (char)('0' + (v % 10));
        v /= 10;
    }

    int8_t j = 0;
    while (i > 0)
    {
        out[j++] = tmp[--i];
    }
    out[j] = '\0';
}

static void i16_to_str(int16_t v, char *out)
{
    char tmp[7];
    int  i = 0;
    int  sign = 0;

    if (v == 0)
    {
        out[0] = '0';
        out[1] = '\0';
        return;
    }

    if (v < 0)
    {
        sign = 1;
        v = -v;
    }

    while (v > 0 && i < 5)
    {
        tmp[i++] = (char)('0' + (v % 10));
        v /= 10;
    }

    int j = 0;
    if (sign)
        out[j++] = '-';

    while (i > 0)
    {
        out[j++] = tmp[--i];
    }
    out[j] = '\0';
}


void UART_SEND_RPM(int16_t rpm)
{
    char buf[8];
    i16_to_str(rpm, buf);

    UART_STRING("n1.val=");
    UART_STRING(buf);
    UART_ENDING();
}
void UART_SEND_SET(int16_t set_rpm)
{
    char buf[8];
    i16_to_str(set_rpm, buf);

    UART_STRING("n2.val=");
    UART_STRING(buf);
    UART_ENDING();
}
void UART_SEND_HZ(uint16_t fre)
{
    char buf[8];
    u16_to_str(fre,buf);
    
    UART_STRING("fre.val=");
    UART_STRING(buf);
    UART_ENDING();
}
void UART_SEND_VOLTAGE(uint16_t voltage)
{
    char buf[8];
    u16_to_str(voltage,buf);
    UART_STRING("volt.val=");
    UART_STRING(buf);
    UART_ENDING();
}
void UART_SEND_GAUGE(int16_t rpm)
{   uint16_t rpm_abs = (rpm>=0) ? (uint16_t)rpm : (uint16_t)(-rpm) ;
    uint16_t angle = ((rpm_abs/6) + 300) % 360;
    char buf[8];
    u16_to_str(angle,buf);
    UART_STRING("gaugespeed.val=");
    UART_STRING(buf);
    UART_ENDING();
}
static uint8_t scale_u8_from_rpm(int16_t rpm)
{

    if (rpm > 1800)   rpm = 1800;
    if (rpm < -1800)  rpm = -1800;

  
    long shifted = (long)rpm + 1800;   
    uint32_t tmp = (uint32_t)shifted * 255u;
    tmp /= 3600u;

    return (uint8_t)tmp;   
}    

void UART_SEND_WAVE(int16_t rpm, int16_t set_rpm)
{
    char buf[8];

    // Channel 0: actual rpm
    uint8_t y_rpm = scale_u8_from_rpm(rpm);
    u16_to_str((uint16_t)y_rpm, buf);

    UART_STRING("add 1,0,");
    UART_STRING(buf);
    UART_ENDING();

    // Channel 1: set rpm
    uint8_t y_set = scale_u8_from_rpm(set_rpm);
    u16_to_str((uint16_t)y_set, buf);

    UART_STRING("add 1,1,");
    UART_STRING(buf);
    UART_ENDING();
}
void UART2_SEND_WAVE(int16_t rpm, int16_t set_rpm)
{
    char buf[8];

    UART2_STRING("WF,");

    // actual
    i16_to_str(rpm, buf);
    UART2_STRING(buf);
    UART2_STRING(",");

    // set
    i16_to_str(set_rpm, buf);
    UART2_STRING(buf);

    UART2_STRING("\r\n");   
}
void UART2_SEND_DONE(void)
{
    UART2_STRING("DONE\r\n");
}
