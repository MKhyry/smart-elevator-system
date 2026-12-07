/*==========================================================================
 *  SMART ELEVATOR - 5 FLOORS
 *  PIC16F877A, 8 MHz HS crystal  |  MPLAB XC8 v2.x
 *
 *  Inputs : RA0 load potentiometer (AN0)   RA1-RA5 floor switches 1-5 (active LOW)
 *           RB0-RB3 keypad rows            RB4-RB7 keypad columns
 *  Outputs: RC0/RC1 motor direction        RC2 motor PWM (CCP1)
 *           RC7..RC3 floor LEDs 1..5       RE0 buzzer       RE1 driver standby
 *           RD0 LCD RS, RD1 LCD E, RD4-RD7 LCD D4-D7 (RW to GND)
 *  Keys   : 1-5 = floor request, A = emergency, all other keys unused
 *=========================================================================*/

#include <xc.h>

#define _XTAL_FREQ 8000000UL

#pragma config FOSC = HS                    /* 8 MHz crystal */
#pragma config WDTE = OFF                   /* watchdog off */
#pragma config PWRTE = ON                   /* power-up timer on */
#pragma config BOREN = ON                   /* brown-out reset on */
#pragma config LVP = OFF                    /* RB3 is a normal I/O pin */
#pragma config CPD = OFF
#pragma config WRT = OFF
#pragma config CP = OFF

#define DELAY_US(n)  __delay_us(n)
#define DELAY_MS(n)  __delay_ms(n)

/*==========================================================================
 *  USER-TUNABLE SETTINGS (edit this block for calibration)
 *=========================================================================*/

/* Motor PWM: frequency = 8 MHz / (4 * prescale * (PWM_PR2 + 1)); duty is in permille (0-1000).
 * PWM_T2CKPS_BITS (with PWM_PR2 = 99): 0x00 = 20 kHz, 0x01 = 5 kHz, 0x02 = 1.25 kHz */
#define PWM_T2CKPS_BITS        0x01         /* 5 kHz */
#define PWM_PR2                99
#define PWM_UP_PERMILLE        1000         /* duty while moving UP (permille) */
#define PWM_DOWN_PERMILLE      500          /* duty while moving DOWN (permille) */
#define PWM_RAMP_STEP          10           /* ramp step per tick (permille) */
#define PWM_RAMP_INTERVAL_MS   10           /* ramp tick interval (ms) */

/* 1 = swap UP/DOWN in software (swapping the motor wires does the same) */
#define MOTOR_REVERSE_POLARITY 0

/* 1 = short brake when stopped, 0 = coast */
#define STOP_MODE_BRAKE        1

/* Wait after a stop before the driver restarts (also used for reversal) */
#define DIR_CHANGE_DEAD_MS     250

/* Floor switches */
#define SW_SAMPLE_MS           5            /* sampling interval */
#define SW_DEBOUNCE_SAMPLES    4            /* identical samples needed */

/* Motion and safety timing */
#define STOP_SETTLE_MS         500          /* switch must still be active after a stop */
#define STOP_DWELL_MS          1500         /* pause at a floor */
#define TRAVEL_TIMEOUT_MS      20000        /* safety only: no switch change while running -> fault */
#define ARRIVAL_OVERRUN_MS     50           /* extra run after a floor switch is detected */
#define AUTO_HOME              1            /* 1 = creep down to find a floor at power-up */
#define INIT_MS                3000         /* start-up screen / lamp test */

/* Keypad */
#define KEY_SCAN_MS            10
#define KEY_DEBOUNCE_SCANS     3            /* identical scans needed */
#define KEYPAD_LAYOUT          1            /* 0 = A B C D / E F G H / 1 2 3 4 / 5 X, 1 = 1 2 3 A / 4 5 6 B / 7 8 9 C / * 0 # D */

/* Simulated load (potentiometer, not a real weight sensor) */
#define LOAD_FULL_SCALE_KG     1000         /* ADC 1023 = 1000 "kg" (demo scale) */
#define MAX_LOAD_KG            500          /* overload threshold */
#define LOAD_HYST_KG           20           /* must fall to MAX - HYST to clear */
#define ADC_INTERVAL_MS        50

/* Display, buzzer, timer */
#define LCD_REFRESH_MS         2000         /* LCD full re-init and rewrite period */
#define SCREEN_MS              100          /* screen compose interval */
#define LCD_CHARS_PER_PASS     4            /* max LCD characters written per loop */
#define BEEP_MS                500          /* fault beep on/off time */
#define TMR0_RELOAD            131          /* Timer0 reload for ~1 ms tick */

/*==========================================================================
 *  TYPES, CONSTANTS AND GLOBAL DATA
 *=========================================================================*/

typedef unsigned char  u8;
typedef unsigned int   u16;
typedef unsigned long  u32;

#define FLOORS          5

/* Directions (also used as motor commands) */
#define DIR_NONE        0
#define DIR_UP          1
#define DIR_DOWN        2
#define MOT_STOP        DIR_NONE
#define MOT_UP          DIR_UP
#define MOT_DOWN        DIR_DOWN

/* States */
#define ST_INIT         0                   /* splash + lamp test */
#define ST_WAIT_FLOOR   1                   /* waiting for the cabin to be at a floor (AUTO_HOME = 0) */
#define ST_HOMING       2                   /* creeping down to find a floor */
#define ST_IDLE         3                   /* stopped, nothing pending */
#define ST_DWELL        4                   /* stopped, dwell timer running */
#define ST_TRAVEL       5                   /* serving requests */
#define ST_EMG_RETURN   6                   /* emergency: returning to Floor 1 */
#define ST_EMG_STOPPED  7                   /* emergency: disabled until reset */
#define ST_FAULT        8                   /* latched fault until reset */

/* Cabin position relative to curFloor */
#define SIDE_AT         0                   /* switch of curFloor is active */
#define SIDE_ABOVE      1                   /* between curFloor and curFloor+1 */
#define SIDE_BELOW      2                   /* between curFloor-1 and curFloor */
#define SIDE_NONE       3                   /* unknown */

/* Fault codes */
#define FLT_NONE        0
#define FLT_MULTI       1                   /* several switches active */
#define FLT_LOST        2                   /* switch lost / moved without command */
#define FLT_SEQUENCE    3                   /* impossible floor sequence */
#define FLT_TIMEOUT     4                   /* motor ran too long without a switch change */
#define FLT_LIMIT       5                   /* left Floor 1 downward / Floor 5 upward */

/* Motor driver phases */
#define MP_BRAKE        0
#define MP_RUN          1

/* Software timers (1 ms, count down to 0) */
#define TM_SWSAMPLE     0
#define TM_KEYSCAN      1
#define TM_ADC          2
#define TM_MOTOR        3
#define TM_RAMP         4
#define TM_DWELL        5
#define TM_SETTLE       6
#define TM_TRAVEL       7
#define TM_BUZZ         8
#define TM_SCREEN       9
#define TM_INIT         10
#define TM_LCDREF       11
#define TM_APPROACH     12
#define NUM_TIMERS      13

/* Port bits */
#define IN1_BIT         0x01                /* PORTC.0  driver IN1 */
#define IN2_BIT         0x02                /* PORTC.1  driver IN2 */
/* PORTC.2 = CCP1 PWM output (never set in the shadow) */
#define LED_MASK        0xF8                /* PORTC.3-7  floor LEDs (F1 = RC7 ... F5 = RC3) */
#define BUZZ_BIT        0x01                /* PORTE.0  buzzer */
#define STBY_BIT        0x02                /* PORTE.1  driver STBY */

#if MOTOR_REVERSE_POLARITY == 0
#define UP_BITS         IN1_BIT
#define DOWN_BITS       IN2_BIT
#else
#define UP_BITS         IN2_BIT
#define DOWN_BITS       IN1_BIT
#endif

/* The PIC16F877A has no LATx registers: ports are written from shadow copies so a
 * read-modify-write can never capture the PWM level of RC2. */
u8  portc_shadow;
u8  porte_shadow;

volatile u8 isrTicks;
u8  lastTicks;
u8 arrivalPending;
u16 tmr[NUM_TIMERS];

u8  state;
u8  faultCode;
u8  emergency;                              /* latched until reset */
u8  emergencyKey;
u8  overload;
u8  ovlCnt;
u8  curFloor;                               /* 0 = unknown, else 1..5 */
u8  side;
u8  runDir;                                 /* last motor run direction */
u8  travelDir;                              /* SCAN direction */
u8  reqMask;                                /* bit0 = Floor 1 ... bit4 = Floor 5 */
u16 loadKg;

u8  swStable, swCand, swCnt, swValid, swChanged;

u8  keyLast, keyStable, keyArmed;

u8  motPhase, motDir;
u16 motDuty;

u8  buzzPhase;

/* Why the PIC last restarted: 0 = power-on, 1 = brown-out, 2 = MCLR/other */
u8  resetCause;

/* LCD frame buffers (4 x 20) */
char lcdNew[80];
char lcdOld[80];
u8   lcdScan;
u8   scrPos;

#if KEYPAD_LAYOUT == 0
const char keymap[16] = { 'A','B','C','D',  'E','F','G','H',  '1','2','3','4',  '5','X', 0 , 0  };
#else
const char keymap[16] = { '1','2','3','A',  '4','5','6','B',  '7','8','9','C',  '*','0','#','D' };
#endif

/*==========================================================================
 *  PROTOTYPES
 *=========================================================================*/
void LCD_Init_HW(void);
void LCD_PutChar(u8 row, u8 col, char c);
void LCD_Resync(void);

void HW_Init(void);
void App_Init(void);
void Loop_Once(void);
void Timers_Update(void);
void Pwm_Apply(u16 permille);
void Motor_HwStop(void);
void Motor_HwStart(u8 dir);
void Motor_Service(u8 cmd);
u8   Motor_IsRunning(void);
void Switch_Service(void);
u8   Bit_Count(u8 v);
u8   Bit_Floor(u8 v);
u8   Floor_Bit(u8 f);
void Fault(u8 code);
void Position_Update(void);
void Keypad_Service(void);
void Key_Event(u8 k);
void Request_Add(u8 floor);
u16  ADC_Read10(void);
void Load_Service(void);
u8   Sched_Pick(void);
u8   Next_Stop(void);
void Stop_At_Floor(void);
void Check_Stopped(void);
void Serve_Here(void);
void Elevator_Update(void);
void Outputs_Update(void);
void Scr_At(u8 row, u8 col);
void Scr_Chr(char c);
void Scr_Str(const char *s);
void Scr_Num(u16 v);
void Scr_Queue(void);
void Scr_LoadLine(void);
void Scr_FloorDir(void);
void Scr_FaultText(void);
void Scr_Compose(void);
void LCD_Service(void);

/*==========================================================================
 *  LCD DRIVER (HD44780 20x4, 4-bit mode, RW tied to GND)
 *  RS = RD0, E = RD1, D4..D7 = RD4..RD7; PORTD is written from a shadow register
 *=========================================================================*/
#define LCD_RS_BIT   0x01
#define LCD_E_BIT    0x02

u8 portd_shadow;
u8 lcdAddrNext;                             /* next DDRAM address (0xFF = unknown) */
const u8 lcdRowBase[4] = { 0x00, 0x40, 0x14, 0x54 };

static void LCD_Send4(u8 nib)
{
    portd_shadow = (u8)((portd_shadow & 0x0F) | (nib & 0xF0));
    PORTD = portd_shadow;
    DELAY_US(5);
    PORTD = (u8)(portd_shadow | LCD_E_BIT);
    DELAY_US(5);
    PORTD = portd_shadow;
    DELAY_US(100);
}

static void LCD_Write(u8 value, u8 rs)
{
    if (rs)
        portd_shadow = (u8)(portd_shadow | LCD_RS_BIT);
    else
        portd_shadow = (u8)(portd_shadow & (u8)(~LCD_RS_BIT));
    LCD_Send4(value);
    LCD_Send4((u8)(value << 4));
}

/* Initialise-by-instruction sequence: works from any LCD state, so it also recovers from glitches */
void LCD_Resync(void)
{
    portd_shadow = 0;
    PORTD = 0;
    LCD_Send4(0x30);  DELAY_MS(5);
    LCD_Send4(0x30);  DELAY_MS(1);
    LCD_Send4(0x30);  DELAY_MS(1);
    LCD_Send4(0x20);  DELAY_MS(1);
    LCD_Write(0x28, 0);  DELAY_MS(1);
    LCD_Write(0x0C, 0);  DELAY_MS(1);
    LCD_Write(0x06, 0);  DELAY_MS(1);
    lcdAddrNext = 0xFF;
}

void LCD_Init_HW(void)
{
    DELAY_MS(200);
    LCD_Resync();
    LCD_Write(0x01, 0);  DELAY_MS(5);
    lcdAddrNext = 0x00;
}

void LCD_PutChar(u8 row, u8 col, char c)
{
    u8 addr;

    addr = (u8)(lcdRowBase[row] + col);
    if (addr != lcdAddrNext)
        LCD_Write((u8)(0x80 | addr), 0);
    LCD_Write((u8)c, 1);
    if (col >= 19)
        lcdAddrNext = 0xFF;                 /* end of row: address unknown */
    else
        lcdAddrNext = (u8)(addr + 1);
}

/*==========================================================================
 *  HARDWARE INITIALISATION
 *=========================================================================*/
void HW_Init(void)
{
    /* remember why the chip restarted (PCON) */
    if ((PCON & 0x02) == 0)
        resetCause = 0;
    else if ((PCON & 0x01) == 0)
        resetCause = 1;                     /* brown-out: the 5 V rail dipped */
    else
        resetCause = 2;
    PCON = 0x03;

    ADCON1 = 0x8E;                          /* AN0 analog, all other pins digital */

    TRISA = 0x3F;                           /* RA0-RA5 inputs */
    TRISB = 0xF0;                           /* RB0-RB3 rows out, RB4-RB7 columns in */
    TRISC = 0x00;
    TRISD = 0x00;
    TRISE = 0x00;

    OPTION_REG = 0x03;                      /* PORTB weak pull-ups on, Timer0 internal clock, prescaler 1:16 */

    portc_shadow = 0;
    porte_shadow = 0;
    PORTC = 0;                              /* safe initial outputs */
    PORTD = 0;
    PORTE = 0;
    PORTB = 0x0F;

    ADCON0 = 0x81;                          /* ADC on, Fosc/32, channel AN0 */

    PR2    = PWM_PR2;
    T2CON  = (u8)(0x04 | PWM_T2CKPS_BITS);
    CCP1CON = 0x00;                         /* CCP1 off until the motor starts */
    CCPR1L  = 0x00;

    TMR0 = TMR0_RELOAD;
    INTCON = 0xA0;                          /* GIE + TMR0IE */
}

/*==========================================================================
 *  SOFTWARE TIMERS
 *  All countdown timers advance by the ticks counted in the Timer0 ISR
 *=========================================================================*/
void Timers_Update(void)
{
    u8 now, n, i;

    now = isrTicks;
    n = (u8)(now - lastTicks);
    if (n == 0)
        return;
    lastTicks = now;

    for (i = 0; i < NUM_TIMERS; i++)
    {
        if (tmr[i] > (u16)n)
            tmr[i] = (u16)(tmr[i] - (u16)n);
        else
            tmr[i] = 0;
    }
}

/*==========================================================================
 *  PWM AND MOTOR DRIVER  (IN1 = RC0, IN2 = RC1, PWM = RC2/CCP1, STBY = RE1)
 *  STBY = H: IN1 = H, IN2 = H -> short brake (PWM state irrelevant)
 *            IN1 = H, IN2 = L, PWM = H -> one direction; IN1 = L, IN2 = H, PWM = H -> other
 *            PWM = L -> short brake;   STBY = L -> outputs off (coast)
 *=========================================================================*/

/* permille (0..1000) -> 10-bit CCP1 duty; also enables the PWM module */
void Pwm_Apply(u16 permille)
{
    u16 d10;

    if (permille > 1000)
        permille = 1000;

    /* 16-bit math keeps the call stack shallow */
    d10 = (u16)(((permille / 2) * (u16)(PWM_PR2 + 1)) / 125);

    CCPR1L  = (u8)(d10 >> 2);
    CCP1CON = (u8)(0x0C | (u8)((d10 & 0x03) << 4));
}

/* Stop: PWM off first, then set the stop state */
void Motor_HwStop(void)
{
    CCP1CON = 0x00;
    CCPR1L  = 0x00;

#if STOP_MODE_BRAKE
    portc_shadow = (u8)((portc_shadow & 0xF8) | IN1_BIT | IN2_BIT);
    porte_shadow = (u8)(porte_shadow | STBY_BIT);
#else
    portc_shadow = (u8)(portc_shadow & 0xF8);
    porte_shadow = (u8)(porte_shadow & (u8)(~STBY_BIT));
#endif
    PORTC = portc_shadow;
    PORTE = porte_shadow;
    motDuty = 0;
}

/* Start: driver off -> set direction -> driver on -> PWM from 0 % */
void Motor_HwStart(u8 dir)
{
    u8 bits;

    CCP1CON = 0x00;
    CCPR1L  = 0x00;
    porte_shadow = (u8)(porte_shadow & (u8)(~STBY_BIT));
    PORTE = porte_shadow;

    if (dir == MOT_UP)
        bits = UP_BITS;
    else
        bits = DOWN_BITS;
    portc_shadow = (u8)((portc_shadow & 0xF8) | bits);
    PORTC = portc_shadow;

    porte_shadow = (u8)(porte_shadow | STBY_BIT);
    PORTE = porte_shadow;

    motDuty = 0;
    Pwm_Apply(0);

    motDir = dir;
    runDir = dir;
    motPhase = MP_RUN;
    tmr[TM_RAMP] = 0;
}

/* Non-blocking: call every loop with the desired command */
void Motor_Service(u8 cmd)
{
    u16 target;

    if (cmd == MOT_STOP)
    {
        if (motPhase == MP_RUN)
        {
            Motor_HwStop();
            motPhase = MP_BRAKE;
            tmr[TM_MOTOR] = DIR_CHANGE_DEAD_MS;
        }
        return;
    }

    if (motPhase == MP_RUN)
    {
        if (motDir != cmd)                  /* reversal: stop, wait, restart */
        {
            Motor_HwStop();
            motPhase = MP_BRAKE;
            tmr[TM_MOTOR] = DIR_CHANGE_DEAD_MS;
            return;
        }

        if (tmr[TM_RAMP] == 0)              /* soft-start ramp */
        {
            tmr[TM_RAMP] = PWM_RAMP_INTERVAL_MS;
            if (cmd == MOT_UP)
                target = PWM_UP_PERMILLE;
            else
                target = PWM_DOWN_PERMILLE;

            if (motDuty < target)
            {
                motDuty = (u16)(motDuty + PWM_RAMP_STEP);
                if (motDuty > target)
                    motDuty = target;
            }
            else if (motDuty > target)
            {
                motDuty = target;
            }
            Pwm_Apply(motDuty);
        }
    }
    else                                    /* braked: wait for the dead time */
    {
        if (tmr[TM_MOTOR] == 0)
            Motor_HwStart(cmd);
    }
}

u8 Motor_IsRunning(void)
{
    return (u8)(motPhase == MP_RUN);
}

/*==========================================================================
 *  FLOOR SWITCHES (RA1..RA5, active LOW) - debounced as one 5-bit pattern
 *  bit0 = Floor 1 ... bit4 = Floor 5, 1 = switch closed
 *=========================================================================*/
void Switch_Service(void)
{
    u8 raw, s;

    if (tmr[TM_SWSAMPLE] != 0)
        return;
    tmr[TM_SWSAMPLE] = SW_SAMPLE_MS;

    raw = PORTA;
    raw = (u8)(~raw);
    s = (u8)((raw >> 1) & 0x1F);

    if (s == swCand)
    {
        if (swCnt < SW_DEBOUNCE_SAMPLES)
            swCnt++;
    }
    else
    {
        swCand = s;
        swCnt = 1;
    }

    if (swCnt >= SW_DEBOUNCE_SAMPLES)
    {
        if (swValid == 0 || swStable != swCand)
        {
            swStable = swCand;
            swValid = 1;
            swChanged = 1;
        }
    }
}

u8 Bit_Count(u8 v)
{
    u8 n;
    n = 0;
    while (v != 0)
    {
        n = (u8)(n + (v & 1));
        v = (u8)(v >> 1);
    }
    return n;
}

u8 Bit_Floor(u8 v)
{
    u8 f;
    for (f = 1; f <= FLOORS; f++)
    {
        if (v & (u8)(1 << (f - 1)))
            return f;
    }
    return 0;
}

u8 Floor_Bit(u8 f)
{
    if (f < 1 || f > FLOORS)
        return 0;
    return (u8)(1 << (f - 1));
}

void Fault(u8 code)
{
    if (state == ST_FAULT)
        return;
    faultCode = code;
    state = ST_FAULT;                       /* Elevator_Update stops the motor */
}

/*==========================================================================
 *  POSITION TRACKING (runs whenever the debounced switch pattern changes)
 *=========================================================================*/
void Position_Update(void)
{
    u8 f, ok;

    if (!swChanged)
        return;
    swChanged = 0;
    tmr[TM_TRAVEL] = TRAVEL_TIMEOUT_MS;

    /* Two adjacent switches may overlap while the cabin is moving */
    if (Bit_Count(swStable) > 1)
    {
        if (Bit_Count(swStable) == 2 &&
            Motor_IsRunning() &&
            (swStable & (swStable >> 1)) != 0)
        {
            return;
        }

        Fault(FLT_MULTI);
        return;
    }

    if (swStable != 0)
    {
        f = Bit_Floor(swStable);
        if (curFloor != 0 && f != curFloor)
        {
            ok = 0;
            if (f == (u8)(curFloor + 1) && runDir == DIR_UP && side != SIDE_BELOW)
                ok = 1;
            if (curFloor > 1 && f == (u8)(curFloor - 1) && runDir == DIR_DOWN && side != SIDE_ABOVE)
                ok = 1;
            if (!ok)
            {
                Fault(FLT_SEQUENCE);
                return;
            }
        }
        curFloor = f;
        side = SIDE_AT;
    }
    else
    {
        if (side == SIDE_AT && curFloor != 0)  /* just left a floor zone */
        {
            if (runDir == DIR_DOWN)
            {
                if (curFloor == 1)
                {
                    Fault(FLT_LIMIT);
                    return;
                }
                side = SIDE_BELOW;
            }
            else if (runDir == DIR_UP)
            {
                if (curFloor == FLOORS)
                {
                    Fault(FLT_LIMIT);
                    return;
                }
                side = SIDE_ABOVE;
            }
            else
            {
                Fault(FLT_LOST);            /* moved without a command */
                return;
            }
        }
    }
}

/*==========================================================================
 *  KEYPAD
 *  Rows RB0..RB3 driven low in turn, columns RB4..RB7 read; one event per press
 *=========================================================================*/
void Key_Event(u8 k)
{
    if (state == ST_INIT)
        return;

    if (k == 'A')
    {
        emergencyKey = 1;
        return;
    }
    if (k >= '1' && k <= '5')
        Request_Add((u8)(k - '0'));
}

void Keypad_Service(void)
{
    u8 row, col, cols, cnt, k, code;

    if (tmr[TM_KEYSCAN] != 0)
        return;
    tmr[TM_KEYSCAN] = KEY_SCAN_MS;

    cnt = 0;
    k = 0;
    for (row = 0; row < 4; row++)
    {
        PORTB = (u8)(0x0F & (u8)(~(1 << row)));
        DELAY_US(30);
        cols = (u8)((PORTB >> 4) & 0x0F);
        for (col = 0; col < 4; col++)
        {
            if ((cols & (u8)(1 << col)) == 0)
            {
                cnt++;
                k = (u8)keymap[(u8)(row * 4 + col)];
            }
        }
    }
    PORTB = 0x0F;

    /* code: 0 = no key, 1 = ignore (several keys or unmapped key), else the key */
    if (cnt == 0)
        code = 0;
    else if (cnt == 1 && k != 0)
        code = k;
    else
        code = 1;

    if (code == keyLast)
    {
        if (keyStable < 255)
            keyStable++;
    }
    else
    {
        keyLast = code;
        keyStable = 1;
    }

    if (keyStable == KEY_DEBOUNCE_SCANS)
    {
        if (code == 0)
            keyArmed = 1;
        else if (code != 1 && keyArmed)
        {
            keyArmed = 0;
            Key_Event(code);
        }
    }
}

/*==========================================================================
 *  REQUEST QUEUE
 *  One bit per floor, so duplicate requests are impossible
 *=========================================================================*/
void Request_Add(u8 floor)
{
    if (floor < 1 || floor > FLOORS)
        return;

    /* refused during emergency, fault and start-up */
    if (emergency || state == ST_FAULT || state == ST_INIT ||
        state == ST_EMG_RETURN || state == ST_EMG_STOPPED)
        return;

    /* already stopped at that floor with its switch active: nothing to do */
    if ((state == ST_IDLE || state == ST_DWELL) && side == SIDE_AT && curFloor == floor)
        return;

    reqMask = (u8)(reqMask | Floor_Bit(floor));
}

/*==========================================================================
 *  SIMULATED LOAD (potentiometer on AN0)
 *=========================================================================*/
u16 ADC_Read10(void)
{
    u8 guard;

    ADCON0 = 0x81;
    DELAY_US(20);
    ADCON0 = 0x85;
    guard = 200;
    while ((ADCON0 & 0x04) && guard != 0)
        guard--;
    return (u16)(((u16)ADRESH << 8) | (u16)ADRESL);
}

void Load_Service(void)
{
    u8  i;
    u16 sum, adc;

    if (tmr[TM_ADC] != 0)
        return;
    tmr[TM_ADC] = ADC_INTERVAL_MS;

    sum = 0;
    for (i = 0; i < 4; i++)
        sum = (u16)(sum + ADC_Read10());
    adc = (u16)(sum >> 2);

    loadKg = (u16)(((u32)adc * (u32)LOAD_FULL_SCALE_KG) / 1023UL);

    if (!overload)
    {
        if (loadKg > MAX_LOAD_KG)
        {
            ovlCnt++;
            if (ovlCnt >= 2)
            {
                overload = 1;
                ovlCnt = 0;
            }
        }
        else
            ovlCnt = 0;
    }
    else
    {
        if (loadKg <= (u16)(MAX_LOAD_KG - LOAD_HYST_KG))
        {
            ovlCnt++;
            if (ovlCnt >= 2)
            {
                overload = 0;
                ovlCnt = 0;
            }
        }
        else
            ovlCnt = 0;
    }
}

/*==========================================================================
 *  SCHEDULER (direction-aware SCAN)
 *  Position in half-floor units: pos2 = 2*curFloor (+1 above, -1 below)
 *  A floor f is ahead/above if 2f > pos2, behind/below if 2f < pos2
 *=========================================================================*/
u8 Sched_Pick(void)
{
    u8 pos2, f, p, above, below, d, dUp, dDn;

    if (curFloor == 0)
        return DIR_NONE;

    pos2 = (u8)(2 * curFloor);
    if (side == SIDE_ABOVE)
        pos2 = (u8)(pos2 + 1);
    else if (side == SIDE_BELOW)
        pos2 = (u8)(pos2 - 1);

    above = 0;
    below = 0;
    dUp = 255;
    dDn = 255;

    for (f = 1; f <= FLOORS; f++)
    {
        if (reqMask & Floor_Bit(f))
        {
            p = (u8)(2 * f);
            if (p > pos2)
            {
                above = 1;
                d = (u8)(p - pos2);
                if (d < dUp)
                    dUp = d;
            }
            else if (p < pos2)
            {
                below = 1;
                d = (u8)(pos2 - p);
                if (d < dDn)
                    dDn = d;
            }
        }
    }

    if (!above && !below)
        return DIR_NONE;

    if (travelDir == DIR_UP)
    {
        if (above)
            return DIR_UP;
        return DIR_DOWN;
    }
    if (travelDir == DIR_DOWN)
    {
        if (below)
            return DIR_DOWN;
        return DIR_UP;
    }

    /* idle: nearest request first, tie -> UP */
    if (above && (!below || dUp <= dDn))
        return DIR_UP;
    return DIR_DOWN;
}

/* first pending floor in the current travel direction (0 = none) */
u8 Next_Stop(void)
{
    u8 pos2, f;

    if (curFloor == 0)
        return 0;
    pos2 = (u8)(2 * curFloor);
    if (side == SIDE_ABOVE)
        pos2 = (u8)(pos2 + 1);
    else if (side == SIDE_BELOW)
        pos2 = (u8)(pos2 - 1);

    if (travelDir == DIR_DOWN)
    {
        for (f = FLOORS; f >= 1; f--)
        {
            if ((reqMask & Floor_Bit(f)) && (u8)(2 * f) < pos2)
                return f;
        }
    }
    else
    {
        for (f = 1; f <= FLOORS; f++)
        {
            if ((reqMask & Floor_Bit(f)) && (u8)(2 * f) > pos2)
                return f;
        }
    }
    return 0;
}

/*==========================================================================
 *  ELEVATOR STATE MACHINE
 *=========================================================================*/
void Stop_At_Floor(void)
{
    arrivalPending = 0;

    Motor_Service(MOT_STOP);

    tmr[TM_SETTLE] = STOP_SETTLE_MS;
    tmr[TM_DWELL]  = STOP_DWELL_MS;
}

void Check_Stopped(void)
{
    /* while stopped at a floor its switch must stay active */
    if (side != SIDE_AT && tmr[TM_SETTLE] == 0)
        Fault(FLT_LOST);
}

void Serve_Here(void)
{
    if (side == SIDE_AT && curFloor != 0)
        reqMask = (u8)(reqMask & (u8)(~Floor_Bit(curFloor)));
}

void Elevator_Update(void)
{
    u8 cmd, dir;

    cmd = MOT_STOP;

    /* emergency key */
    if (emergencyKey)
    {
        emergencyKey = 0;
        emergency = 1;
        reqMask = 0;
        arrivalPending = 0;
        if (state != ST_FAULT && state != ST_EMG_RETURN && state != ST_EMG_STOPPED)
            state = ST_EMG_RETURN;
    }

    /* floor-switch events */
    if (state != ST_FAULT)
        Position_Update();

    if (state == ST_FAULT)
    {
        Motor_Service(MOT_STOP);
        return;
    }

    /* travel watchdog (safety only, never decides arrival) */
    if (Motor_IsRunning())
    {
        if (tmr[TM_TRAVEL] == 0)
        {
            Fault(FLT_TIMEOUT);
            Motor_Service(MOT_STOP);
            return;
        }
    }
    else
        tmr[TM_TRAVEL] = TRAVEL_TIMEOUT_MS;

    switch (state)
    {
        case ST_INIT:
            if (tmr[TM_INIT] == 0 && swValid)
            {
                if (curFloor != 0 && side == SIDE_AT)
                    state = ST_IDLE;
                else if (AUTO_HOME)
                    state = ST_HOMING;
                else
                    state = ST_WAIT_FLOOR;
            }
            break;

        case ST_WAIT_FLOOR:
            if (curFloor != 0 && side == SIDE_AT)
                state = ST_IDLE;
            break;

        case ST_HOMING:
            if (curFloor != 0 && side == SIDE_AT)
            {
                Stop_At_Floor();
                state = ST_DWELL;
            }
            else
                cmd = MOT_DOWN;
            break;

        case ST_IDLE:
        case ST_DWELL:
            Check_Stopped();
            if (state == ST_FAULT)
                break;
            Serve_Here();
            if (state == ST_DWELL && tmr[TM_DWELL] == 0)
                state = ST_IDLE;
            if (state == ST_IDLE)
            {
                dir = Sched_Pick();
                if (dir == DIR_NONE)
                    travelDir = DIR_NONE;
                else
                {
                    travelDir = dir;
                    state = ST_TRAVEL;
                    if (dir == DIR_UP)
                        cmd = MOT_UP;
                    else
                        cmd = MOT_DOWN;
                }
            }
            break;

        case ST_TRAVEL:

            /* Arrival already detected: keep moving until the overrun delay expires */
            if (arrivalPending)
            {
                if (tmr[TM_APPROACH] == 0)
                {
                    arrivalPending = 0;

                    Stop_At_Floor();
                    state = ST_DWELL;
                }
                else
                {
                    if (travelDir == DIR_UP)
                        cmd = MOT_UP;
                    else
                        cmd = MOT_DOWN;
                }
            }

            /* Arrival: exactly one switch closed and it is a requested floor */
            else if (side == SIDE_AT &&
                    Bit_Count(swStable) == 1 &&
                    swStable == Floor_Bit(curFloor) &&
                    (reqMask & Floor_Bit(curFloor)))
            {
                /* Clear the served request */
                reqMask = (u8)(reqMask & (u8)(~Floor_Bit(curFloor)));

                /* Start the overrun timer and keep moving */
                arrivalPending = 1;
                tmr[TM_APPROACH] = ARRIVAL_OVERRUN_MS;

                if (travelDir == DIR_UP)
                    cmd = MOT_UP;
                else
                    cmd = MOT_DOWN;
            }

            else
            {
                dir = Sched_Pick();

                if (dir == DIR_NONE)
                    state = ST_IDLE;
                else
                {
                    travelDir = dir;

                    if (dir == DIR_UP)
                        cmd = MOT_UP;
                    else
                        cmd = MOT_DOWN;
                }
            }

            break;

        case ST_EMG_RETURN:
            if (curFloor == 1 && side == SIDE_AT)
            {
                Stop_At_Floor();
                state = ST_EMG_STOPPED;
            }
            else
                cmd = MOT_DOWN;
            break;

        case ST_EMG_STOPPED:
            Check_Stopped();
            break;

        default:
            break;
    }

    if (state == ST_FAULT)
    {
        Motor_Service(MOT_STOP);
        return;
    }

    /* safety gates */
    if (overload)
        cmd = MOT_STOP;                     /* no movement while overloaded */
    if (cmd == MOT_DOWN && curFloor == 1 && side != SIDE_ABOVE)
        cmd = MOT_STOP;                     /* never below Floor 1 */
    if (cmd == MOT_UP && curFloor == FLOORS && side != SIDE_BELOW)
        cmd = MOT_STOP;                     /* never above Floor 5 */

    Motor_Service(cmd);
}

/*==========================================================================
 *  LEDs AND BUZZER
 *=========================================================================*/
void Outputs_Update(void)
{
    u8 leds, f, buzz;

    if (state == ST_INIT)
        leds = 0x1F;                        /* lamp test during start-up */
    else
        leds = reqMask;

    portc_shadow = (u8)(portc_shadow & 0x03);  /* keep IN1/IN2, force the RC2 bit to 0 */
    for (f = 0; f < FLOORS; f++)
    {
        if (leds & (u8)(1 << f))
            portc_shadow = (u8)(portc_shadow | (u8)(0x80 >> f));  /* F1 = RC7 ... F5 = RC3 */
    }
    PORTC = portc_shadow;

    if (emergency || overload)
    {
        buzz = 1;
        buzzPhase = 0;
    }
    else if (state == ST_FAULT)
    {
        if (tmr[TM_BUZZ] == 0)
        {
            tmr[TM_BUZZ] = BEEP_MS;
            buzzPhase = (u8)(buzzPhase ^ 1);
        }
        buzz = buzzPhase;
    }
    else
    {
        buzz = 0;
        buzzPhase = 0;
    }

    if (buzz)
        porte_shadow = (u8)(porte_shadow | BUZZ_BIT);
    else
        porte_shadow = (u8)(porte_shadow & (u8)(~BUZZ_BIT));
    PORTE = porte_shadow;
}

/*==========================================================================
 *  LCD SCREENS
 *  Composed into a buffer, then written to the LCD a few characters at a time
 *=========================================================================*/
void Scr_At(u8 row, u8 col)
{
    scrPos = (u8)(row * 20 + col);
}

void Scr_Chr(char c)
{
    if (scrPos < 80)
    {
        lcdNew[scrPos] = c;
        scrPos++;
    }
}

void Scr_Str(const char *s)
{
    while (*s)
    {
        Scr_Chr(*s);
        s++;
    }
}

void Scr_Num(u16 v)
{
    char buf[5];
    u8 n;

    if (v == 0)
    {
        Scr_Chr('0');
        return;
    }
    n = 0;
    while (v > 0 && n < 5)
    {
        buf[n] = (char)('0' + (u8)(v % 10));
        n++;
        v = (u16)(v / 10);
    }
    while (n > 0)
    {
        n--;
        Scr_Chr(buf[n]);
    }
}

void Scr_Queue(void)
{
    u8 f, shown;

    Scr_Str("Queue: ");
    shown = 0;
    for (f = 1; f <= FLOORS; f++)
    {
        if (reqMask & Floor_Bit(f))
        {
            if (shown)
                Scr_Chr(' ');
            Scr_Chr((char)('0' + f));
            shown++;
        }
    }
    if (shown == 0)
        Scr_Str("NONE");
}

void Scr_LoadLine(void)
{
    Scr_Str("SimLoad: ");
    Scr_Num(loadKg);
    Scr_Chr('/');
    Scr_Num(MAX_LOAD_KG);
    Scr_Str(" kg");
}

void Scr_FloorDir(void)
{
    u8 base, d;

    base = scrPos;
    Scr_Str("Floor: ");
    if (curFloor == 0)
        Scr_Str("--");
    else if (side == SIDE_AT)
        Scr_Chr((char)('0' + curFloor));
    else if (side == SIDE_ABOVE)
    {
        Scr_Chr((char)('0' + curFloor));
        Scr_Chr('-');
        Scr_Chr((char)('0' + curFloor + 1));
    }
    else
    {
        Scr_Chr((char)('0' + curFloor - 1));
        Scr_Chr('-');
        Scr_Chr((char)('0' + curFloor));
    }

    scrPos = (u8)(base + 11);
    Scr_Str("Dir: ");
    if (Motor_IsRunning())
        d = motDir;
    else
        d = DIR_NONE;

    if (d == DIR_UP)
        Scr_Str("UP");
    else if (d == DIR_DOWN)
        Scr_Str("DOWN");
    else if (state == ST_TRAVEL || state == ST_HOMING || state == ST_EMG_RETURN)
        Scr_Str("HOLD");
    else
        Scr_Str("IDLE");
}

void Scr_FaultText(void)
{
    switch (faultCode)
    {
        case FLT_MULTI:    Scr_Str("Multi switch active"); break;
        case FLT_LOST:     Scr_Str("Floor switch lost");   break;
        case FLT_SEQUENCE: Scr_Str("Floor sequence err");  break;
        case FLT_TIMEOUT:  Scr_Str("Travel timeout");      break;
        case FLT_LIMIT:    Scr_Str("End of travel!");      break;
        default:           Scr_Str("Unknown fault");       break;
    }
}

void Scr_Compose(void)
{
    u8 i, n;

    for (i = 0; i < 80; i++)
        lcdNew[i] = ' ';

    if (state == ST_FAULT)
    {
        Scr_At(0, 0);  Scr_Str("** FLOOR SENSOR **");
        Scr_At(1, 0);  Scr_FaultText();
        Scr_At(2, 0);  Scr_Str("Motor stopped");
        Scr_At(3, 0);
        if (emergency)
            Scr_Str("EMERGENCY ACTIVE");
        else
            Scr_Str("Press RESET button");
        return;
    }

    if (state == ST_EMG_RETURN || state == ST_EMG_STOPPED)
    {
        Scr_At(0, 0);  Scr_Str("*** EMERGENCY ***");
        Scr_At(1, 0);
        if (state == ST_EMG_STOPPED)
            Scr_Str("Elevator DISABLED");
        else if (overload)
            Scr_Str("Overload: holding");
        else
            Scr_Str("Returning to Floor 1");
        Scr_At(2, 0);  Scr_FloorDir();
        Scr_At(3, 0);
        if (state == ST_EMG_STOPPED)
            Scr_Str("Press RESET to clear");
        else
            Scr_Str("Requests disabled");
        return;
    }

    if (overload)
    {
        Scr_At(0, 0);  Scr_Str("!!! OVERLOAD !!!");
        Scr_At(1, 0);  Scr_LoadLine();
        Scr_At(2, 0);  Scr_Queue();
        Scr_At(3, 0);  Scr_Str("Stopped-reduce load");
        return;
    }

    Scr_At(0, 0);  Scr_FloorDir();
    Scr_At(1, 0);  Scr_Queue();
    Scr_At(2, 0);  Scr_LoadLine();
    Scr_At(3, 0);
    switch (state)
    {
        case ST_INIT:
            if (resetCause == 0)      Scr_Str("Reset: POWER-ON");
            else if (resetCause == 1) Scr_Str("BROWN-OUT RESET!");
            else                      Scr_Str("Reset: MCLR/other");
            break;
        case ST_WAIT_FLOOR: Scr_Str("Move car to a floor");  break;
        case ST_HOMING:     Scr_Str("Homing: moving DOWN");  break;
        case ST_IDLE:       Scr_Str("Status: IDLE");         break;
        case ST_DWELL:      Scr_Str("Status: STOPPED");      break;
        case ST_TRAVEL:
            n = Next_Stop();
            Scr_Str("Moving, next stop: ");
            if (n != 0)
                Scr_Chr((char)('0' + n));
            else
                Scr_Chr('-');
            break;
        default:            break;
    }
}

/* Write at most LCD_CHARS_PER_PASS changed characters per call */
void LCD_Service(void)
{
    u8 budget, left;

    budget = LCD_CHARS_PER_PASS;
    left = 80;
    while (left != 0 && budget != 0)
    {
        if (lcdNew[lcdScan] != lcdOld[lcdScan])
        {
            LCD_PutChar((u8)(lcdScan / 20), (u8)(lcdScan % 20), lcdNew[lcdScan]);
            lcdOld[lcdScan] = lcdNew[lcdScan];
            budget--;
        }
        lcdScan++;
        if (lcdScan >= 80)
            lcdScan = 0;
        left--;
    }
}

/*==========================================================================
 *  APPLICATION INIT AND MAIN LOOP
 *=========================================================================*/
void App_Init(void)
{
    u8 i;

    for (i = 0; i < NUM_TIMERS; i++)
        tmr[i] = 0;
    for (i = 0; i < 80; i++)
    {
        lcdNew[i] = ' ';
        lcdOld[i] = ' ';
    }

    isrTicks = 0;
    lastTicks = 0;
    state = ST_INIT;
    faultCode = FLT_NONE;
    emergency = 0;
    emergencyKey = 0;
    overload = 0;
    ovlCnt = 0;
    curFloor = 0;
    side = SIDE_NONE;
    runDir = DIR_NONE;
    travelDir = DIR_NONE;
    reqMask = 0;
    arrivalPending = 0;
    loadKg = 0;
    swStable = 0;
    swCand = 0xFF;
    swCnt = 0;
    swValid = 0;
    swChanged = 0;
    keyLast = 0;
    keyStable = 0;
    keyArmed = 0;
    motPhase = MP_BRAKE;
    motDir = DIR_NONE;
    motDuty = 0;
    buzzPhase = 0;
    lcdScan = 0;
    scrPos = 0;

    tmr[TM_INIT] = INIT_MS;
    tmr[TM_LCDREF] = LCD_REFRESH_MS;
    Motor_HwStop();
}

void Loop_Once(void)
{
    u8 i;

    Timers_Update();
    Switch_Service();
    Keypad_Service();
    Load_Service();
    Elevator_Update();
    Outputs_Update();
    if (tmr[TM_SCREEN] == 0)
    {
        tmr[TM_SCREEN] = SCREEN_MS;
        Scr_Compose();
    }
    if (tmr[TM_LCDREF] == 0)
    {
        tmr[TM_LCDREF] = LCD_REFRESH_MS;
        LCD_Resync();
        for (i = 0; i < 80; i++)
            lcdOld[i] = 0;                  /* force a full rewrite */
    }
    LCD_Service();
}

/*==========================================================================
 *  TIMER0 INTERRUPT (~1 ms tick)
 *  The ISR only counts ticks and calls no functions
 *=========================================================================*/
void __interrupt() isr(void)
{
    if (INTCON & 0x04)
    {
        INTCON = (u8)(INTCON & 0xFB);
        TMR0 = TMR0_RELOAD;
        isrTicks++;
    }
}

/*==========================================================================
 *  MAIN
 *=========================================================================*/
void main(void)
{
    HW_Init();
    LCD_Init_HW();
    App_Init();

    while (1)
    {
        Loop_Once();
    }
}
