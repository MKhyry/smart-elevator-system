// Smart_Elevator_XC8.c
/*==============================================================================
  SMART ELEVATOR - PIC16F877A @ 20 MHz (HS crystal) - MPLAB XC8 (v2.x)
  5 floors, 1 request key per floor, floor-switch position feedback, CCP1 PWM.

  NOT compiled with XC8 by the author of this file. Build it, read the compiler
  output, and test on hardware in the stages given in the connection guide.

  PIN MAP (physical 40-pin DIP numbers in brackets)
    RA0 [2]  AN0  simulated-load potentiometer wiper
    RA1 [3]  Floor 1 switch   \
    RA2 [4]  Floor 2 switch    |  active LOW: switch closes to GND,
    RA3 [5]  Floor 3 switch    |  external 10k pull-up to +5V on EACH pin
    RA4 [6]  Floor 4 switch    |  (RA4 is open-drain: pull-up is mandatory)
    RA5 [7]  Floor 5 switch   /
    RB0-RB3 [33-36] keypad rows (outputs)
    RB4-RB7 [37-40] keypad columns (inputs, pull-ups)
    RC0 [15] driver IN1 (AIN1)      RC1 [16] driver IN2 (AIN2)
    RC2 [17] CCP1 PWM -> driver PWM/EN input (PWMA)
    RC3 [18] LED floor 5  RC4 [23] LED floor 4  RC5 [24] LED floor 3
    RC6 [25] LED floor 2  RC7 [26] LED floor 1
    RD0 [19] LCD RS   RD1 [20] LCD E   RD4-RD7 [27-30] LCD D4-D7  (RW -> GND)
    RE0 [8]  buzzer transistor base (via resistor)
    RE1 [9]  driver STBY / enable (TB6612FNG).  Unused if L293D is kept.
    Unused: RD2, RD3, RE2 -> driven LOW, leave unconnected.

  KEYS: 1..5 = floor requests, A = emergency, everything else ignored.

  SCHEDULING (SCAN / LOOK, requests accepted at any time):
    - pendingMask bit (f-1) = floor f requested. A bit is cleared ONLY when that
      floor's switch is confirmed while the cabin is there. Duplicates impossible.
    - While travelling UP the cabin stops at every pending floor it reaches
      (including ones requested after departure), then continues up while
      anything pending remains above; only then does it reverse. Same for DOWN.
    - A request behind the cabin waits for the reversal.
    - Idle with nothing pending: next trip goes to the NEAREST pending floor.
    - Request for the floor the stopped cabin is standing on (switch active)
      is served at once: no movement, LED never lights.
    - Emergency (A): clears the queue, buzzer ON, drives DOWN to Floor 1,
      stops on the Floor 1 switch, stays disabled until hardware reset.
==============================================================================*/

#include <xc.h>
#include <stdint.h>

#define _XTAL_FREQ 20000000UL

#pragma config FOSC  = HS     // 20 MHz crystal
#pragma config WDTE  = OFF
#pragma config PWRTE = ON
#pragma config BOREN = ON
#pragma config LVP   = OFF    // RB3 is a normal I/O pin (keypad row 4)
#pragma config CPD   = OFF
#pragma config WRT   = OFF
#pragma config CP    = OFF
#pragma config DEBUG = OFF    // RB6/RB7 stay general-purpose I/O

/*==============================================================================
  USER TUNING  (calibrate on the real prototype)
==============================================================================*/
/* Motor speed: PWM duty in per-mille of full scale (0..1000 = 0..100 %).
   Start LOW. Raise in steps of 25-50 until the cabin moves smoothly and slowly. */
#define MOTOR_DUTY_UP          400u
#define MOTOR_DUTY_DOWN        400u
#define MOTOR_START_DUTY       250u   /* first duty after a start, then ramps up */
#define MOTOR_RAMP_STEP        10u    /* per-mille added every 5 ms               */
#define MOTOR_DUTY_LIMIT       800u   /* absolute software cap on duty            */
#define MOTOR_SWAP_DIRECTION   0      /* set 1 if UP/DOWN are reversed on the rig */

/* PWM frequency = 20 kHz / T2 prescale.  0 -> 20 kHz (TB6612), 1 -> 5 kHz,
   2 -> 1.25 kHz. Use 1 if an L293D is kept (it is slow above ~5 kHz). */
#define PWM_T2CKPS_BITS        0

/* 1 = short-brake when stopped (needs driver STBY high / EN high),
   0 = coast (driver outputs off). */
#define STOP_MODE_BRAKE        1

/* Timing, in 5 ms ticks */
#define SW_DEBOUNCE_TICKS      4u     /* floor switch must be stable 20 ms      */
#define KEY_DEBOUNCE_TICKS     4u     /* key must be stable 20 ms               */
#define MOTOR_SETTLE_TICKS     40u    /* 200 ms dead time after every stop      */
#define ARRIVAL_DWELL_TICKS    200u   /* 1 s pause at a served floor            */
#define MOVE_WATCHDOG_TICKS    4000u  /* 20 s with no new floor switch = fault  */
#define SENSOR_RECOVER_TICKS   200u   /* 1 s of one valid switch clears a fault */
#define STOPPED_NOSW_TICKS     200u   /* 1 s with no switch while parked = fault*/
#define ADC_PERIOD_TICKS       10u    /* load sampled every 50 ms               */
#define LCD_ROW_PERIOD_TICKS   4u     /* one LCD row refreshed every 20 ms      */

/* 1 = no floor switch active while parked is a fault (recommended).
   0 = tolerate cabin coasting slightly off its switch. */
#define STOPPED_NOSW_IS_FAULT  1

/* Simulated load (potentiometer). ADC 0..1023 -> 0..1000 "kg" (demo scale). */
#define MAX_LOAD               500u
#define LOAD_HYSTERESIS        20u
#define LOAD_CONFIRM_SAMPLES   3u

/*==============================================================================
  CONSTANTS
==============================================================================*/
#define NUM_FLOORS    5u
#define LCD_COLS      20u

#define BUZZER        PORTEbits.RE0
#define MOTOR_STBY    PORTEbits.RE1

#define M_IN1         0x01u    /* RC0 */
#define M_IN2         0x02u    /* RC1 */
#define M_EN          0x04u    /* RC2 (latch value used when CCP1 is off) */

#define PWM_PR2_VALUE 249u     /* period = 4*(PR2+1) = 1000 counts          */
#define PWM_COUNTS    1000u

#define TMR0_RELOAD   61u      /* 1:128 prescale, 195 counts = 4.99 ms      */

/* Elevator states */
#define ST_NO_POSITION   0u
#define ST_IDLE          1u
#define ST_DWELL         2u
#define ST_MOVING_UP     3u
#define ST_MOVING_DOWN   4u
#define ST_EMERG_RETURN  5u
#define ST_EMERG_STOPPED 6u
#define ST_EMERG_FAULT   7u
#define ST_SENSOR_ERROR  8u

/* Directions */
#define DIR_NONE  0u
#define DIR_UP    1u
#define DIR_DOWN  2u

/* Fault codes */
#define FAULT_NONE       0u
#define FAULT_MULTI      1u
#define FAULT_NOSW       2u
#define FAULT_TIMEOUT    3u
#define FAULT_DIRECTION  4u
#define FAULT_NOPOS      5u

/*==============================================================================
  GLOBAL VARIABLES
==============================================================================*/
static volatile uint8_t isrTicks = 0;   /* incremented by Timer0 ISR every 5 ms */
static uint8_t seenTicks = 0;
static uint8_t tickCounter = 0;

static uint8_t state = ST_NO_POSITION;
static uint8_t faultCode = FAULT_NONE;
static uint8_t emergencyActive = 0;
static uint8_t overloadActive = 0;

static uint8_t currentFloor = 0;        /* last CONFIRMED floor, 0 = unknown   */
static uint8_t travelDir = DIR_NONE;    /* SCAN direction memory               */
static uint8_t pendingMask = 0;         /* bit0 = floor 1 ... bit4 = floor 5   */

static uint8_t stableSw = 0;            /* debounced switches, bit0 = floor 1  */
static uint8_t swCand = 0;
static uint8_t swCnt = 0;
static uint8_t nActive = 0;             /* number of debounced active switches */
static uint8_t activeFloor = 0;         /* floor if exactly one active, else 0 */

static uint8_t needRelease = 0;         /* departure switch still held         */
static uint16_t segTicks = 0;
static uint16_t dwellTicks = 0;
static uint8_t noSwTicks = 0;
static uint8_t recoverTicks = 0;

static char keyCand = 0;
static uint8_t keyCnt = 0;
static uint8_t keyLatched = 0;

static uint8_t motorDirCmd = DIR_NONE;  /* what the controller wants           */
static uint8_t motorDirAct = DIR_NONE;  /* what the driver is actually doing   */
static uint8_t motorSettle = 0;
static uint16_t motorDuty = 0;
static uint8_t portCShadow = 0;         /* RC0-RC2 motor, RC3-RC7 LEDs         */

static uint16_t currentLoad = 0;
static uint8_t ovCnt = 0;
static uint8_t adcTimer = 0;
static uint8_t lcdTimer = 0;
static uint8_t lcdRow = 0;

static char lineBuf[LCD_COLS];
static uint8_t linePos = 0;

static const char keypad[4][4] =
{
    {'A', 'B', 'C', 'D'},
    {'E', 'F', 'G', 'H'},
    {'1', '2', '3', '4'},
    {'5', 'X',  0,   0 }
};

/*==============================================================================
  INTERRUPT: Timer0 5 ms tick (nothing else is done in the ISR)
==============================================================================*/
void __interrupt() ISR(void)
{
    if (INTCONbits.TMR0IF)
    {
        TMR0 = TMR0_RELOAD;
        INTCONbits.TMR0IF = 0;
        isrTicks++;
    }
}

/*==============================================================================
  LCD (20x4, 4-bit, RW tied to GND, fixed delays)
==============================================================================*/
static void LCD_Write4(uint8_t nib, uint8_t rs)
{
    uint8_t base = (uint8_t)((nib & 0xF0u) | (rs ? 0x01u : 0x00u));
    PORTD = base;
    __delay_us(2);
    PORTD = (uint8_t)(base | 0x02u);       /* E high */
    __delay_us(2);
    PORTD = base;                          /* E low  */
}

static void LCD_Byte(uint8_t v, uint8_t rs)
{
    LCD_Write4(v, rs);
    LCD_Write4((uint8_t)(v << 4), rs);
    __delay_us(50);
}

static void LCD_Cmd(uint8_t c)  { LCD_Byte(c, 0); }
static void LCD_Data(char c)    { LCD_Byte((uint8_t)c, 1); }

static void LCD_SetCursor(uint8_t row, uint8_t col)
{
    uint8_t addr;
    switch (row)
    {
        case 0:  addr = 0x00; break;
        case 1:  addr = 0x40; break;
        case 2:  addr = 0x14; break;
        default: addr = 0x54; break;
    }
    LCD_Cmd((uint8_t)(0x80u | (addr + col)));
}

static void LCD_Init(void)
{
    __delay_ms(50);
    LCD_Write4(0x30, 0); __delay_ms(5);
    LCD_Write4(0x30, 0); __delay_us(200);
    LCD_Write4(0x30, 0); __delay_us(200);
    LCD_Write4(0x20, 0); __delay_us(200);   /* switch to 4-bit */
    LCD_Cmd(0x28);                          /* 4-bit, 2/4-line, 5x8 */
    LCD_Cmd(0x0C);                          /* display on, cursor off */
    LCD_Cmd(0x06);                          /* entry mode: increment */
    LCD_Cmd(0x01);                          /* clear */
    __delay_ms(3);
}

/* ---- line builder: compose 20 chars in RAM, then write the row once ---- */
static void L_Begin(void) { linePos = 0; }

static void L_Char(char c)
{
    if (linePos < LCD_COLS) { lineBuf[linePos++] = c; }
}

static void L_Str(const char *s)
{
    while (*s) { L_Char(*s++); }
}

static void L_Num(uint16_t n)
{
    char tmp[5];
    uint8_t i = 0;
    if (n == 0) { L_Char('0'); return; }
    while (n > 0 && i < 5)
    {
        tmp[i++] = (char)('0' + (n % 10));
        n = (uint16_t)(n / 10);
    }
    while (i > 0) { L_Char(tmp[--i]); }
}

static void L_Floor(uint8_t f)
{
    if (f >= 1 && f <= NUM_FLOORS) { L_Char((char)('0' + f)); }
    else                           { L_Char('-'); }
}

static void L_Flush(uint8_t row)
{
    uint8_t i;
    while (linePos < LCD_COLS) { lineBuf[linePos++] = ' '; }
    LCD_SetCursor(row, 0);
    for (i = 0; i < LCD_COLS; i++) { LCD_Data(lineBuf[i]); }
}

static void L_Pick(uint8_t row, const char *a, const char *b,
                   const char *c, const char *d)
{
    if      (row == 0) { L_Str(a); }
    else if (row == 1) { L_Str(b); }
    else if (row == 2) { L_Str(c); }
    else               { L_Str(d); }
}

static void L_FaultText(void)
{
    switch (faultCode)
    {
        case FAULT_MULTI:     L_Str("Multiple switches ON"); break;
        case FAULT_NOSW:      L_Str("No switch active");     break;
        case FAULT_TIMEOUT:   L_Str("Travel timeout");       break;
        case FAULT_DIRECTION: L_Str("Wrong floor order");    break;
        default:              L_Str("Position unknown");     break;
    }
}

/*==============================================================================
  ADC / SIMULATED LOAD
  Pot: outer pins +5V and GND, wiper -> RA0/AN0. ADCON1=0x8E: AN0 analog,
  VREF = VDD/VSS, right-justified. load = ADC * 1000 / 1023  (demo "kg").
==============================================================================*/
static uint16_t ADC_ReadRaw(void)
{
    uint8_t to = 200;
    ADCON0 = 0x81;                  /* Fosc/32, channel AN0, ADC on */
    __delay_us(20);                 /* acquisition time             */
    ADCON0bits.GO = 1;
    while (ADCON0bits.GO && to) { to--; }
    return (uint16_t)(((uint16_t)ADRESH << 8) | ADRESL);
}

static uint16_t Load_Read(void)
{
    uint16_t adc = ADC_ReadRaw();
    return (uint16_t)(((uint32_t)adc * 1000UL) / 1023UL);
}

static void Load_Task(void)
{
    currentLoad = Load_Read();

    if (!overloadActive)
    {
        if (currentLoad > MAX_LOAD)
        {
            if (++ovCnt >= LOAD_CONFIRM_SAMPLES) { overloadActive = 1; ovCnt = 0; }
        }
        else { ovCnt = 0; }
    }
    else
    {
        if (currentLoad <= (uint16_t)(MAX_LOAD - LOAD_HYSTERESIS))
        {
            if (++ovCnt >= LOAD_CONFIRM_SAMPLES) { overloadActive = 0; ovCnt = 0; }
        }
        else { ovCnt = 0; }
    }
}

/*==============================================================================
  FLOOR SWITCHES (active LOW on RA1..RA5, debounced as one 5-bit word)
==============================================================================*/
static uint8_t FloorBit(uint8_t f) { return (uint8_t)(1u << (f - 1u)); }

static uint8_t PopCount5(uint8_t m)
{
    uint8_t i, n = 0;
    for (i = 0; i < NUM_FLOORS; i++) { if (m & (1u << i)) { n++; } }
    return n;
}

static uint8_t FloorFromMask(uint8_t m)
{
    uint8_t i;
    for (i = 0; i < NUM_FLOORS; i++) { if (m & (1u << i)) { return (uint8_t)(i + 1u); } }
    return 0;
}

static uint8_t Switch_ReadRaw(void)
{
    uint8_t p = (uint8_t)~PORTA;            /* 1 = switch closed */
    return (uint8_t)((p >> 1) & 0x1Fu);     /* RA1 -> bit0 (floor 1) */
}

static void Switches_Tick(void)
{
    uint8_t raw = Switch_ReadRaw();

    if (raw == swCand)
    {
        if (swCnt < SW_DEBOUNCE_TICKS) { swCnt++; }
        if (swCnt >= SW_DEBOUNCE_TICKS) { stableSw = swCand; }
    }
    else
    {
        swCand = raw;
        swCnt = 0;
    }

    nActive = PopCount5(stableSw);
    activeFloor = (nActive == 1) ? FloorFromMask(stableSw) : 0;
}

/*==============================================================================
  KEYPAD (non-blocking, one scan per 5 ms tick)
  Rows RB0-RB3 driven low one at a time, columns RB4-RB7 read (low = pressed).
==============================================================================*/
static char Keypad_ScanRaw(void)
{
    uint8_t r, c, cols, found = 0;
    char key = 0;

    for (r = 0; r < 4; r++)
    {
        PORTB = (uint8_t)(0xF0u | ((uint8_t)(~(1u << r)) & 0x0Fu));
        __delay_us(30);
        cols = (uint8_t)((PORTB >> 4) & 0x0Fu);
        for (c = 0; c < 4; c++)
        {
            if ((cols & (1u << c)) == 0)
            {
                found++;
                key = keypad[r][c];
            }
        }
    }
    PORTB = 0xFF;                           /* all rows idle high */

    if (found != 1) { return 0; }           /* none, or ambiguous multi-press */
    return key;
}

/* ---------------- request management ---------------- */
static void Request_Add(uint8_t floor)
{
    uint8_t bit;

    if (floor < 1 || floor > NUM_FLOORS) { return; }
    if (emergencyActive) { return; }
    if (state != ST_IDLE && state != ST_DWELL &&
        state != ST_MOVING_UP && state != ST_MOVING_DOWN) { return; }

    bit = FloorBit(floor);
    if (pendingMask & bit) { return; }                       /* no duplicates */

    if ((state == ST_IDLE || state == ST_DWELL) &&
        currentFloor == floor && activeFloor == floor)
    {
        return;     /* already standing here: served instantly, no LED, no trip */
    }
    pendingMask |= bit;
}

static void Key_Process(char k)
{
    if (k >= '1' && k <= '5')      { Request_Add((uint8_t)(k - '0')); }
    else if (k == 'A')             { emergencyActive = 1; }
    /* every other key is ignored */
}

static void Keypad_Tick(void)
{
    char raw = Keypad_ScanRaw();

    if (raw == keyCand)
    {
        if (keyCnt < KEY_DEBOUNCE_TICKS) { keyCnt++; }
    }
    else
    {
        keyCand = raw;
        keyCnt = 1;
    }

    if (keyCnt >= KEY_DEBOUNCE_TICKS)
    {
        if (keyCand != 0)
        {
            if (!keyLatched) { keyLatched = 1; Key_Process(keyCand); }  /* once per press */
        }
        else
        {
            keyLatched = 0;                                             /* released */
        }
    }
}

/*==============================================================================
  PWM + MOTOR DRIVER
  Driver mapping (TB6612FNG): RC0=AIN1, RC1=AIN2, RC2/CCP1=PWMA, RE1=STBY.
  UP   = IN1 high, IN2 low.   DOWN = IN1 low, IN2 high.
  Stop = short brake (IN1=IN2=1, PWM pin high, STBY high) or coast.
==============================================================================*/
static void PWM_Set(uint16_t duty)
{
    if (duty > MOTOR_DUTY_LIMIT) { duty = MOTOR_DUTY_LIMIT; }
    CCPR1L  = (uint8_t)(duty >> 2);
    CCP1CON = (uint8_t)(0x0Cu | ((duty & 0x03u) << 4));   /* PWM mode + 2 LSBs */
}

static void Motor_DriverDisable(void)
{
    portCShadow &= (uint8_t)~M_EN;
    PORTC = portCShadow;            /* latch low first, then release the pin */
    CCP1CON = 0;
    MOTOR_STBY = 0;
}

static void Motor_Brake(void)
{
#if STOP_MODE_BRAKE
    portCShadow |= (uint8_t)(M_IN1 | M_IN2 | M_EN);
    PORTC = portCShadow;
    CCP1CON = 0;                    /* RC2 now follows the latch (high) */
    MOTOR_STBY = 1;
#else
    portCShadow &= (uint8_t)~(M_IN1 | M_IN2 | M_EN);
    PORTC = portCShadow;
    CCP1CON = 0;
    MOTOR_STBY = 0;
#endif
}

static void Motor_StopNow(void)
{
    Motor_Brake();
    motorDirCmd = DIR_NONE;
    motorDirAct = DIR_NONE;
    motorDuty = 0;
    motorSettle = MOTOR_SETTLE_TICKS;
}

static uint16_t Motor_TargetDuty(uint8_t dir)
{
    uint16_t t = (dir == DIR_UP) ? MOTOR_DUTY_UP : MOTOR_DUTY_DOWN;
    if (t > MOTOR_DUTY_LIMIT) { t = MOTOR_DUTY_LIMIT; }
    return t;
}

static void Motor_Start(uint8_t dir)
{
    uint8_t d = dir;
    uint16_t target = Motor_TargetDuty(dir);

#if MOTOR_SWAP_DIRECTION
    d = (dir == DIR_UP) ? DIR_DOWN : DIR_UP;
#endif

    Motor_DriverDisable();                              /* 1. driver disabled   */
    portCShadow &= (uint8_t)~(M_IN1 | M_IN2 | M_EN);
    if (d == DIR_UP) { portCShadow |= M_IN1; }          /* 2. change direction  */
    else             { portCShadow |= M_IN2; }
    PORTC = portCShadow;
    MOTOR_STBY = 1;                                     /* 3. enable driver     */
    motorDuty = (MOTOR_START_DUTY < target) ? MOTOR_START_DUTY : target;
    PWM_Set(motorDuty);                                 /* 4. PWM on (soft start) */
}

/* Called every 5 ms: reversal sequencing, dead time, start and speed ramp. */
static void Motor_Tick(void)
{
    uint16_t target;

    if (motorDirAct != DIR_NONE && motorDirCmd != motorDirAct)
    {
        Motor_Brake();                                  /* stop or reversal */
        motorDirAct = DIR_NONE;
        motorDuty = 0;
        motorSettle = MOTOR_SETTLE_TICKS;
        return;
    }

    if (motorDirAct == DIR_NONE)
    {
        if (motorSettle > 0) { motorSettle--; return; }
        if (motorDirCmd != DIR_NONE)
        {
            Motor_Start(motorDirCmd);
            motorDirAct = motorDirCmd;
        }
        return;
    }

    target = Motor_TargetDuty(motorDirAct);
    if (motorDuty < target)
    {
        motorDuty = (uint16_t)(motorDuty + MOTOR_RAMP_STEP);
        if (motorDuty > target) { motorDuty = target; }
    }
    else if (motorDuty > target)
    {
        motorDuty = target;
    }
    PWM_Set(motorDuty);
}

/*==============================================================================
  SCHEDULER (SCAN / LOOK)
==============================================================================*/
static uint8_t BitsAbove(uint8_t f)
{
    if (f < 1 || f > NUM_FLOORS) { return 0; }
    return (uint8_t)((0x1Fu << f) & 0x1Fu);
}

static uint8_t BitsBelow(uint8_t f)
{
    if (f < 1 || f > NUM_FLOORS) { return 0; }
    return (uint8_t)((1u << (f - 1u)) - 1u);
}

static uint8_t Has_Request_Ahead(uint8_t f, uint8_t dir)
{
    if (dir == DIR_UP)   { return (uint8_t)((pendingMask & BitsAbove(f)) != 0); }
    if (dir == DIR_DOWN) { return (uint8_t)((pendingMask & BitsBelow(f)) != 0); }
    return 0;
}

static uint8_t NearestAbove(uint8_t f)
{
    uint8_t i;
    for (i = (uint8_t)(f + 1u); i <= NUM_FLOORS; i++)
    {
        if (pendingMask & FloorBit(i)) { return i; }
    }
    return 0;
}

static uint8_t NearestBelow(uint8_t f)
{
    uint8_t i;
    for (i = f; i > 1; i--)                     /* no unsigned underflow */
    {
        if (pendingMask & FloorBit((uint8_t)(i - 1u))) { return (uint8_t)(i - 1u); }
    }
    return 0;
}

static uint8_t Scheduler_Pick(uint8_t f, uint8_t lastDir)
{
    uint8_t up = NearestAbove(f);
    uint8_t dn = NearestBelow(f);

    if (up == 0 && dn == 0) { return DIR_NONE; }
    if (lastDir == DIR_UP)   { return up ? DIR_UP : DIR_DOWN; }
    if (lastDir == DIR_DOWN) { return dn ? DIR_DOWN : DIR_UP; }
    if (up && dn)            { return ((uint8_t)(up - f) <= (uint8_t)(f - dn)) ? DIR_UP : DIR_DOWN; }
    return up ? DIR_UP : DIR_DOWN;
}

/*==============================================================================
  FAULTS / EMERGENCY / ARRIVAL
==============================================================================*/
static void Fault_Enter(uint8_t code)
{
    Motor_StopNow();
    faultCode = code;
    recoverTicks = 0;
    state = emergencyActive ? ST_EMERG_FAULT : ST_SENSOR_ERROR;
}

static void Move_Begin(uint8_t dir, uint8_t newState)
{
    state = newState;
    travelDir = dir;
    segTicks = 0;
    needRelease = (nActive != 0) ? 1 : 0;
    motorDirCmd = dir;
}

static void Emergency_Enter(void)
{
    pendingMask = 0;                                    /* normal requests dropped */

    if (state == ST_NO_POSITION || state == ST_SENSOR_ERROR || nActive > 1 ||
        currentFloor < 1)
    {
        if (nActive > 1)                    { faultCode = FAULT_MULTI; }
        else if (state != ST_SENSOR_ERROR)  { faultCode = FAULT_NOPOS; }
        Motor_StopNow();
        state = ST_EMERG_FAULT;
        return;
    }

    if (activeFloor == 1)                               /* already at Floor 1 */
    {
        Motor_StopNow();
        currentFloor = 1;
        state = ST_EMERG_STOPPED;
        return;
    }

    travelDir = DIR_DOWN;
    segTicks = 0;
    needRelease = (nActive != 0) ? 1 : 0;
    state = ST_EMERG_RETURN;
    motorDirCmd = DIR_DOWN;
}

static void Floor_Arrived(uint8_t g)
{
    if ((travelDir == DIR_UP && g < currentFloor) ||
        (travelDir == DIR_DOWN && g > currentFloor))
    {
        Fault_Enter(FAULT_DIRECTION);
        return;
    }

    currentFloor = g;
    segTicks = 0;
    needRelease = 1;

    if (state == ST_EMERG_RETURN)
    {
        if (g == 1) { Motor_StopNow(); state = ST_EMERG_STOPPED; }
        return;
    }

    if (pendingMask & FloorBit(g))                      /* requested floor reached */
    {
        pendingMask &= (uint8_t)~FloorBit(g);           /* clears request + LED    */
        Motor_StopNow();
        state = ST_DWELL;
        dwellTicks = ARRIVAL_DWELL_TICKS;
        if (pendingMask == 0) { travelDir = DIR_NONE; }
        return;
    }

    if (!Has_Request_Ahead(g, travelDir))               /* fail-safe: never run on */
    {
        Motor_StopNow();
        state = ST_IDLE;
        if (pendingMask == 0) { travelDir = DIR_NONE; }
    }
}

/*==============================================================================
  MAIN ELEVATOR STATE MACHINE (every 5 ms)
==============================================================================*/
static void Elevator_Tick(void)
{
    uint8_t d;

    if (emergencyActive &&
        state != ST_EMERG_RETURN && state != ST_EMERG_STOPPED &&
        state != ST_EMERG_FAULT)
    {
        Emergency_Enter();
    }

    if (nActive > 1 &&
        state != ST_EMERG_STOPPED && state != ST_EMERG_FAULT &&
        state != ST_SENSOR_ERROR)
    {
        Fault_Enter(FAULT_MULTI);
    }

    switch (state)
    {
    case ST_NO_POSITION:
        motorDirCmd = DIR_NONE;
        if (activeFloor != 0)
        {
            currentFloor = activeFloor;
            travelDir = DIR_NONE;
            noSwTicks = 0;
            state = ST_IDLE;
        }
        break;

    case ST_SENSOR_ERROR:
        motorDirCmd = DIR_NONE;
        if (activeFloor != 0)
        {
            if (++recoverTicks >= SENSOR_RECOVER_TICKS)
            {
                currentFloor = activeFloor;
                travelDir = DIR_NONE;
                faultCode = FAULT_NONE;
                recoverTicks = 0;
                noSwTicks = 0;
                state = ST_IDLE;
            }
        }
        else { recoverTicks = 0; }
        break;

    case ST_IDLE:
    case ST_DWELL:
        motorDirCmd = DIR_NONE;

        if (nActive == 0)
        {
#if STOPPED_NOSW_IS_FAULT
            if (++noSwTicks >= STOPPED_NOSW_TICKS)
            {
                noSwTicks = 0;
                Fault_Enter(FAULT_NOSW);
                break;
            }
#endif
        }
        else
        {
            noSwTicks = 0;
            if (activeFloor != 0) { currentFloor = activeFloor; }
        }

        if (state == ST_DWELL)
        {
            if (dwellTicks > 0) { dwellTicks--; }
            else                { state = ST_IDLE; }
            break;
        }

        pendingMask &= (uint8_t)~FloorBit(currentFloor);    /* safety net */
        if (overloadActive) { break; }                       /* no start while overloaded */

        d = Scheduler_Pick(currentFloor, travelDir);
        if (d == DIR_NONE) { travelDir = DIR_NONE; }
        else { Move_Begin(d, (d == DIR_UP) ? ST_MOVING_UP : ST_MOVING_DOWN); }
        break;

    case ST_MOVING_UP:
    case ST_MOVING_DOWN:
    case ST_EMERG_RETURN:
        d = (state == ST_MOVING_UP) ? DIR_UP : DIR_DOWN;
        motorDirCmd = overloadActive ? DIR_NONE : d;         /* overload holds the cabin */

        if (!overloadActive)
        {
            if (++segTicks >= MOVE_WATCHDOG_TICKS)           /* safety only, never arrival */
            {
                Fault_Enter(FAULT_TIMEOUT);
                break;
            }
        }

        if (nActive == 0)
        {
            needRelease = 0;                                 /* normal between floors */
        }
        else if (activeFloor != 0 && !(needRelease && activeFloor == currentFloor))
        {
            Floor_Arrived(activeFloor);
        }
        break;

    case ST_EMERG_STOPPED:
    case ST_EMERG_FAULT:
    default:
        motorDirCmd = DIR_NONE;
        break;
    }
}

/*==============================================================================
  OUTPUTS: LEDs + buzzer
==============================================================================*/
static void Outputs_Update(void)
{
    uint8_t f, leds = 0, b = 0;

    for (f = 1; f <= NUM_FLOORS; f++)
    {
        if (pendingMask & FloorBit(f)) { leds |= (uint8_t)(1u << (8u - f)); }  /* floor f -> RC(8-f) */
    }
    portCShadow = (uint8_t)((portCShadow & 0x07u) | leds);
    PORTC = portCShadow;

    if (emergencyActive || overloadActive)  { b = 1; }
    else if (state == ST_SENSOR_ERROR)      { b = (uint8_t)((tickCounter & 0x40u) ? 1 : 0); }
    BUZZER = b;
}

/*==============================================================================
  LCD SCREENS (one row per call)
==============================================================================*/
static void LCD_Task(void)
{
    uint8_t row = lcdRow;
    uint8_t i, printed = 0;

    lcdRow = (uint8_t)((lcdRow + 1u) & 0x03u);
    L_Begin();

    if (state == ST_EMERG_STOPPED)
    {
        L_Pick(row, "*** EMERGENCY ***", "Elevator disabled",
                    "Cabin at Floor 1", "Press RESET button");
    }
    else if (state == ST_EMERG_RETURN)
    {
        switch (row)
        {
        case 0: L_Str("*** EMERGENCY ***"); break;
        case 1:
            if (overloadActive) { L_Str("OVERLOAD - WAITING"); }
            else                { L_Str("Returning to Floor 1"); }
            break;
        case 2: L_Str("Floor: "); L_Floor(currentFloor); L_Str(" Dir: DOWN"); break;
        default:
            if (overloadActive) { L_Str("Reduce load to move"); }
            else { L_Str("SimLoad:"); L_Num(currentLoad); L_Str("/"); L_Num(MAX_LOAD); L_Str(" kg"); }
            break;
        }
    }
    else if (state == ST_EMERG_FAULT)
    {
        switch (row)
        {
        case 0: L_Str("*** EMERGENCY ***"); break;
        case 1: L_Str("SENSOR FAULT - STOP"); break;
        case 2: L_FaultText(); break;
        default: L_Str("Press RESET button"); break;
        }
    }
    else if (state == ST_SENSOR_ERROR)
    {
        switch (row)
        {
        case 0: L_Str("FLOOR SENSOR ERROR"); break;
        case 1: L_FaultText(); break;
        case 2: L_Str("Motor stopped"); break;
        default: L_Str("Place on 1 floor sw"); break;
        }
    }
    else if (state == ST_NO_POSITION)
    {
        L_Pick(row, "POSITION UNKNOWN", "Move cabin onto a",
                    "floor switch", "Motor disabled");
    }
    else if (overloadActive)
    {
        switch (row)
        {
        case 0: L_Str("!!! OVERLOAD !!!"); break;
        case 1: L_Str("SimLoad:"); L_Num(currentLoad); L_Str(" Max:"); L_Num(MAX_LOAD); break;
        case 2: L_Str("Elevator stopped"); break;
        default: L_Str("Reduce the load"); break;
        }
    }
    else
    {
        switch (row)
        {
        case 0:
            L_Str("Floor: ");
            L_Floor(currentFloor);
            if ((state == ST_MOVING_UP || state == ST_MOVING_DOWN) && nActive == 0) { L_Char('~'); }
            else { L_Char(' '); }
            L_Str(" Dir: ");
            if      (state == ST_MOVING_UP)   { L_Str("UP"); }
            else if (state == ST_MOVING_DOWN) { L_Str("DOWN"); }
            else                              { L_Str("IDLE"); }
            break;
        case 1:
            L_Str("SimLoad:"); L_Num(currentLoad); L_Str("/"); L_Num(MAX_LOAD); L_Str(" kg");
            break;
        case 2:
            L_Str("Req: ");
            for (i = 1; i <= NUM_FLOORS; i++)
            {
                if (pendingMask & FloorBit(i))
                {
                    if (printed > 0) { L_Char(' '); }
                    L_Char((char)('0' + i));
                    printed++;
                }
            }
            if (printed == 0) { L_Str("NONE"); }
            break;
        default:
            L_Str("Status: ");
            if (state == ST_MOVING_UP || state == ST_MOVING_DOWN) { L_Str("MOVING"); }
            else if (state == ST_DWELL)                           { L_Str("ARRIVED"); }
            else                                                  { L_Str("STANDBY"); }
            break;
        }
    }

    L_Flush(row);
}

/*==============================================================================
  5 ms TASK
==============================================================================*/
static void Tick_5ms(void)
{
    tickCounter++;

    Switches_Tick();
    Keypad_Tick();

    if (++adcTimer >= ADC_PERIOD_TICKS) { adcTimer = 0; Load_Task(); }

    Elevator_Tick();
    Motor_Tick();
    Outputs_Update();

    if (++lcdTimer >= LCD_ROW_PERIOD_TICKS) { lcdTimer = 0; LCD_Task(); }
}

/*==============================================================================
  INITIALISATION
==============================================================================*/
static void System_Init(void)
{
    uint8_t i;

    PORTA = 0; PORTB = 0xFF; PORTC = 0; PORTD = 0; PORTE = 0;

    TRISA = 0x3F;       /* RA0..RA5 inputs                                  */
    TRISB = 0xF0;       /* RB0-RB3 rows out, RB4-RB7 columns in             */
    TRISC = 0x00;       /* motor + LEDs out                                 */
    TRISD = 0x00;       /* LCD + unused (low) out                           */
    TRISE = 0x00;       /* RE0 buzzer, RE1 STBY, RE2 unused (low); PSPMODE=0 */

    ADCON1 = 0x8E;      /* AN0 analog, all other pins digital, right-justified */

    /* Timer0: internal clock, prescaler 1:128 -> 5 ms tick; weak pull-ups on PORTB */
    OPTION_REG = 0x06;
    TMR0 = TMR0_RELOAD;

    /* Timer2 + CCP1: PWM time base. CCP1 stays OFF until the motor starts. */
    PR2 = PWM_PR2_VALUE;
    T2CON = (uint8_t)(0x04u | PWM_T2CKPS_BITS);
    CCP1CON = 0;

    portCShadow = 0;
    Motor_Brake();
    motorSettle = MOTOR_SETTLE_TICKS;
    BUZZER = 0;

    LCD_Init();

    /* Settle the switch debouncer before the first decision. */
    swCand = Switch_ReadRaw();
    stableSw = swCand;
    swCnt = 0;
    for (i = 0; i < (uint8_t)(SW_DEBOUNCE_TICKS + 2u); i++)
    {
        Switches_Tick();
        __delay_ms(5);
    }

    currentLoad = Load_Read();
    overloadActive = (currentLoad > MAX_LOAD) ? 1 : 0;

    state = ST_NO_POSITION;
}

/*==============================================================================
  MAIN
==============================================================================*/
void main(void)
{
    System_Init();

    L_Begin(); L_Str("SMART ELEVATOR");   L_Flush(0);
    L_Begin(); L_Str("Initializing...");  L_Flush(1);
    L_Begin();                            L_Flush(2);
    L_Begin();                            L_Flush(3);
    __delay_ms(1000);

    seenTicks = isrTicks;
    INTCONbits.TMR0IF = 0;
    INTCONbits.TMR0IE = 1;
    INTCONbits.GIE = 1;

    while (1)
    {
        while (seenTicks != isrTicks)
        {
            seenTicks++;
            Tick_5ms();
        }
    }
}
