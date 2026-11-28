/*==========================================================================
 *  EE 128 - Team 7 "Auto RG Rover"
 *  FINAL PROJECT CODE   (rev 2: control logic follows the Control Flowchart)
 *    3x HC-SR04 obstacle avoidance + TCS34725 stop/go + 2 stepper motors
 *    (one L298N board per motor)
 *
 *  This puts the three tested programs together:
 *    ultrasonic test   same pins; the echoes are now timed by interrupts so
 *                      the motors never wait for a sensor
 *    RGB sensor test   same I2C1 driver (bus clear, chip-ID check, sensor search)
 *    motor test        same full-step sequence on the same IN / EN pins
 *  and adds the decision logic from the Control Flowchart.
 *
 *  SCHEDULE (EE128 midterm)
 *    System tick     PIT0, 1 ms interrupt; counts ms, sets the flags
 *                    flag_us / flag_ctrl / flag_rgb / flag_uart and ramps the
 *                    motor speeds.
 *    Ultrasonic TRIG main loop, flag-triggered, every sensor at 20 Hz,
 *                    staggered: front t=0 ms, left t=17 ms, right t=33 ms
 *                    (16.67 ms apart), 10 us TRIG pulse each.
 *    Echo capture    GPIO edge interrupts (rising + falling) on the three ECHO
 *                    pins (all on Port D, one PORTD interrupt), time-stamped
 *                    with the FTM1 counter.  The falling edge computes the
 *                    pulse width and the distance.
 *    Navigation      main loop, every 50 ms (dt = 0.05 s).
 *    Motors          PIT1 interrupt, 10 kHz: steps each stepper motor at its
 *                    own rate, so the rover keeps moving while the main loop
 *                    is busy with sensors.
 *    RGB sensor      TCS34725 on I2C1, 100 kHz, polled every 100 ms.
 *    UART monitor    UART0, 115200, every 100 ms:
 *                    state, Front, Left, Right, colour, RGB value.
 *
 *  CONTROL FLOWCHART -> BEHAVIOUR  (one rule per box of the flowchart)
 *    Front  < 25 cm            HALT.  Cruising resumes when the front is
 *                              >= FRONT_CLEAR_CM (35 cm) again.
 *    Right  < 15 cm            Turn_Left  until the right side is clear, then Cruise.
 *    Left   < 15 cm            Turn_Right until the left side is clear, then Cruise.
 *    Left AND Right < 15 cm    HALT.
 *    RGB green                 GO (Cruise).
 *    RGB red                   HALT until a green is seen.
 *    RGB any other colour      keep the previous state.
 *    nothing close             Cruise straight at 60 % of the maximum step rate.
 *  When several boxes apply at once the order is:
 *      faults / start-up / red   >   front   >   both sides   >   one side   >   cruise
 *
 *  WHEEL DIRECTIONS
 *    Forward = right-side tires CLOCKWISE and left-side tires COUNTER-CLOCKWISE
 *    when viewed from outside the rover.  The two motors are mounted as mirror
 *    images, so the same step sequence would turn them the same way round
 *    and the rover would spin on the spot.  drive(left, right) therefore takes
 *    "+ = this wheel rolls forward" for each side, and LEFT_MOTOR_INVERT /
 *    RIGHT_MOTOR_INVERT turn that into the stepping order of each motor
 *    (the left motor runs the sequence backwards).
 *       Turn_Left  : left wheel backward, right wheel forward   (pivot left)
 *       Turn_Right : left wheel forward,  right wheel backward  (pivot right)
 *    Set WHEEL_DIR_TEST to 1 once to check the wheels (see Settings).
 *
 *  MOTORS  Each L298N board drives ONE stepper motor (coil A on IN1/IN2, coil
 *    B on IN3/IN4, ENA / ENB are plain GPIO enables), with the same 4-step
 *    sequence as the motor test:
 *          step   IN1 IN2 IN3 IN4
 *            0     1   0   1   0
 *            1     0   1   1   0
 *            2     0   1   0   1
 *            3     1   0   0   1
 *    Sequence order 0,1,2,3,0... or 3,2,1,0,3... decides the rotation.
 *    Speed is the step rate (steps per second); 100 % = MAX_STEP_RATE_SPS.
 *    A stopped motor starts at START_RATE_SPS and speeds up gradually;
 *    slowing down and stopping are immediate.  When stopped the coils are
 *    released (STOP_RELEASE_COILS) so the motors and L298Ns do not heat up.
 *
 *  DECISION FILTER
 *    Every reading is put in a zone (front: STOP / MID / CLEAR,
 *    side: CLOSE / OK).  A zone only counts, and the motors only change
 *    because of it, after CONFIRM_COUNT readings IN A ROW fell in that same
 *    zone (the flowchart says "multiple readings").  For an OBSTACLE zone
 *    (front STOP, side CLOSE) the readings must also be within
 *    READING_AGREE_CM of each other ("within a close range of each other").
 *    One stray reading changes nothing.
 *
 *  COLOUR (stop-and-go latch)   green = GO, red = STOP until green again,
 *                               any other colour keeps the previous state.
 *
 *  FAULTS -> SAFE ACTION  (an alert line is sent over UART)
 *    front sensor gives no echo      -> HALT
 *    one side sensor gives no echo   -> treated as blocked: cruise in an arc
 *                                       away from it (BLIND_ARC_SPEED)
 *    both side sensors give no echo  -> HALT
 *    one side blind + other side close -> HALT (both sides count as blocked)
 *    RGB sensor NACK / timeout, or all-zero data 3 polls in a row -> HALT;
 *    it is searched for again once a second, and when it comes back the
 *    rover waits for a green before moving again.
 *    (Battery sag / wheel stall is NOT detected: the pin table has no
 *    battery or current sense input.)
 *
 *  UART OUTPUT  (every 100 ms; HALT is also shown for start-up and faults)
 *    State       F=045 L=102 R=023 Color=Green RGB=030,200,020
 *    State  = Cruise | Turn_Left | Turn_Right | HALT
 *    F/L/R  = front / left / right distance in cm
 *    Color  = Red | Green | Other
 *    RGB    = R,G,B scaled 0..255 against the clear channel
 *
 *  PORT PLAN  (every GPIO port is one direction only)
 *    Port D : inputs   - the three ECHO pins
 *    Port B : outputs  - the three TRIG pins + left L298N IN1..IN4
 *    Port C : outputs  - right L298N IN1..IN4, ENA / ENB of both boards
 *                        (plus I2C1 SCL / SDA, which are peripheral pins)
 *    Port A, Port E : not used (debug pins / on-board accelerometer and LED)
 *    UART0 (PTB16 RX / PTB17 TX) is wired to the OpenSDA USB bridge.
 *
 *  PIN MAP                                              (FRDM-K64F header pin)
 *    Front HC-SR04 : TRIG PTB18  (J1-1)    ECHO PTD0  (J2-6)
 *    Left  HC-SR04 : TRIG PTB19  (J1-3)    ECHO PTD1  (J2-12)
 *    Right HC-SR04 : TRIG PTB9   (J1-6)    ECHO PTD2  (J2-8)
 *    Left  L298N   : ENA PTC8 (J1-7)   ENB PTC9 (J1-9)
 *                    IN1 PTB2 (J4-2)  IN2 PTB3 (J4-4)  IN3 PTB10 (J4-6)  IN4 PTB11 (J4-8)
 *    Right L298N   : ENA PTC1 (J1-5)   ENB PTC2 (J1-14)
 *                    IN1 PTC0 (J1-11) IN2 PTC7 (J1-13) IN3 PTC5 (J1-15) IN4 PTC3 (J1-16)
 *    TCS34725 (I2C1) : SCL PTC10 (J4-12), SDA PTC11 (J4-10)
 *    Debug UART0   : PTB16 RX / PTB17 TX  (through the OpenSDA USB cable)
 *
 *  Each ECHO is a 5 V signal: ECHO -> 1k -> K64F pin, and 2k from that pin
 *  to GND (three dividers).  Power the HC-SR04s from 5 V.  The TCS34725 runs
 *  from 3.3 V.  Both L298N boards: tie each board's GND to the K64F GND.
 *
 *  If the project does not know fsl_device_registers.h, use
 *  #include "MK64F12.h" instead.
 *=========================================================================*/

#include <stdint.h>
#include "fsl_device_registers.h"

/* Declared in system_MK64F12.h; repeated here so the file stands alone. */
extern uint32_t SystemCoreClock;
extern void SystemCoreClockUpdate(void);

/*--------------------------------------------------------------------------
 *  Settings
 *------------------------------------------------------------------------*/
#define USE_RGB            1            /* 0 = no TCS34725 connected: skip it, the rover stays in GO */

/* WHEEL DIRECTION CHECK - do this once, with the rover lifted off the table.
   Set to 1, flash, and watch the wheels from OUTSIDE the rover:
       3 s  RIGHT wheel alone: must turn CLOCKWISE
       3 s  LEFT  wheel alone: must turn COUNTER-CLOCKWISE
   A wheel that turns the wrong way: flip its *_MOTOR_INVERT below.
   Then set this back to 0.                                                     */
#define WHEEL_DIR_TEST     0

/* Pins: ECHO inputs on Port D, TRIG outputs on Port B */
#define FRONT_TRIG_BIT    (1u << 18)    /* PTB18 */
#define LEFT_TRIG_BIT     (1u << 19)    /* PTB19 */
#define RIGHT_TRIG_BIT    (1u << 9)     /* PTB9  */
#define FRONT_ECHO_BIT    (1u << 0)     /* PTD0  */
#define LEFT_ECHO_BIT     (1u << 1)     /* PTD1  */
#define RIGHT_ECHO_BIT    (1u << 2)     /* PTD2  */
#define TRIG_MASK         (FRONT_TRIG_BIT | LEFT_TRIG_BIT | RIGHT_TRIG_BIT)
#define ECHO_MASK         (FRONT_ECHO_BIT | LEFT_ECHO_BIT | RIGHT_ECHO_BIT)

/* Left L298N (motor 1): IN1..IN4 on Port B, ENA / ENB on Port C */
#define LB_IN1_BIT        (1u << 2)     /* PTB2  */
#define LB_IN2_BIT        (1u << 3)     /* PTB3  */
#define LB_IN3_BIT        (1u << 10)    /* PTB10 */
#define LB_IN4_BIT        (1u << 11)    /* PTB11 */
#define LB_IN_MASK        (LB_IN1_BIT | LB_IN2_BIT | LB_IN3_BIT | LB_IN4_BIT)
#define LEFT_EN_MASK      ((1u << 8) | (1u << 9))       /* ENA PTC8, ENB PTC9 */

/* Right L298N (motor 2): IN1..IN4 and ENA / ENB all on Port C */
#define RB_IN1_BIT        (1u << 0)     /* PTC0 */
#define RB_IN2_BIT        (1u << 7)     /* PTC7 */
#define RB_IN3_BIT        (1u << 5)     /* PTC5 */
#define RB_IN4_BIT        (1u << 3)     /* PTC3 */
#define RB_IN_MASK        (RB_IN1_BIT | RB_IN2_BIT | RB_IN3_BIT | RB_IN4_BIT)
#define RIGHT_EN_MASK     ((1u << 1) | (1u << 2))       /* ENA PTC1, ENB PTC2 */

#define CORE_CLOCK_HZ     0u            /* 0 = detect automatically.  If distances look wrong or
                                           the serial text is garbled, put the real core clock
                                           here (20971520 or 120000000). */
#define UART_BAUD         115200u

/* Clearances (cm) - from the Control Flowchart */
#define FRONT_STOP_CM     25u           /* front closer than this: HALT                   */
#define FRONT_CLEAR_CM    35u           /* resume once the front is this clear (hysteresis;
                                           set equal to FRONT_STOP_CM for no hysteresis)  */
#define SIDE_MIN_CM       15u           /* side closer than this: turn away from it       */
#define US_MAX_CM         400u          /* HC-SR04 range */

/* Decision filter */
#define CONFIRM_COUNT     2u            /* readings in a row in the same zone before the motors react */
#define READING_AGREE_CM  5u            /* obstacle readings must be within this many cm of each other */
#define SENSOR_FAULT_COUNT 2u           /* echoes missed in a row before a sensor counts as failed    */

/* Motion: stepper motors.  Speed = steps per second, direction = order of the 4-step sequence */
#define STEP_TICK_HZ       10000u       /* step timer (PIT1) interrupt rate                      */
#define MAX_STEP_RATE_SPS  400u         /* 100 % speed = this many full steps per second.
                                           Too fast and a motor buzzes without turning: lower it. */
#define START_RATE_SPS     100u         /* a stopped motor starts at this rate (or less) ...     */
#define ACCEL_SPS_PER_MS   1u           /* ... and speeds up by this much every millisecond      */
#define STOP_RELEASE_COILS 1            /* 1 = coils off (ENA/ENB low) when stopped, 0 = keep holding */

/* The motors are mounted as mirror images (left shaft points left, right shaft points right),
   so one of them must run the step sequence backwards for the rover to go straight.
   Forward = right wheels clockwise, left wheels counter-clockwise, seen from outside.
   If the wheels are wrong, use WHEEL_DIR_TEST above:
     both wheels wrong -> flip BOTH flags (the rover drives backwards)
     one wheel wrong   -> flip only that wheel's flag (the rover spins on the spot)       */
#define LEFT_MOTOR_INVERT  1            /* 1 = left motor runs the sequence backwards for "forward" */
#define RIGHT_MOTOR_INVERT 0            /* 1 = right motor runs the sequence backwards for "forward" */

#define CRUISE_SPEED      60            /* % of max step rate, driving straight (midterm: 60 %)  */
#define TURN_OUTER_SPEED  55            /* % of max step rate, wheel on the outside of a turn    */
#define TURN_INNER_SPEED  (-55)         /* % wheel on the inside of a turn: -55 = pivot in place,
                                           0 = pivot on that wheel, +20 = gentle arc            */
#define BLIND_ARC_SPEED   30            /* % of the wheel on the blind side's far side when a side
                                           sensor has failed: cruises in an arc away from it    */
#define TURN_MIN_MS       300u          /* a turn lasts at least this long, even if the side clears sooner */
#define START_DELAY_MS    3000u         /* wheels stay off this long after reset      */

/* Schedule (1 ms tick) */
#define US_CYCLE_MS       50u           /* each ultrasonic sensor: 50 ms = 20 Hz        */
#define US_PHASE_FRONT    0u            /* front TRIG at t = 0 ms                       */
#define US_PHASE_LEFT     17u           /* left TRIG at t = 16.67 ms (rounded to 1 ms)  */
#define US_PHASE_RIGHT    33u           /* right TRIG at t = 33.3 ms                    */
#define CTRL_PHASE_MS     4u            /* control runs 4 ms after the front TRIG       */
#define RGB_PERIOD_MS     100u
#define RGB_PHASE_MS      24u
#define UART_PERIOD_MS    100u
#define UART_PHASE_MS     57u

/* Echo timing */
#define RISE_TIMEOUT_MS   10u           /* ECHO never went high: no echo (sensor/wiring fault) */
#define RANGE_TIMEOUT_MS  24u           /* ECHO still high after 24 ms: nothing within 400 cm  */
#define ECHO_SPAN_MS      45u           /* longest time the FTM1 counter must hold             */

/* TCS34725 */
#define I2C_HZ            100000u
#define I2C_TIMEOUT_MS    3u
#define TCS_ADDR          0x29u
#define TCS_ATIME_VAL     0xEBu         /* 50.4 ms integration (faster than the 100 ms poll) */
#define TCS_GAIN_VAL      0x01u         /* 4x gain */
#define RGB_ZERO_LIMIT    3u            /* all-zero polls in a row = sensor lost */
#define COLOR_MIN_CLEAR   100u          /* clear-channel counts below this: too dark, colour = other */
#define COLOR_DOMINANCE   140u          /* % the winning colour must beat both others by            */

/*--------------------------------------------------------------------------
 *  Types
 *------------------------------------------------------------------------*/
enum { SENSOR_FRONT = 0, SENSOR_LEFT, SENSOR_RIGHT, NUM_SENSORS };
enum { ECHO_IDLE = 0, ECHO_WAIT_RISE, ECHO_WAIT_FALL };
enum { ZONE_UNKNOWN = 0xFF };
enum { FZ_STOP = 0, FZ_MID, FZ_CLEAR };                  /* front zones */
enum { SZ_CLOSE = 0, SZ_OK };                            /* side zones  */

/* The four states the rover reports.  Start-up, red colour and faults are all HALT. */
typedef enum { NAV_HALT = 0, NAV_CRUISE, NAV_TURN_LEFT, NAV_TURN_RIGHT } nav_state_t;
typedef enum { COLOR_OTHER = 0, COLOR_RED, COLOR_GREEN } color_t;

typedef struct {
    char               label;           /* letter used in the serial output */
    volatile uint32_t *psor;            /* GPIOx_PSOR : drive TRIG high     */
    volatile uint32_t *pcor;            /* GPIOx_PCOR : drive TRIG low      */
    uint32_t           trig_bit;
} sensor_t;

typedef struct {                        /* one stepper motor on one L298N board */
    volatile uint32_t *in_psor;         /* set / clear registers of the port holding IN1..IN4 */
    volatile uint32_t *in_pcor;
    volatile uint32_t *en_psor;         /* set / clear registers of Port C (ENA + ENB)        */
    volatile uint32_t *en_pcor;
    uint32_t           en_mask;         /* ENA | ENB                                           */
    uint32_t           all_in;          /* IN1 | IN2 | IN3 | IN4                               */
    uint32_t           set_mask[4];     /* IN pins that go high in each step                   */
    uint32_t           clr_mask[4];     /* IN pins that go low in each step                    */
    volatile int32_t   cmd;             /* commanded speed, signed steps per second (drive())  */
    volatile uint32_t  rate;            /* speed right now, steps per second (after the ramp)  */
    volatile int8_t    dir;             /* +1 forward, -1 backward                             */
    uint32_t           acc;             /* step-rate accumulator (PIT1 interrupt only)         */
    uint8_t            phase;           /* 0..3, which step of the sequence we are on          */
    uint8_t            energized;       /* 1 = ENA / ENB high, coils driven                    */
} stepper_t;

/*--------------------------------------------------------------------------
 *  Globals
 *------------------------------------------------------------------------*/
static uint32_t core_hz, bus_hz;
static uint32_t ftm_hz;                 /* FTM1 counter frequency            */
static uint32_t ticks_per_100cm;        /* FTM1 ticks of echo per 100 cm (58 us per cm) */
static uint32_t trig_ticks;             /* FTM1 ticks >= 10 us               */
static stepper_t left_step, right_step;  /* the two stepper motors */
static void steppers_ramp_1ms(void);     /* called by the 1 ms tick */
static sensor_t sensors[NUM_SENSORS];

/* scheduler (written by the PIT0 interrupt) */
volatile uint32_t ms_ticks;
volatile uint8_t  flag_us;              /* bit per sensor: time to send its TRIG */
volatile uint8_t  flag_ctrl;
volatile uint8_t  flag_rgb;
volatile uint8_t  flag_uart;

/* echo capture (written by the PORTD interrupt) */
static volatile uint8_t  echo_state[NUM_SENSORS];
static volatile uint16_t echo_t0[NUM_SENSORS];
static volatile uint32_t echo_cm[NUM_SENSORS];
static volatile uint8_t  echo_new[NUM_SENSORS];
static volatile uint32_t trig_ms[NUM_SENSORS];

/* readings and zones (main loop) */
volatile uint32_t dist_cm[NUM_SENSORS]; /* last reading in cm: [0] front [1] left [2] right
                                           - add to the debugger Expressions view */
static uint32_t last_cm[NUM_SENSORS];   /* the reading before that (agreement check)    */
static uint8_t zone_raw[NUM_SENSORS];   /* zone of the latest reading                   */
static uint8_t zone_cnt[NUM_SENSORS];   /* readings in a row in that zone               */
static uint8_t zone_ok[NUM_SENSORS];    /* confirmed zone (ZONE_UNKNOWN until confirmed) */
static uint8_t miss_count[NUM_SENSORS];
static uint8_t sensor_fault[NUM_SENSORS];

/* navigation */
volatile int      cmd_left, cmd_right;  /* last wheel commands in % (debugger) */
static nav_state_t nav_state = NAV_HALT;
static uint32_t   nav_t0;               /* ms when the current state started   */
static uint8_t    front_hold;           /* 1 = halted by the front sensor until the front is clear again */

/* colour sensor */
static uint8_t  go_state = 1u;          /* 1 = GO, 0 = STOP (red seen)         */
static uint8_t  rgb_fault;
static color_t  rgb_color = COLOR_OTHER;/* colour seen on the latest poll      */
static uint16_t rgb_c, rgb_r, rgb_g, rgb_b;

/*--------------------------------------------------------------------------
 *  Clocks
 *------------------------------------------------------------------------*/
static void clocks_init(void)
{
    uint32_t div1, div2;

    if (CORE_CLOCK_HZ != 0u) {
        core_hz = CORE_CLOCK_HZ;
    } else {
        SystemCoreClockUpdate();
        core_hz = SystemCoreClock;
    }
    div1 = ((SIM_CLKDIV1 & SIM_CLKDIV1_OUTDIV1_MASK) >> SIM_CLKDIV1_OUTDIV1_SHIFT) + 1u;
    div2 = ((SIM_CLKDIV1 & SIM_CLKDIV1_OUTDIV2_MASK) >> SIM_CLKDIV1_OUTDIV2_SHIFT) + 1u;
    bus_hz = (uint32_t)(((uint64_t)core_hz * div1) / div2);          /* PIT, FTM and I2C run from the bus clock */
}

/*--------------------------------------------------------------------------
 *  System tick: PIT0, 1 ms interrupt.  Only counts and sets flags.
 *------------------------------------------------------------------------*/
static void tick_init(void)
{
    SIM_SCGC6 |= SIM_SCGC6_PIT_MASK;                         /* clock for PIT */
    PIT_MCR = 0;                                             /* enable the PIT module */
    PIT_LDVAL0 = bus_hz / 1000u - 1u;                        /* 1 ms */
    PIT_TFLG0 = PIT_TFLG_TIF_MASK;
    PIT_TCTRL0 = PIT_TCTRL_TIE_MASK | PIT_TCTRL_TEN_MASK;    /* run, interrupt on */
    NVIC_SetPriority(PIT0_IRQn, 3);                          /* echo edges (1) and steps (2) come first */
    NVIC_EnableIRQ(PIT0_IRQn);
}

void PIT0_IRQHandler(void)
{
    static uint32_t phase100;                                /* 0..99 ms */
    uint32_t p50;

    PIT_TFLG0 = PIT_TFLG_TIF_MASK;                           /* clear the interrupt flag */
    ms_ticks++;

    if (++phase100 >= 100u) phase100 = 0u;
    p50 = (phase100 >= US_CYCLE_MS) ? (phase100 - US_CYCLE_MS) : phase100;

    if (p50 == US_PHASE_FRONT) flag_us |= (uint8_t)(1u << SENSOR_FRONT);
    if (p50 == US_PHASE_LEFT)  flag_us |= (uint8_t)(1u << SENSOR_LEFT);
    if (p50 == US_PHASE_RIGHT) flag_us |= (uint8_t)(1u << SENSOR_RIGHT);
    if (p50 == CTRL_PHASE_MS)  flag_ctrl = 1u;
    if (phase100 == RGB_PHASE_MS)  flag_rgb  = 1u;
    if (phase100 == UART_PHASE_MS) flag_uart = 1u;

    steppers_ramp_1ms();                                     /* motor speed ramp, once a millisecond */
}

static void delay_ms(uint32_t ms)                            /* needs the tick running */
{
    uint32_t t0 = ms_ticks;
    while ((ms_ticks - t0) < (ms + 1u)) { }
}

/*--------------------------------------------------------------------------
 *  FTM1: free-running 16-bit counter used to time-stamp the echo edges
 *  and to time the 10 us TRIG pulse and the microsecond delays.
 *  The prescaler is picked so that the counter holds more than the longest
 *  echo (45 ms) without wrapping.
 *------------------------------------------------------------------------*/
static void ftm1_init(void)
{
    uint32_t ps = 0u;

    while (ps < 7u && ((bus_hz >> ps) / 1000u) * ECHO_SPAN_MS > 65000u) ps++;
    ftm_hz = bus_hz >> ps;
    ticks_per_100cm = (uint32_t)(((uint64_t)ftm_hz * 58u) / 10000u);              /* 58 us per cm */
    trig_ticks      = (uint32_t)(((uint64_t)ftm_hz * 10u + 999999u) / 1000000u) + 1u;   /* >= 10 us */

    SIM_SCGC6 |= SIM_SCGC6_FTM1_MASK;                        /* clock for FTM1 */
    FTM1_SC    = 0;                                          /* stop while setting up */
    FTM1_CNTIN = 0;
    FTM1_MOD   = 0xFFFFu;
    FTM1_CNT   = 0;
    FTM1_SC    = FTM_SC_CLKS(1) | FTM_SC_PS(ps);             /* bus clock, free running */
}

static void delay_us(uint32_t us)                            /* needs ftm1_init() */
{
    uint32_t n = (uint32_t)(((uint64_t)us * ftm_hz) / 1000000u) + 1u;
    uint16_t t0 = (uint16_t)FTM1_CNT;
    while ((uint16_t)((uint16_t)FTM1_CNT - t0) < n) { }
}

/*--------------------------------------------------------------------------
 *  GPIO  (same pattern as the lab code: clock -> PCR mux -> PDDR)
 *  Port B : TRIG pins = outputs idling low.
 *  Port D : ECHO pins = inputs with a pull-down that interrupt on both edges.
 *------------------------------------------------------------------------*/
static void gpio_init(void)
{
    SIM_SCGC5 |= SIM_SCGC5_PORTB_MASK | SIM_SCGC5_PORTD_MASK;        /* clocks for Port B and Port D */

    /* TRIG outputs: front PTB18, left PTB19, right PTB9 */
    PORTB_PCR18 = PORT_PCR_MUX(1);
    PORTB_PCR19 = PORT_PCR_MUX(1);
    PORTB_PCR9  = PORT_PCR_MUX(1);

    /* ECHO inputs: front PTD0, left PTD1, right PTD2 */
    PORTD_PCR0  = PORT_PCR_MUX(1) | PORT_PCR_PE(1) | PORT_PCR_PS(0) | PORT_PCR_IRQC(0xB);
    PORTD_PCR1  = PORT_PCR_MUX(1) | PORT_PCR_PE(1) | PORT_PCR_PS(0) | PORT_PCR_IRQC(0xB);
    PORTD_PCR2  = PORT_PCR_MUX(1) | PORT_PCR_PE(1) | PORT_PCR_PS(0) | PORT_PCR_IRQC(0xB);

    GPIOB_PCOR  = TRIG_MASK;                                         /* TRIGs idle low */
    GPIOB_PDDR |= TRIG_MASK;                                         /* Port B pins = outputs */
    GPIOD_PDDR &= ~ECHO_MASK;                                        /* Port D pins = inputs  */

    PORTD_ISFR = 0xFFFFFFFFu;                                        /* clear old edge flags */
    NVIC_SetPriority(PORTD_IRQn, 1);                                 /* echo edges beat the 1 ms tick */
    NVIC_EnableIRQ(PORTD_IRQn);
}

static void sensor_define(uint32_t id, char label,
                          volatile uint32_t *psor, volatile uint32_t *pcor, uint32_t trig_bit)
{
    sensors[id].label    = label;
    sensors[id].psor     = psor;
    sensors[id].pcor     = pcor;
    sensors[id].trig_bit = trig_bit;
}

static void sensors_init(void)
{
    uint32_t i;

    sensor_define(SENSOR_FRONT, 'F', &GPIOB_PSOR, &GPIOB_PCOR, FRONT_TRIG_BIT);
    sensor_define(SENSOR_LEFT,  'L', &GPIOB_PSOR, &GPIOB_PCOR, LEFT_TRIG_BIT);
    sensor_define(SENSOR_RIGHT, 'R', &GPIOB_PSOR, &GPIOB_PCOR, RIGHT_TRIG_BIT);

    for (i = 0; i < NUM_SENSORS; i++) {                      /* nothing is trusted until confirmed */
        zone_raw[i] = ZONE_UNKNOWN;
        zone_ok[i]  = ZONE_UNKNOWN;
        zone_cnt[i] = 0u;
    }
}

/*--------------------------------------------------------------------------
 *  UART0 (PTB16 RX / PTB17 TX) - transmit only
 *------------------------------------------------------------------------*/
static void uart_init(void)
{
    uint32_t t, sbr, brfa;

    SIM_SCGC4 |= SIM_SCGC4_UART0_MASK;                       /* clock for UART0 */
    SIM_SCGC5 |= SIM_SCGC5_PORTB_MASK;                       /* clock for Port B */
    PORTB_PCR16 = PORT_PCR_MUX(3);                           /* UART0_RX */
    PORTB_PCR17 = PORT_PCR_MUX(3);                           /* UART0_TX */

    UART0_C2 = 0;
    UART0_C1 = 0;
    t    = (2u * core_hz + UART_BAUD / 2u) / UART_BAUD;      /* = 32*SBR + BRFA (UART0 uses the core clock) */
    sbr  = t >> 5;
    brfa = t & 0x1Fu;
    UART0_BDH = (uint8_t)((UART0_BDH & ~UART_BDH_SBR_MASK) | UART_BDH_SBR(sbr >> 8));
    UART0_BDL = (uint8_t)(sbr & 0xFFu);
    UART0_C4  = (uint8_t)((UART0_C4 & ~UART_C4_BRFA_MASK) | UART_C4_BRFA(brfa));
    UART0_C2  = UART_C2_TE_MASK;                             /* transmitter on */
}

static void uart_putc(char c)
{
    while (!(UART0_S1 & UART_S1_TDRE_MASK)) { }
    UART0_D = (uint8_t)c;
}

static void uart_puts(const char *s)
{
    while (*s) uart_putc(*s++);
}

static void uart_puts_pad(const char *s, uint8_t width)      /* text, then spaces up to 'width' columns */
{
    uint8_t n = 0u;
    while (*s) { uart_putc(*s++); n++; }
    while (n < width) { uart_putc(' '); n++; }
}

static void uart_put_u(uint32_t v, uint8_t digits)           /* zero-padded decimal */
{
    char buf[10];
    uint8_t i = 0;
    while (i < digits) { buf[i++] = (char)('0' + (v % 10u)); v /= 10u; }
    while (i) uart_putc(buf[--i]);
}

/*--------------------------------------------------------------------------
 *  Echo capture: edge interrupts on the three ECHO pins (all on Port D).
 *  Rising edge  -> latch the FTM1 count.
 *  Falling edge -> pulse width = now - latched count, then distance in cm.
 *------------------------------------------------------------------------*/
static void echo_edge(uint32_t id, uint32_t level)
{
    uint16_t now = (uint16_t)FTM1_CNT;
    uint32_t width, cm;

    if (level) {                                             /* rising edge: echo pulse starts */
        if (echo_state[id] == ECHO_WAIT_RISE) {
            echo_t0[id]    = now;
            echo_state[id] = ECHO_WAIT_FALL;
        }
    } else if (echo_state[id] == ECHO_WAIT_FALL) {           /* falling edge: echo pulse ended */
        width = (uint16_t)(now - echo_t0[id]);
        cm = (width * 100u + ticks_per_100cm / 2u) / ticks_per_100cm;    /* rounded to nearest cm */
        if (cm > US_MAX_CM) cm = US_MAX_CM;
        echo_cm[id]    = cm;
        echo_new[id]   = 1u;
        echo_state[id] = ECHO_IDLE;
    }
}

void PORTD_IRQHandler(void)
{
    uint32_t flags = PORTD_ISFR;
    PORTD_ISFR = flags;                                      /* clear the flags we are handling */
    if (flags & FRONT_ECHO_BIT) echo_edge(SENSOR_FRONT, (GPIOD_PDIR & FRONT_ECHO_BIT) != 0u);
    if (flags & LEFT_ECHO_BIT)  echo_edge(SENSOR_LEFT,  (GPIOD_PDIR & LEFT_ECHO_BIT)  != 0u);
    if (flags & RIGHT_ECHO_BIT) echo_edge(SENSOR_RIGHT, (GPIOD_PDIR & RIGHT_ECHO_BIT) != 0u);
}

/*--------------------------------------------------------------------------
 *  Ultrasonic: send the TRIG pulse (main loop, when its flag_us bit is set)
 *------------------------------------------------------------------------*/
static void sensor_trigger(uint32_t id)
{
    const sensor_t *s = &sensors[id];
    uint16_t t0;

    echo_state[id] = ECHO_WAIT_RISE;                         /* arm the edge capture first */
    trig_ms[id]    = ms_ticks;

    *s->psor = s->trig_bit;                                  /* TRIG high for >= 10 us */
    t0 = (uint16_t)FTM1_CNT;
    while ((uint16_t)((uint16_t)FTM1_CNT - t0) < trig_ticks) { }
    *s->pcor = s->trig_bit;
}

/*--------------------------------------------------------------------------
 *  Zones and the "same zone N times in a row" filter
 *------------------------------------------------------------------------*/
static uint8_t zone_of(uint32_t id, uint32_t cm)
{
    if (id == SENSOR_FRONT) {
        if (cm <  FRONT_STOP_CM)   return FZ_STOP;
        if (cm <  FRONT_CLEAR_CM)  return FZ_MID;
        return FZ_CLEAR;
    }
    return (cm < SIDE_MIN_CM) ? SZ_CLOSE : SZ_OK;
}

static void accept_reading(uint32_t id, uint32_t cm)
{
    uint8_t  z = zone_of(id, cm);
    uint8_t  obstacle = (id == SENSOR_FRONT) ? (z == FZ_STOP) : (z == SZ_CLOSE);
    uint32_t diff = (cm > last_cm[id]) ? (cm - last_cm[id]) : (last_cm[id] - cm);

    dist_cm[id]      = cm;
    miss_count[id]   = 0u;
    sensor_fault[id] = 0u;

    /* A reading adds to the run if it is in the same zone and, for an obstacle zone,
       also within READING_AGREE_CM of the reading before it. */
    if (z == zone_raw[id] && (!obstacle || diff <= READING_AGREE_CM)) {
        if (zone_cnt[id] < 255u) zone_cnt[id]++;             /* same zone again */
    } else {
        zone_raw[id] = z;                                    /* different zone: start counting again */
        zone_cnt[id] = 1u;
    }
    last_cm[id] = cm;
    if (zone_cnt[id] >= CONFIRM_COUNT) zone_ok[id] = z;      /* enough readings in a row: confirmed */
}

static void record_miss(uint32_t id)
{
    zone_raw[id] = ZONE_UNKNOWN;                             /* a miss breaks the run of readings */
    zone_cnt[id] = 0u;
    if (miss_count[id] < 255u) miss_count[id]++;
    if (miss_count[id] >= SENSOR_FAULT_COUNT) {
        sensor_fault[id] = 1u;
        zone_ok[id]      = ZONE_UNKNOWN;
    }
}

/* Main loop: collect finished echoes and echoes that never came. */
static void ultrasonic_service(void)
{
    uint32_t i, elapsed;
    uint32_t cm = 0u;
    uint8_t  event;                                          /* 0 nothing, 1 reading, 2 missed */

    for (i = 0; i < NUM_SENSORS; i++) {
        event = 0u;

        __disable_irq();                                     /* keep the echo ISR out while we look */
        if (echo_new[i]) {
            echo_new[i] = 0u;
            cm    = echo_cm[i];
            event = 1u;
        } else if (echo_state[i] != ECHO_IDLE) {
            elapsed = ms_ticks - trig_ms[i];
            if (echo_state[i] == ECHO_WAIT_RISE && elapsed >= RISE_TIMEOUT_MS) {
                echo_state[i] = ECHO_IDLE;                   /* ECHO never went high */
                event = 2u;
            } else if (echo_state[i] == ECHO_WAIT_FALL && elapsed >= RANGE_TIMEOUT_MS) {
                echo_state[i] = ECHO_IDLE;                   /* long pulse: nothing in range */
                cm    = US_MAX_CM;
                event = 1u;
            }
        }
        __enable_irq();

        if (event == 1u)      accept_reading(i, cm);
        else if (event == 2u) record_miss(i);
    }
}

/*--------------------------------------------------------------------------
 *  Motors: TWO stepper motors, one on each L298N board (same pins and the
 *  same 4-step sequence as the motor test).
 *    Left  board : ENA PTC8, ENB PTC9;  IN1 PTB2, IN2 PTB3, IN3 PTB10, IN4 PTB11
 *    Right board : ENA PTC1, ENB PTC2;  IN1 PTC0, IN2 PTC7, IN3 PTC5,  IN4 PTC3
 *  PIT1 interrupts STEP_TICK_HZ times a second; every tick each motor adds
 *  its step rate to an accumulator and takes one step when it rolls over, so
 *  the step rate is exact whatever the main loop is doing.
 *------------------------------------------------------------------------*/
static const uint8_t step_seq[4] = { 0x5u, 0x6u, 0xAu, 0x9u };   /* bit0 = IN1 ... bit3 = IN4 */

static void stepper_define(stepper_t *m, volatile uint32_t *in_psor, volatile uint32_t *in_pcor,
                           uint32_t in1, uint32_t in2, uint32_t in3, uint32_t in4, uint32_t en_mask)
{
    uint32_t pin[4], p, k;

    pin[0] = in1; pin[1] = in2; pin[2] = in3; pin[3] = in4;
    m->in_psor = in_psor;
    m->in_pcor = in_pcor;
    m->en_psor = &GPIOC_PSOR;
    m->en_pcor = &GPIOC_PCOR;
    m->en_mask = en_mask;
    m->all_in  = in1 | in2 | in3 | in4;
    for (p = 0; p < 4u; p++) {
        m->set_mask[p] = 0u;
        m->clr_mask[p] = 0u;
        for (k = 0; k < 4u; k++) {
            if (step_seq[p] & (1u << k)) m->set_mask[p] |= pin[k];
            else                         m->clr_mask[p] |= pin[k];
        }
    }
    m->cmd = 0;
    m->rate = 0u;
    m->dir = 1;
    m->acc = 0u;
    m->phase = 0u;
    m->energized = 0u;
}

static void stepper_apply(const stepper_t *m)                /* put the current step on the IN pins */
{
    *m->in_pcor = m->clr_mask[m->phase];                     /* lines that go low first */
    *m->in_psor = m->set_mask[m->phase];
}

static void stepper_release(stepper_t *m)                    /* coils off */
{
    *m->en_pcor = m->en_mask;                                /* ENA, ENB low */
    *m->in_pcor = m->all_in;                                 /* IN1..IN4 low */
    m->energized = 0u;
}

static void stepper_tick(stepper_t *m)                       /* PIT1 interrupt, STEP_TICK_HZ times a second */
{
    uint32_t rate = m->rate;

    if (rate == 0u) {                                        /* stopped */
        m->acc = 0u;
        if (STOP_RELEASE_COILS && m->energized) stepper_release(m);
        return;
    }
    if (!m->energized) {                                     /* starting: enable the bridges, show the step we are on */
        stepper_apply(m);
        *m->en_psor = m->en_mask;
        m->energized = 1u;
    }
    m->acc += rate;
    if (m->acc >= STEP_TICK_HZ) {
        m->acc -= STEP_TICK_HZ;
        m->phase = (uint8_t)((m->phase + m->dir) & 3);       /* forward 0->1->2->3, backward 3->2->1->0 */
        stepper_apply(m);
    }
}

static void stepper_ramp(stepper_t *m)                       /* once a millisecond */
{
    int32_t  cmd  = m->cmd;
    uint32_t want = (uint32_t)((cmd < 0) ? -cmd : cmd);
    int8_t   wdir = (int8_t)((cmd < 0) ? -1 : 1);
    uint32_t rate = m->rate;

    if (want == 0u) {                                        /* stop at once */
        rate = 0u;
    } else {
        if (rate != 0u && wdir != m->dir) {                  /* reversing: come to a stop first ... */
            m->rate = 0u;
            rate = 0u;
        }
        if (rate == 0u) {                                    /* ... then start in the wanted direction */
            m->dir = wdir;
            rate = (want < START_RATE_SPS) ? want : START_RATE_SPS;
        } else if (rate > want) {
            rate = want;                                     /* slow down at once */
        } else if (rate < want) {
            rate += ACCEL_SPS_PER_MS;                        /* speed up gradually */
            if (rate > want) rate = want;
        }
    }
    m->rate = rate;
}

static void steppers_ramp_1ms(void)
{
    stepper_ramp(&left_step);
    stepper_ramp(&right_step);
}

void PIT1_IRQHandler(void)
{
    PIT_TFLG1 = PIT_TFLG_TIF_MASK;                           /* clear the interrupt flag */
    stepper_tick(&left_step);
    stepper_tick(&right_step);
}

static void motors_init(void)
{
    SIM_SCGC5 |= SIM_SCGC5_PORTB_MASK | SIM_SCGC5_PORTC_MASK;

    /* IN pins and enable pins: plain GPIO outputs (as in the motor test) */
    PORTB_PCR2  = PORT_PCR_MUX(1);                           /* PTB2  = left  IN1 */
    PORTB_PCR3  = PORT_PCR_MUX(1);                           /* PTB3  = left  IN2 */
    PORTB_PCR10 = PORT_PCR_MUX(1);                           /* PTB10 = left  IN3 */
    PORTB_PCR11 = PORT_PCR_MUX(1);                           /* PTB11 = left  IN4 */
    PORTC_PCR8  = PORT_PCR_MUX(1);                           /* PTC8  = left  ENA */
    PORTC_PCR9  = PORT_PCR_MUX(1);                           /* PTC9  = left  ENB */
    PORTC_PCR0  = PORT_PCR_MUX(1);                           /* PTC0  = right IN1 */
    PORTC_PCR7  = PORT_PCR_MUX(1);                           /* PTC7  = right IN2 */
    PORTC_PCR5  = PORT_PCR_MUX(1);                           /* PTC5  = right IN3 */
    PORTC_PCR3  = PORT_PCR_MUX(1);                           /* PTC3  = right IN4 */
    PORTC_PCR1  = PORT_PCR_MUX(1);                           /* PTC1  = right ENA */
    PORTC_PCR2  = PORT_PCR_MUX(1);                           /* PTC2  = right ENB */

    GPIOB_PCOR  = LB_IN_MASK;                                /* everything off: motors released */
    GPIOC_PCOR  = RB_IN_MASK | LEFT_EN_MASK | RIGHT_EN_MASK;
    GPIOB_PDDR |= LB_IN_MASK;                                /* all outputs */
    GPIOC_PDDR |= RB_IN_MASK | LEFT_EN_MASK | RIGHT_EN_MASK;

    stepper_define(&left_step,  &GPIOB_PSOR, &GPIOB_PCOR, LB_IN1_BIT, LB_IN2_BIT, LB_IN3_BIT, LB_IN4_BIT, LEFT_EN_MASK);
    stepper_define(&right_step, &GPIOC_PSOR, &GPIOC_PCOR, RB_IN1_BIT, RB_IN2_BIT, RB_IN3_BIT, RB_IN4_BIT, RIGHT_EN_MASK);
}

static void stepper_timer_init(void)                         /* PIT1 = step timer (PIT module is on since tick_init) */
{
    PIT_LDVAL1 = bus_hz / STEP_TICK_HZ - 1u;
    PIT_TFLG1  = PIT_TFLG_TIF_MASK;
    PIT_TCTRL1 = PIT_TCTRL_TIE_MASK | PIT_TCTRL_TEN_MASK;    /* run, interrupt on */
    NVIC_SetPriority(PIT1_IRQn, 2);                          /* echo edges (1) beat the steps */
    NVIC_EnableIRQ(PIT1_IRQn);
}

static int32_t speed_to_rate(int speed)                      /* -100..+100 % -> signed steps per second */
{
    if (speed >  100) speed =  100;
    if (speed < -100) speed = -100;
    return (int32_t)speed * (int32_t)MAX_STEP_RATE_SPS / 100;
}

/* % of the maximum step rate for each SIDE of the rover: + = that side's wheels roll forward
   (right side clockwise, left side counter-clockwise, seen from outside), - = backward.
   The INVERT flags make up for the mirrored motor mounting. */
static void drive(int left_speed, int right_speed)
{
    cmd_left  = left_speed;
    cmd_right = right_speed;
    left_step.cmd  = speed_to_rate(LEFT_MOTOR_INVERT  ? -left_speed  : left_speed);
    right_step.cmd = speed_to_rate(RIGHT_MOTOR_INVERT ? -right_speed : right_speed);
}

/*--------------------------------------------------------------------------
 *  TCS34725 colour sensor on I2C1 (PTC10 = SCL, PTC11 = SDA), polled
 *  (same driver as the RGB sensor test)
 *------------------------------------------------------------------------*/
#if USE_RGB

#define TCS_CMD           0x80u         /* command bit                       */
#define TCS_AUTOINC       0x20u         /* auto-increment (read several bytes) */
#define TCS_ENABLE        0x00u
#define TCS_ATIME         0x01u
#define TCS_CONTROL       0x0Fu
#define TCS_ID            0x12u
#define TCS_CDATAL        0x14u         /* C, R, G, B: 2 bytes each, low byte first */
#define SCL_BIT           (1u << 10)    /* PTC10 */
#define RGB_RETRY_POLLS   10u           /* sensor lost: look for it once a second (10 polls) */

static uint8_t tcs_id;                  /* value read from the ID register              */
static uint8_t rgb_started;             /* 1 = sensor answered and was started          */
static uint8_t rgb_retry;               /* polls to wait before searching for it again  */
static uint8_t rgb_zero_count;          /* all-zero polls in a row                      */

static void i2c_bus_clear(void)
{
    /* A slave that was interrupted in the middle of a byte (for example by a
       reset or a re-flash) can hold SDA low.  Nine clock pulses on SCL let it
       finish the byte and let go.  SCL is only ever driven here (open drain),
       so Port C stays an output port. */
    uint32_t i;

    PORTC_PCR10 = PORT_PCR_MUX(1) | PORT_PCR_ODE_MASK | PORT_PCR_PE(1) | PORT_PCR_PS(1);
    GPIOC_PSOR  = SCL_BIT;                                   /* released (high) */
    GPIOC_PDDR |= SCL_BIT;
    delay_us(10);
    for (i = 0; i < 9u; i++) {
        GPIOC_PCOR = SCL_BIT;
        delay_us(10);
        GPIOC_PSOR = SCL_BIT;
        delay_us(10);
    }
}

static void i2c_init(void)
{
    static const uint16_t div_tab[64] = {                    /* SCL divider for each ICR value (MULT = 0) */
          20,   22,   24,   26,   28,   30,   34,   40,   28,   32,   36,   40,   44,   48,   56,   68,
          48,   56,   64,   72,   80,   88,  104,  128,   80,   96,  112,  128,  144,  160,  192,  240,
         160,  192,  224,  256,  288,  320,  384,  480,  320,  384,  448,  512,  576,  640,  768,  960,
         640,  768,  896, 1024, 1152, 1280, 1536, 1920, 1280, 1536, 1792, 2048, 2304, 2560, 3072, 3840 };
    uint32_t want = bus_hz / I2C_HZ;
    uint32_t i, best = 63u, best_div = 0xFFFFu;

    for (i = 0; i < 64u; i++) {                              /* smallest divider that is not faster than 100 kHz */
        if (div_tab[i] >= want && div_tab[i] < best_div) { best_div = div_tab[i]; best = i; }
    }

    SIM_SCGC4 |= SIM_SCGC4_I2C1_MASK;                        /* clock for I2C1 */
    SIM_SCGC5 |= SIM_SCGC5_PORTC_MASK;
    i2c_bus_clear();
    PORTC_PCR10 = PORT_PCR_MUX(2) | PORT_PCR_ODE_MASK | PORT_PCR_PE(1) | PORT_PCR_PS(1);   /* SCL */
    PORTC_PCR11 = PORT_PCR_MUX(2) | PORT_PCR_ODE_MASK | PORT_PCR_PE(1) | PORT_PCR_PS(1);   /* SDA */
    I2C1_C1 = 0;
    I2C1_F  = (uint8_t)best;
    I2C1_C1 = I2C_C1_IICEN_MASK;                             /* module on */
}

static int i2c_wait_done(void)                               /* 0 = byte done, -1 = timeout */
{
    uint32_t t0 = ms_ticks;
    while (!(I2C1_S & I2C_S_IICIF_MASK)) {
        if ((ms_ticks - t0) > I2C_TIMEOUT_MS) return -1;
    }
    I2C1_S = I2C_S_IICIF_MASK;                               /* write 1 to clear */
    return 0;
}

static void i2c_stop(void)
{
    I2C1_C1 &= (uint8_t)~(I2C_C1_MST_MASK | I2C_C1_TX_MASK | I2C_C1_TXAK_MASK);
}

static void i2c_recover(void)                                /* after a NACK or timeout */
{
    i2c_stop();
    I2C1_C1 = 0;
    I2C1_S  = I2C_S_IICIF_MASK | I2C_S_ARBL_MASK;
    I2C1_C1 = I2C_C1_IICEN_MASK;
}

static int i2c_write_byte(uint8_t b)                         /* 0 = ACK, -1 = NACK or timeout */
{
    I2C1_D = b;
    if (i2c_wait_done() != 0) return -1;
    if (I2C1_S & I2C_S_RXAK_MASK) return -1;
    return 0;
}

static int i2c_start(uint8_t addr_rw)
{
    uint32_t t0 = ms_ticks;
    while (I2C1_S & I2C_S_BUSY_MASK) {                       /* wait for a free bus */
        if ((ms_ticks - t0) > I2C_TIMEOUT_MS) return -1;
    }
    I2C1_C1 |= I2C_C1_TX_MASK;
    I2C1_C1 |= I2C_C1_MST_MASK;                              /* START */
    return i2c_write_byte(addr_rw);
}

static int tcs_write(uint8_t reg, uint8_t val)
{
    if (i2c_start((uint8_t)(TCS_ADDR << 1)) != 0)        { i2c_recover(); return -1; }
    if (i2c_write_byte((uint8_t)(TCS_CMD | reg)) != 0)   { i2c_recover(); return -1; }
    if (i2c_write_byte(val) != 0)                        { i2c_recover(); return -1; }
    i2c_stop();
    return 0;
}

static int tcs_read(uint8_t reg, uint8_t *buf, uint8_t n)
{
    uint8_t i;
    uint8_t dummy;

    if (i2c_start((uint8_t)(TCS_ADDR << 1)) != 0)                        { i2c_recover(); return -1; }
    if (i2c_write_byte((uint8_t)(TCS_CMD | TCS_AUTOINC | reg)) != 0)     { i2c_recover(); return -1; }
    I2C1_C1 |= I2C_C1_RSTA_MASK;                                         /* repeated START */
    if (i2c_write_byte((uint8_t)((TCS_ADDR << 1) | 1u)) != 0)            { i2c_recover(); return -1; }

    I2C1_C1 &= (uint8_t)~I2C_C1_TX_MASK;                                 /* receive mode */
    if (n == 1u) I2C1_C1 |= I2C_C1_TXAK_MASK;                            /* one byte only: NACK it */
    else         I2C1_C1 &= (uint8_t)~I2C_C1_TXAK_MASK;
    dummy = I2C1_D;                                                      /* starts the first byte */
    (void)dummy;

    for (i = 0; i < n; i++) {
        if (i2c_wait_done() != 0) { i2c_recover(); return -1; }
        if ((uint8_t)(i + 2u) == n) I2C1_C1 |= I2C_C1_TXAK_MASK;         /* NACK the last byte */
        if ((uint8_t)(i + 1u) == n) i2c_stop();                          /* STOP before reading the last byte */
        buf[i] = I2C1_D;
    }
    return 0;
}

static int tcs_start(void)               /* 0 = started, -1 = no answer, -2 = wrong chip */
{
    if (tcs_read(TCS_ID, &tcs_id, 1u) != 0) return -1;
    if (tcs_id != 0x44u && tcs_id != 0x4Du) return -2;       /* TCS34725 / TCS34727 */
    if (tcs_write(TCS_ATIME, TCS_ATIME_VAL) != 0) return -1;
    if (tcs_write(TCS_CONTROL, TCS_GAIN_VAL) != 0) return -1;
    if (tcs_write(TCS_ENABLE, 0x01u) != 0) return -1;        /* power on */
    delay_ms(3);                                             /* >= 2.4 ms warm-up */
    if (tcs_write(TCS_ENABLE, 0x03u) != 0) return -1;        /* power on + RGBC enable */
    return 0;
}

static color_t classify_color(uint32_t c, uint32_t r, uint32_t g, uint32_t b)
{
    if (c < COLOR_MIN_CLEAR) return COLOR_OTHER;
    if (r * 100u > COLOR_DOMINANCE * g && r * 100u > COLOR_DOMINANCE * b) return COLOR_RED;
    if (g * 100u > COLOR_DOMINANCE * r && g * 100u > COLOR_DOMINANCE * b) return COLOR_GREEN;
    return COLOR_OTHER;
}

static void rgb_set_fault(void)                              /* halts the rover, search again in a second */
{
    rgb_fault   = 1u;
    rgb_started = 0u;
    rgb_retry   = RGB_RETRY_POLLS;
    rgb_color   = COLOR_OTHER;                               /* nothing valid to show: Other, 000,000,000 */
    rgb_c = rgb_r = rgb_g = rgb_b = 0u;
}

/* Main loop, every 100 ms. */
static void rgb_poll(void)
{
    uint8_t d[8];
    color_t col;

    if (!rgb_started) {                                      /* not running: search again once a second */
        if (rgb_retry > 0u) { rgb_retry--; return; }
        i2c_init();                                          /* frees a stuck bus */
        if (tcs_start() != 0) { rgb_retry = RGB_RETRY_POLLS; return; }
        rgb_started = 1u;                                    /* first data is ready one integration time later */
        return;
    }

    if (tcs_read(TCS_CDATAL, d, 8u) != 0) {                  /* NACK or timeout: sensor lost */
        rgb_set_fault();
        return;
    }
    rgb_c = (uint16_t)(d[0] | (d[1] << 8));
    rgb_r = (uint16_t)(d[2] | (d[3] << 8));
    rgb_g = (uint16_t)(d[4] | (d[5] << 8));
    rgb_b = (uint16_t)(d[6] | (d[7] << 8));

    if (rgb_c == 0u && rgb_r == 0u && rgb_g == 0u && rgb_b == 0u) {
        if (++rgb_zero_count >= RGB_ZERO_LIMIT) {            /* all zero 3 polls in a row: sensor lost */
            rgb_zero_count = 0u;
            rgb_set_fault();                                 /* start it again (it may have lost power) */
        }
        return;
    }
    rgb_zero_count = 0u;

    if (rgb_fault) {                                         /* sensor is back */
        rgb_fault = 0u;
        go_state  = 0u;                                      /* ...but wait for a green before moving */
    }

    col = classify_color(rgb_c, rgb_r, rgb_g, rgb_b);
    rgb_color = col;                                         /* shown on the UART */
    if (col == COLOR_GREEN)    go_state = 1u;                /* green = GO                  */
    else if (col == COLOR_RED) go_state = 0u;                /* red = STOP until green again */
    /* any other colour keeps the previous state */
}

#endif /* USE_RGB */

/*--------------------------------------------------------------------------
 *  Navigation control, every 50 ms (dt = 0.05 s).  Follows the Control
 *  Flowchart: front < 25 cm = HALT, side < 15 cm = turn away then cruise,
 *  both sides < 15 cm = HALT, red = HALT, green = go, other = keep state.
 *------------------------------------------------------------------------*/
static void nav_set(nav_state_t s, uint32_t now)
{
    if (s != nav_state) {
        nav_state = s;
        nav_t0    = now;                                     /* time the state was entered */
    }
}

static void halt_now(uint32_t now)
{
    nav_set(NAV_HALT, now);
    drive(0, 0);
}

static void cruise_drive(void)                   /* straight at CRUISE_SPEED */
{
    int left  = CRUISE_SPEED;
    int right = CRUISE_SPEED;

    /* A side sensor that has failed counts as blocked on that side: arc away from it.
       (Both sides failed never gets here: that is a HALT.) */
    if (sensor_fault[SENSOR_LEFT])       right = BLIND_ARC_SPEED;   /* left unseen:  right wheel slower -> bend right */
    else if (sensor_fault[SENSOR_RIGHT]) left  = BLIND_ARC_SPEED;   /* right unseen: left wheel slower  -> bend left  */
    drive(left, right);
}

static void navigation_control(void)
{
    uint32_t    now = ms_ticks;
    uint8_t     fz  = zone_ok[SENSOR_FRONT];
    uint8_t     lz  = zone_ok[SENSOR_LEFT];
    uint8_t     rz  = zone_ok[SENSOR_RIGHT];
    uint8_t     left_blind  = sensor_fault[SENSOR_LEFT];
    uint8_t     right_blind = sensor_fault[SENSOR_RIGHT];
    uint8_t     left_close, right_close;
    nav_state_t want;

    /* 1. Failures: safe halt */
    if (rgb_fault || sensor_fault[SENSOR_FRONT] || (left_blind && right_blind)) {
        halt_now(now);
        return;
    }

    /* 2. Start-up delay, and wait until every working sensor has a confirmed zone */
    if (now < START_DELAY_MS || fz == ZONE_UNKNOWN ||
        (lz == ZONE_UNKNOWN && !left_blind) ||
        (rz == ZONE_UNKNOWN && !right_blind)) {
        halt_now(now);
        return;
    }

    /* 3. RGB: red = HALT until green again (green = go, other colours keep the state) */
    if (!go_state) {
        halt_now(now);
        return;
    }

    /* 4. Ultrasonic rules.  Only CONFIRMED zones are used here. */

    /* Front: closer than 25 cm = HALT, and stay halted until the front is clear (>= 35 cm). */
    if (fz == FZ_STOP)       front_hold = 1u;
    else if (fz == FZ_CLEAR) front_hold = 0u;
    /* FZ_MID (25..35 cm): keep whatever it was */

    /* A side that cannot be seen counts as blocked when deciding whether both sides are blocked. */
    left_close  = (uint8_t)(left_blind  || lz == SZ_CLOSE);
    right_close = (uint8_t)(right_blind || rz == SZ_CLOSE);

    if (front_hold)                                  want = NAV_HALT;        /* front < 25 cm              */
    else if (left_close && right_close)              want = NAV_HALT;        /* both sides < 15 cm         */
    else if (right_close && !right_blind)            want = NAV_TURN_LEFT;   /* right < 15 cm: turn left   */
    else if (left_close  && !left_blind)             want = NAV_TURN_RIGHT;  /* left  < 15 cm: turn right  */
    else                                             want = NAV_CRUISE;      /* ... then cruise            */

    /* A turn lasts at least TURN_MIN_MS, so it is a real turn and not a twitch.
       (A halt is never delayed.) */
    if (want == NAV_CRUISE &&
        (nav_state == NAV_TURN_LEFT || nav_state == NAV_TURN_RIGHT) &&
        (now - nav_t0) < TURN_MIN_MS) {
        want = nav_state;
    }
    nav_set(want, now);

    /* 5. Motor outputs for the state we are in:  drive(left %, right %), + = wheel rolls forward */
    switch (nav_state) {
    case NAV_CRUISE:     cruise_drive();                                  break;
    case NAV_TURN_LEFT:  drive(TURN_INNER_SPEED, TURN_OUTER_SPEED);       break;  /* left wheel back, right forward */
    case NAV_TURN_RIGHT: drive(TURN_OUTER_SPEED, TURN_INNER_SPEED);       break;  /* left wheel forward, right back */
    default:             drive(0, 0);                                     break;  /* NAV_HALT */
    }
}

/*--------------------------------------------------------------------------
 *  UART serial monitor (every 100 ms) and fault alerts
 *    Cruise      F=045 L=102 R=023 Color=Green RGB=030,200,020
 *------------------------------------------------------------------------*/
static const char * const nav_name[]   = { "HALT", "Cruise", "Turn_Left", "Turn_Right" };
static const char * const color_name[] = { "Other", "Red", "Green" };

static uint32_t norm8(uint32_t x, uint32_t c)                /* colour channel as 0..255 of the clear channel */
{
    if (c == 0u) return 0u;
    x = x * 255u / c;
    return (x > 255u) ? 255u : x;
}

static void uart_report(void)
{
    uint32_t i;

    uart_puts_pad(nav_name[nav_state], 11u);                 /* Cruise / Turn_Left / Turn_Right / HALT */
    for (i = 0; i < NUM_SENSORS; i++) {                      /* F=  L=  R=  in cm */
        uart_putc(sensors[i].label);
        uart_putc('=');
        uart_put_u(dist_cm[i], 3);
        uart_putc(' ');
    }
    uart_puts("Color=");
    uart_puts_pad(color_name[rgb_color], 5u);                /* Red / Green / Other */
    uart_puts(" RGB=");
    uart_put_u(norm8(rgb_r, rgb_c), 3);
    uart_putc(',');
    uart_put_u(norm8(rgb_g, rgb_c), 3);
    uart_putc(',');
    uart_put_u(norm8(rgb_b, rgb_c), 3);
    uart_puts("\r\n");
}

static void report_faults(void)                              /* one line when a fault appears or clears */
{
    static const char * const name[4] = { "RGB sensor", "Front sensor", "Left sensor", "Right sensor" };
    static uint8_t prev;
    uint8_t now, diff, k;

    now = (uint8_t)((rgb_fault ? 1u : 0u) |
                    ((sensor_fault[SENSOR_FRONT] ? 1u : 0u) << 1) |
                    ((sensor_fault[SENSOR_LEFT]  ? 1u : 0u) << 2) |
                    ((sensor_fault[SENSOR_RIGHT] ? 1u : 0u) << 3));
    diff = (uint8_t)(now ^ prev);
    if (diff == 0u) return;

    for (k = 0; k < 4u; k++) {
        if (diff & (1u << k)) {
            uart_puts((now & (1u << k)) ? "!! " : "OK ");
            uart_puts(name[k]);
            uart_puts((now & (1u << k)) ? " FAULT\r\n" : " recovered\r\n");
        }
    }
    prev = now;
}

/*--------------------------------------------------------------------------
 *  main
 *------------------------------------------------------------------------*/
int main(void)
{
    uint32_t i;

    clocks_init();
    motors_init();                                           /* first, so the wheels are off from the start */
    ftm1_init();
    gpio_init();
    sensors_init();
    uart_init();
    uart_puts("\r\nAuto RG Rover - final project code\r\n");
    uart_puts("  F: TRIG PTB18, ECHO PTD0   L: TRIG PTB19, ECHO PTD1   R: TRIG PTB9, ECHO PTD2\r\n");
    uart_puts("  State (Cruise/Turn_Left/Turn_Right/HALT)  F L R = cm  Color (Red/Green/Other)  RGB 0..255\r\n");

    tick_init();                                             /* 1 ms tick starts the whole schedule */
    stepper_timer_init();                                    /* step timer: the motors can run now */
    __enable_irq();

#if WHEEL_DIR_TEST
    uart_puts("WHEEL TEST: RIGHT wheel alone - must turn CLOCKWISE seen from outside\r\n");
    drive(0, CRUISE_SPEED);
    delay_ms(3000u);
    drive(0, 0);
    delay_ms(1000u);
    uart_puts("WHEEL TEST: LEFT wheel alone - must turn COUNTER-CLOCKWISE seen from outside\r\n");
    drive(CRUISE_SPEED, 0);
    delay_ms(3000u);
    drive(0, 0);
    uart_puts("WHEEL TEST done - set WHEEL_DIR_TEST back to 0 when the wheels are right\r\n");
#endif

#if USE_RGB
    i2c_init();
    if (tcs_start() == 0) rgb_started = 1u;
    else                  rgb_set_fault();                   /* no colour sensor: halt, keep searching */
#endif

    while (1) {
        /* Ultrasonic TRIG: one sensor at a time, staggered by the tick */
        if (flag_us) {
            for (i = 0; i < NUM_SENSORS; i++) {
                if (flag_us & (1u << i)) {
                    __disable_irq();
                    flag_us &= (uint8_t)~(1u << i);
                    __enable_irq();
                    sensor_trigger(i);
                }
            }
        }

        ultrasonic_service();                                /* finished echoes and missed echoes */

        if (flag_ctrl) { flag_ctrl = 0u; navigation_control(); }
#if USE_RGB
        if (flag_rgb)  { flag_rgb  = 0u; rgb_poll(); }
#endif
        if (flag_uart) { flag_uart = 0u; uart_report(); }

        report_faults();
    }
}
