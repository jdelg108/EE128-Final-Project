//EE 128 Team 7 - Auto RG Rover Final Project
#include <stdint.h>
#include "fsl_device_registers.h"

/* Declared in system_MK64F12.h; repeated here so the file stands alone. */
extern uint32_t SystemCoreClock;
extern void SystemCoreClockUpdate(void);

//Settings
#define USE_RGB            1  /*0 = no TCS34725 connected: skip it, the rover stays in GO*/

/*WHEEL DIRECTION CHECK - do this once, with the rover lifted off the table.
  Set to 1, flash, and watch the wheels from OUTSIDE the rover:
      3 s  RIGHT wheel alone: must turn CLOCKWISE
      3 s  LEFT  wheel alone: must turn COUNTER-CLOCKWISE
  A wheel that turns the wrong way: flip its *_MOTOR_INVERT below.
  Then set this back to 0.*/
#define WHEEL_DIR_TEST     0

//Pins
//Ultrasonic sensors (0 = front, 1 = left, 2 = right): TRIG outputs on Port B, ECHO inputs on Port D
//  Front: TRIG PTB18, ECHO PTD0    Left: TRIG PTB19, ECHO PTD1    Right: TRIG PTB9, ECHO PTD2
//Left L298N:  IN1-IN4 = PTB2, PTB3, PTB10, PTB11    ENA/ENB = PTC8, PTC9
//Right L298N: IN1-IN4 = PTC0, PTC7, PTC5, PTC3      ENA/ENB = PTC1, PTC2
//TCS34725 (I2C1): SCL PTC10, SDA PTC11        UART0: RX PTB16, TX PTB17
const int trig_bit[3] = {1 << 18, 1 << 19, 1 << 9};  /*TRIG pins on Port B*/
#define LEFT_IN    ((1 << 2) | (1 << 3) | (1 << 10) | (1 << 11))  /*PTB2, PTB3, PTB10, PTB11*/
#define RIGHT_IN   ((1 << 0) | (1 << 7) | (1 << 5) | (1 << 3))    /*PTC0, PTC7, PTC5, PTC3*/
#define LEFT_EN    ((1 << 8) | (1 << 9))                          /*ENA PTC8, ENB PTC9*/
#define RIGHT_EN   ((1 << 1) | (1 << 2))                          /*ENA PTC1, ENB PTC2*/

//Clearances (cm) - from the Control Flowchart
#define FRONT_STOP_CM      25  /*front closer than this: HALT*/
#define FRONT_CLEAR_CM     35  /*resume once the front is this clear (set equal to FRONT_STOP_CM for no hysteresis)*/
#define SIDE_MIN_CM        15  /*side closer than this: turn away from it*/
#define US_MAX_CM          400 /*HC-SR04 range*/

//Decision filter
#define CONFIRM_COUNT      2   /*readings in a row in the same zone before the motors react*/
#define READING_AGREE_CM   5   /*obstacle readings must be within this many cm of each other*/
#define SENSOR_FAULT_COUNT 2   /*echoes missed in a row before a sensor counts as failed*/

//Motion: stepper motors. Speed = steps per second, direction = order of the 4-step sequence
#define STEP_TICK_HZ       10000  /*step timer (PIT1) interrupt rate*/
#define MAX_STEP_RATE_SPS  400    /*100 % speed = this many full steps per second (too fast and a motor buzzes: lower it)*/
#define START_RATE_SPS     100    /*a stopped motor starts at this rate (or less)...*/
#define ACCEL_SPS_PER_MS   1      /*...and speeds up by this much every millisecond*/
#define STOP_RELEASE_COILS 1      /*1 = coils off (ENA/ENB low) when stopped, 0 = keep holding*/

/*Both motors run the step sequence the same way for "forward", so while the rover cruises the two
  motors spin in the same direction. In a turn the inside wheel runs backwards, so then they spin in
  opposite directions.
  Forward = right wheels clockwise, left wheels counter-clockwise, seen from outside.
  If the wheels are wrong, use WHEEL_DIR_TEST above:
    both wheels wrong -> flip BOTH flags (the rover drives backwards)
    one wheel wrong   -> flip only that wheel's flag (the rover spins on the spot)*/
#define LEFT_MOTOR_INVERT  0   /*1 = left motor runs the sequence backwards for "forward"*/
#define RIGHT_MOTOR_INVERT 0   /*1 = right motor runs the sequence backwards for "forward"*/

#define CRUISE_SPEED       60    /*% of max step rate, driving straight*/
#define TURN_OUTER_SPEED   55    /*% of max step rate, wheel on the outside of a turn*/
#define TURN_INNER_SPEED   (-55) /*% wheel on the inside of a turn: -55 = pivot in place, 0 = pivot on that wheel, +20 = gentle arc*/
#define BLIND_ARC_SPEED    30    /*% of the slower wheel when a side sensor has failed: cruises in an arc away from it*/
#define TURN_MIN_MS        300   /*a turn lasts at least this long, even if the side clears sooner*/
#define START_DELAY_MS     3000  /*wheels stay off this long after reset*/

//Schedule (1 ms tick)
#define US_PHASE_LEFT      17    /*front TRIG at 0 ms, left at 17 ms, right at 33 ms of every 50 ms (20 Hz each)*/
#define US_PHASE_RIGHT     33
#define CTRL_PHASE_MS      4     /*navigation runs 4 ms after the front TRIG (every 50 ms)*/
#define RGB_PHASE_MS       24    /*color sensor every 100 ms*/
#define UART_PHASE_MS      57    /*serial output every 100 ms*/

//Echo timing
#define RISE_TIMEOUT_MS    10    /*ECHO never went high: no echo (sensor/wiring fault)*/
#define RANGE_TIMEOUT_MS   24    /*ECHO still high after 24 ms: nothing within 400 cm*/

//TCS34725
#define I2C_TIMEOUT_MS     3
#define TCS_ADDR           0x29
#define TCS_ATIME_VAL      0xEB  /*50.4 ms integration (faster than the 100 ms poll)*/
#define TCS_GAIN_VAL       0x01  /*4x gain*/
#define RGB_RETRY_POLLS    10    /*sensor lost: look for it once a second (10 polls)*/
#define RGB_ZERO_LIMIT     3     /*all-zero polls in a row = sensor lost*/
#define COLOR_MIN_CLEAR    100   /*clear-channel counts below this: too dark, color = other*/
#define COLOR_DOMINANCE    140   /*% the winning color must beat both others by*/

//Names for the numbers used below
#define ECHO_IDLE       0
#define ECHO_WAIT_RISE  1
#define ECHO_WAIT_FALL  2

#define ZONE_UNKNOWN   -1
#define ZONE_OBSTACLE   0  /*front closer than 25 cm / side closer than 15 cm*/
#define ZONE_MID        1  /*front between 25 and 35 cm*/
#define ZONE_CLEAR      2  /*front 35 cm or more / side 15 cm or more*/

#define NAV_HALT        0  /*start-up, red color and faults are all HALT*/
#define NAV_CRUISE      1
#define NAV_TURN_LEFT   2
#define NAV_TURN_RIGHT  3

#define COLOR_OTHER     0
#define COLOR_RED       1
#define COLOR_GREEN     2

const char *nav_name[4]   = {"HALT", "Cruise", "Turn_Left", "Turn_Right"};
const char *color_name[3] = {"Other", "Red", "Green"};

//Global variables
uint32_t core_hz, bus_hz;
unsigned int ftm_hz;            /*FTM1 counter frequency (bus clock / 64)*/
unsigned int ticks_per_100cm;   /*FTM1 ticks of echo per 100 cm (58 us per cm)*/
unsigned int trig_ticks;        /*FTM1 ticks of the 10 us TRIG pulse*/

volatile unsigned int ms_ticks; /*milliseconds since start (PIT0)*/
volatile int flag_us;           /*bit 0/1/2: time to send the front/left/right TRIG*/
volatile int flag_ctrl, flag_rgb, flag_uart;

//Echo capture (PORTD interrupt)
volatile int echo_state[3];
volatile unsigned int echo_t0[3];
volatile int echo_cm[3];
volatile int echo_new[3];
volatile unsigned int trig_ms[3];

//Readings and zones
volatile int dist_cm[3];        /*last reading in cm: [0] front [1] left [2] right*/
int last_cm[3];                 /*the reading before that (agreement check)*/
int zone_now[3];                /*zone of the latest reading*/
int zone_count[3];              /*readings in a row in that zone*/
int zone_ok[3];                 /*confirmed zone*/
int miss_count[3];
int sensor_fault[3];

//Stepper motors: index 0 = left, 1 = right
volatile int step_cmd[2];       /*commanded speed, steps per second (+ = forward)*/
volatile int step_rate[2];      /*speed right now, steps per second (after the ramp)*/
volatile int step_dir[2];       /*+1 forward, -1 backward*/
int step_acc[2];                /*step-rate accumulator*/
int step_phase[2];              /*0..3, which step of the sequence we are on*/
int step_on[2];                 /*1 = ENA/ENB high, coils driven*/
volatile int cmd_left, cmd_right; /*last wheel commands in %*/

//Navigation
int nav_state = NAV_HALT;
unsigned int nav_t0;            /*ms when the current state started*/
int front_hold;                 /*1 = halted by the front sensor until the front is clear again*/
int go_state = 1;               /*1 = GO, 0 = STOP (red seen)*/

//Color sensor
int rgb_fault, rgb_started, rgb_retry, rgb_zero_count;
int rgb_color = COLOR_OTHER;    /*color seen on the latest poll*/
int rgb_c, rgb_r, rgb_g, rgb_b;
int tcs_id;
int fault_prev;

//Helper Functions
void delayMs(unsigned int ms) {    /*needs the system tick running*/
	unsigned int t0 = ms_ticks;
	while ((ms_ticks - t0) < (ms + 1)) {}
}

void delayTicks(unsigned int ticks) {    /*FTM1 ticks, the counter is 16 bits*/
	unsigned int t0 = FTM1_CNT & 0xFFFF;
	while (((FTM1_CNT - t0) & 0xFFFF) < ticks) {}
}

void delayUs(unsigned int us) {
	delayTicks(us * ftm_hz / 1000000 + 1);
}

//UART
void uartPutc(char c) {
	while (!(UART0_S1 & UART_S1_TDRE_MASK)) {}
	UART0_D = c;
}

void uartPuts(const char *s) {
	while (*s) {
		uartPutc(*s++);
	}
}

void uartPad(const char *s, int width) {    /*text, then spaces up to 'width' columns*/
	int n = 0;
	while (*s) {
		uartPutc(*s++);
		n++;
	}
	while (n < width) {
		uartPutc(' ');
		n++;
	}
}

void uartNum(unsigned int v, int digits) {    /*zero-padded decimal*/
	char buf[10];
	int i = 0;
	while (i < digits) {
		buf[i++] = '0' + (v % 10);
		v /= 10;
	}
	while (i) {
		uartPutc(buf[--i]);
	}
}

//Stepper motors
/*One step of the 4-step sequence (same as the motor test):
    step   IN1 IN2 IN3 IN4
      0     1   0   1   0
      1     0   1   1   0
      2     0   1   0   1
      3     1   0   0   1*/
void motorStep(int m) {
	int step = step_phase[m];

	if (m == 0) {    /*LEFT L298N: IN1 = PTB2, IN2 = PTB3, IN3 = PTB10, IN4 = PTB11*/
		switch (step) {
			case 0:
				GPIOB_PCOR = (1 << 3) | (1 << 11);
				GPIOB_PSOR = (1 << 2) | (1 << 10);
				break;
			case 1:
				GPIOB_PCOR = (1 << 2) | (1 << 11);
				GPIOB_PSOR = (1 << 3) | (1 << 10);
				break;
			case 2:
				GPIOB_PCOR = (1 << 2) | (1 << 10);
				GPIOB_PSOR = (1 << 3) | (1 << 11);
				break;
			case 3:
				GPIOB_PCOR = (1 << 3) | (1 << 10);
				GPIOB_PSOR = (1 << 2) | (1 << 11);
				break;
		}
	}
	else {           /*RIGHT L298N: IN1 = PTC0, IN2 = PTC7, IN3 = PTC5, IN4 = PTC3*/
		switch (step) {
			case 0:
				GPIOC_PCOR = (1 << 7) | (1 << 3);
				GPIOC_PSOR = (1 << 0) | (1 << 5);
				break;
			case 1:
				GPIOC_PCOR = (1 << 0) | (1 << 3);
				GPIOC_PSOR = (1 << 7) | (1 << 5);
				break;
			case 2:
				GPIOC_PCOR = (1 << 0) | (1 << 5);
				GPIOC_PSOR = (1 << 7) | (1 << 3);
				break;
			case 3:
				GPIOC_PCOR = (1 << 7) | (1 << 5);
				GPIOC_PSOR = (1 << 0) | (1 << 3);
				break;
		}
	}
}

void motorEnable(int m) {    /*ENA and ENB high*/
	if (m == 0) {
		GPIOC_PSOR = LEFT_EN;
	}
	else {
		GPIOC_PSOR = RIGHT_EN;
	}
	step_on[m] = 1;
}

void motorRelease(int m) {   /*ENA, ENB and IN1-IN4 low: coils off*/
	if (m == 0) {
		GPIOC_PCOR = LEFT_EN;
		GPIOB_PCOR = LEFT_IN;
	}
	else {
		GPIOC_PCOR = RIGHT_EN | RIGHT_IN;
	}
	step_on[m] = 0;
}

int speedToRate(int speed) {    /*-100..+100 % -> signed steps per second*/
	if (speed > 100) speed = 100;
	if (speed < -100) speed = -100;
	return speed * MAX_STEP_RATE_SPS / 100;
}

/*% of the maximum step rate for each SIDE of the rover: + = that side's wheels roll forward
  (right side clockwise, left side counter-clockwise, seen from outside), - = backward.
  The INVERT flags flip a motor that turns the wrong way.*/
void drive(int left_speed, int right_speed) {
	cmd_left = left_speed;
	cmd_right = right_speed;
	if (LEFT_MOTOR_INVERT) left_speed = -left_speed;
	if (RIGHT_MOTOR_INVERT) right_speed = -right_speed;
	step_cmd[0] = speedToRate(left_speed);
	step_cmd[1] = speedToRate(right_speed);
}

//Interrupts
void PIT0_IRQHandler(void) {    /*1 ms system tick: counts, sets the flags, ramps the motor speed*/
	PIT_TFLG0 = 1;              /*Clear interrupt flag*/
	ms_ticks++;

	int t50 = ms_ticks % 50;    /*time inside the 50 ms ultrasonic cycle*/
	int t100 = ms_ticks % 100;
	if (t50 == 0) flag_us |= 1;                 /*front TRIG*/
	if (t50 == US_PHASE_LEFT) flag_us |= 2;     /*left TRIG*/
	if (t50 == US_PHASE_RIGHT) flag_us |= 4;    /*right TRIG*/
	if (t50 == CTRL_PHASE_MS) flag_ctrl = 1;
	if (t100 == RGB_PHASE_MS) flag_rgb = 1;
	if (t100 == UART_PHASE_MS) flag_uart = 1;

	//Speed ramp: speed up gradually, slow down and stop at once
	for (int m = 0; m < 2; m++) {
		int want = step_cmd[m];
		int wdir = 1;
		int rate = step_rate[m];

		if (want < 0) {
			want = -want;
			wdir = -1;
		}
		if (want == 0) {
			rate = 0;                           /*stop at once*/
		}
		else {
			if (rate != 0 && wdir != step_dir[m]) {    /*reversing: come to a stop first...*/
				step_rate[m] = 0;
				rate = 0;
			}
			if (rate == 0) {                    /*...then start in the wanted direction*/
				step_dir[m] = wdir;
				rate = (want < START_RATE_SPS) ? want : START_RATE_SPS;
			}
			else if (rate > want) {
				rate = want;                    /*slow down at once*/
			}
			else if (rate < want) {
				rate += ACCEL_SPS_PER_MS;       /*speed up gradually*/
				if (rate > want) rate = want;
			}
		}
		step_rate[m] = rate;
	}
}

void PIT1_IRQHandler(void) {    /*step timer: every tick each motor adds its rate and steps when it rolls over*/
	PIT_TFLG1 = 1;              /*Clear interrupt flag*/

	for (int m = 0; m < 2; m++) {
		int rate = step_rate[m];

		if (rate == 0) {                        /*stopped*/
			step_acc[m] = 0;
			if (STOP_RELEASE_COILS && step_on[m]) motorRelease(m);
			continue;
		}
		if (!step_on[m]) {                      /*starting: show the step we are on, then enable the bridges*/
			motorStep(m);
			motorEnable(m);
		}
		step_acc[m] += rate;
		if (step_acc[m] >= STEP_TICK_HZ) {
			step_acc[m] -= STEP_TICK_HZ;
			step_phase[m] = (step_phase[m] + step_dir[m]) & 3;    /*forward 0->1->2->3, backward 3->2->1->0*/
			motorStep(m);
		}
	}
}

void PORTD_IRQHandler(void) {   /*both edges of the three ECHO pins (PTD0 front, PTD1 left, PTD2 right)*/
	int flags = PORTD_ISFR;
	PORTD_ISFR = flags;         /*Clear the flags we are handling*/

	for (int id = 0; id < 3; id++) {
		if (flags & (1 << id)) {
			unsigned int now = FTM1_CNT & 0xFFFF;

			if (GPIOD_PDIR & (1 << id)) {       /*rising edge: echo pulse starts*/
				if (echo_state[id] == ECHO_WAIT_RISE) {
					echo_t0[id] = now;
					echo_state[id] = ECHO_WAIT_FALL;
				}
			}
			else if (echo_state[id] == ECHO_WAIT_FALL) {    /*falling edge: echo pulse ended*/
				unsigned int width = (now - echo_t0[id]) & 0xFFFF;
				unsigned int cm = (width * 100 + ticks_per_100cm / 2) / ticks_per_100cm;    /*rounded to nearest cm*/
				if (cm > US_MAX_CM) cm = US_MAX_CM;
				echo_cm[id] = cm;
				echo_new[id] = 1;
				echo_state[id] = ECHO_IDLE;
			}
		}
	}
}

//Ultrasonic sensors
void sensorTrigger(int id) {
	echo_state[id] = ECHO_WAIT_RISE;    /*arm the edge capture first*/
	trig_ms[id] = ms_ticks;
	GPIOB_PSOR = trig_bit[id];          /*TRIG high for at least 10 us*/
	delayTicks(trig_ticks);
	GPIOB_PCOR = trig_bit[id];
}

int zoneOf(int id, int cm) {
	if (id == 0) {                      /*front*/
		if (cm < FRONT_STOP_CM) return ZONE_OBSTACLE;
		if (cm < FRONT_CLEAR_CM) return ZONE_MID;
		return ZONE_CLEAR;
	}
	if (cm < SIDE_MIN_CM) return ZONE_OBSTACLE;    /*side*/
	return ZONE_CLEAR;
}

void acceptReading(int id, int cm) {
	int zone = zoneOf(id, cm);
	int diff = cm - last_cm[id];
	if (diff < 0) diff = -diff;

	dist_cm[id] = cm;
	miss_count[id] = 0;
	sensor_fault[id] = 0;

	/*A reading adds to the run if it is in the same zone and, for the obstacle zone,
	  also within READING_AGREE_CM of the reading before it.*/
	if (zone == zone_now[id] && (zone != ZONE_OBSTACLE || diff <= READING_AGREE_CM)) {
		if (zone_count[id] < 255) zone_count[id]++;    /*same zone again*/
	}
	else {
		zone_now[id] = zone;                           /*different zone: start counting again*/
		zone_count[id] = 1;
	}
	last_cm[id] = cm;
	if (zone_count[id] >= CONFIRM_COUNT) zone_ok[id] = zone;    /*enough readings in a row: confirmed*/
}

void recordMiss(int id) {
	zone_now[id] = ZONE_UNKNOWN;                       /*a miss breaks the run of readings*/
	zone_count[id] = 0;
	if (miss_count[id] < 255) miss_count[id]++;
	if (miss_count[id] >= SENSOR_FAULT_COUNT) {
		sensor_fault[id] = 1;
		zone_ok[id] = ZONE_UNKNOWN;
	}
}

void ultrasonicService(void) {    /*collect finished echoes and echoes that never came*/
	for (int i = 0; i < 3; i++) {
		int event = 0;            /*0 nothing, 1 reading, 2 missed*/
		int cm = 0;

		__disable_irq();          /*keep the echo interrupt out while we look*/
		if (echo_new[i]) {
			echo_new[i] = 0;
			cm = echo_cm[i];
			event = 1;
		}
		else if (echo_state[i] != ECHO_IDLE) {
			unsigned int elapsed = ms_ticks - trig_ms[i];
			if (echo_state[i] == ECHO_WAIT_RISE && elapsed >= RISE_TIMEOUT_MS) {
				echo_state[i] = ECHO_IDLE;     /*ECHO never went high*/
				event = 2;
			}
			else if (echo_state[i] == ECHO_WAIT_FALL && elapsed >= RANGE_TIMEOUT_MS) {
				echo_state[i] = ECHO_IDLE;     /*long pulse: nothing in range*/
				cm = US_MAX_CM;
				event = 1;
			}
		}
		__enable_irq();

		if (event == 1) acceptReading(i, cm);
		else if (event == 2) recordMiss(i);
	}
}

//TCS34725 color sensor on I2C1 (PTC10 = SCL, PTC11 = SDA), polled
void i2cBusClear(void) {
	/*A slave that was interrupted in the middle of a byte (for example by a reset or a re-flash)
	  can hold SDA low. Nine clock pulses on SCL let it finish the byte and let go.
	  SCL is only driven here (open drain), so Port C stays an output port.*/
	PORTC_PCR10 = 0x123;          /*PTC10 as GPIO, open drain, pull-up*/
	GPIOC_PSOR = (1 << 10);       /*released (high)*/
	GPIOC_PDDR |= (1 << 10);
	delayUs(10);
	for (int i = 0; i < 9; i++) {
		GPIOC_PCOR = (1 << 10);
		delayUs(10);
		GPIOC_PSOR = (1 << 10);
		delayUs(10);
	}
}

void i2cInit(void) {
	i2cBusClear();
	PORTC_PCR10 = 0x223;          /*PTC10 = I2C1_SCL (ALT2), open drain, pull-up*/
	PORTC_PCR11 = 0x223;          /*PTC11 = I2C1_SDA (ALT2), open drain, pull-up*/
	I2C1_C1 = 0;
	I2C1_F = 0x2D;                /*bus clock / 640 = about 100 kHz (60 MHz bus clock)*/
	I2C1_C1 = I2C_C1_IICEN_MASK;  /*I2C module on*/
}

int i2cWaitDone(void) {           /*0 = byte done, -1 = timeout*/
	unsigned int t0 = ms_ticks;
	while (!(I2C1_S & I2C_S_IICIF_MASK)) {
		if ((ms_ticks - t0) > I2C_TIMEOUT_MS) return -1;
	}
	I2C1_S = I2C_S_IICIF_MASK;    /*write 1 to clear*/
	return 0;
}

void i2cStop(void) {
	I2C1_C1 &= ~(I2C_C1_MST_MASK | I2C_C1_TX_MASK | I2C_C1_TXAK_MASK);
}

void i2cRecover(void) {           /*after a NACK or timeout*/
	i2cStop();
	I2C1_C1 = 0;
	I2C1_S = I2C_S_IICIF_MASK | I2C_S_ARBL_MASK;
	I2C1_C1 = I2C_C1_IICEN_MASK;
}

int i2cWriteByte(int b) {         /*0 = ACK, -1 = NACK or timeout*/
	I2C1_D = b;
	if (i2cWaitDone() != 0) return -1;
	if (I2C1_S & I2C_S_RXAK_MASK) return -1;
	return 0;
}

int i2cStart(int addr_rw) {
	unsigned int t0 = ms_ticks;
	while (I2C1_S & I2C_S_BUSY_MASK) {    /*wait for a free bus*/
		if ((ms_ticks - t0) > I2C_TIMEOUT_MS) return -1;
	}
	I2C1_C1 |= I2C_C1_TX_MASK;
	I2C1_C1 |= I2C_C1_MST_MASK;           /*START*/
	return i2cWriteByte(addr_rw);
}

int tcsWrite(int reg, int val) {
	if (i2cStart(TCS_ADDR << 1) != 0)    { i2cRecover(); return -1; }
	if (i2cWriteByte(0x80 | reg) != 0)   { i2cRecover(); return -1; }    /*0x80 = command bit*/
	if (i2cWriteByte(val) != 0)          { i2cRecover(); return -1; }
	i2cStop();
	return 0;
}

int tcsRead(int reg, int *buf, int n) {
	int dummy;

	if (i2cStart(TCS_ADDR << 1) != 0)    { i2cRecover(); return -1; }
	if (i2cWriteByte(0xA0 | reg) != 0)   { i2cRecover(); return -1; }    /*0xA0 = command bit + auto-increment*/
	I2C1_C1 |= I2C_C1_RSTA_MASK;                                          /*repeated START*/
	if (i2cWriteByte((TCS_ADDR << 1) | 1) != 0) { i2cRecover(); return -1; }

	I2C1_C1 &= ~I2C_C1_TX_MASK;                                           /*receive mode*/
	if (n == 1) I2C1_C1 |= I2C_C1_TXAK_MASK;                              /*one byte only: NACK it*/
	else I2C1_C1 &= ~I2C_C1_TXAK_MASK;
	dummy = I2C1_D;                                                       /*starts the first byte*/

	for (int i = 0; i < n; i++) {
		if (i2cWaitDone() != 0) { i2cRecover(); return -1; }
		if (i + 2 == n) I2C1_C1 |= I2C_C1_TXAK_MASK;                      /*NACK the last byte*/
		if (i + 1 == n) i2cStop();                                        /*STOP before reading the last byte*/
		buf[i] = I2C1_D;
	}
	return 0;
}

int tcsStart(void) {              /*0 = started, -1 = no answer, -2 = wrong chip*/
	int id;
	if (tcsRead(0x12, &id, 1) != 0) return -1;    /*register 0x12 = ID*/
	tcs_id = id;
	if (tcs_id != 0x44 && tcs_id != 0x4D) return -2;    /*TCS34725 / TCS34727*/
	if (tcsWrite(0x01, TCS_ATIME_VAL) != 0) return -1;  /*register 0x01 = integration time*/
	if (tcsWrite(0x0F, TCS_GAIN_VAL) != 0) return -1;   /*register 0x0F = gain*/
	if (tcsWrite(0x00, 0x01) != 0) return -1;           /*register 0x00 = enable: power on*/
	delayMs(3);                                         /*at least 2.4 ms warm-up*/
	if (tcsWrite(0x00, 0x03) != 0) return -1;           /*power on + RGBC enable*/
	return 0;
}

int classifyColor(int c, int r, int g, int b) {
	if (c < COLOR_MIN_CLEAR) return COLOR_OTHER;
	if (r * 100 > COLOR_DOMINANCE * g && r * 100 > COLOR_DOMINANCE * b) return COLOR_RED;
	if (g * 100 > COLOR_DOMINANCE * r && g * 100 > COLOR_DOMINANCE * b) return COLOR_GREEN;
	return COLOR_OTHER;
}

void rgbSetFault(void) {          /*halts the rover, search again in a second*/
	rgb_fault = 1;
	rgb_started = 0;
	rgb_retry = RGB_RETRY_POLLS;
	rgb_color = COLOR_OTHER;      /*nothing valid to show: Other, 000,000,000*/
	rgb_c = rgb_r = rgb_g = rgb_b = 0;
}

void rgbPoll(void) {              /*every 100 ms*/
	int d[8];

	if (!rgb_started) {           /*not running: search again once a second*/
		if (rgb_retry > 0) {
			rgb_retry--;
			return;
		}
		i2cInit();                /*frees a stuck bus*/
		if (tcsStart() != 0) {
			rgb_retry = RGB_RETRY_POLLS;
			return;
		}
		rgb_started = 1;          /*first data is ready one integration time later*/
		return;
	}

	if (tcsRead(0x14, d, 8) != 0) {    /*register 0x14 = clear, red, green, blue (2 bytes each, low byte first)*/
		rgbSetFault();                 /*NACK or timeout: sensor lost*/
		return;
	}
	rgb_c = d[0] | (d[1] << 8);
	rgb_r = d[2] | (d[3] << 8);
	rgb_g = d[4] | (d[5] << 8);
	rgb_b = d[6] | (d[7] << 8);

	if (rgb_c == 0 && rgb_r == 0 && rgb_g == 0 && rgb_b == 0) {
		rgb_zero_count++;
		if (rgb_zero_count >= RGB_ZERO_LIMIT) {    /*all zero 3 polls in a row: sensor lost*/
			rgb_zero_count = 0;
			rgbSetFault();                         /*start it again (it may have lost power)*/
		}
		return;
	}
	rgb_zero_count = 0;

	if (rgb_fault) {              /*sensor is back*/
		rgb_fault = 0;
		go_state = 0;             /*...but wait for a green before moving*/
	}

	rgb_color = classifyColor(rgb_c, rgb_r, rgb_g, rgb_b);    /*shown on the UART*/
	if (rgb_color == COLOR_GREEN) go_state = 1;               /*green = GO*/
	else if (rgb_color == COLOR_RED) go_state = 0;            /*red = STOP until green again*/
	/*any other color keeps the previous state*/
}

//Navigation (every 50 ms). Follows the Control Flowchart: front < 25 cm = HALT, side < 15 cm = turn away
//then cruise, both sides < 15 cm = HALT, red = HALT, green = go, other = keep state.
void setState(int s, unsigned int now) {
	if (s != nav_state) {
		nav_state = s;
		nav_t0 = now;             /*time the state was entered*/
	}
}

void halt(unsigned int now) {
	setState(NAV_HALT, now);
	drive(0, 0);
}

void cruise(void) {               /*straight at CRUISE_SPEED*/
	int left = CRUISE_SPEED;
	int right = CRUISE_SPEED;

	/*A side sensor that has failed counts as blocked on that side: arc away from it.
	  (Both sides failed never gets here: that is a HALT.)*/
	if (sensor_fault[1]) right = BLIND_ARC_SPEED;         /*left unseen:  right wheel slower -> bend right*/
	else if (sensor_fault[2]) left = BLIND_ARC_SPEED;     /*right unseen: left wheel slower  -> bend left*/
	drive(left, right);
}

void navigation(void) {
	unsigned int now = ms_ticks;
	int fz = zone_ok[0];          /*front*/
	int lz = zone_ok[1];          /*left*/
	int rz = zone_ok[2];          /*right*/
	int left_blind = sensor_fault[1];
	int right_blind = sensor_fault[2];

	//1. Failures: safe halt
	if (rgb_fault || sensor_fault[0] || (left_blind && right_blind)) {
		halt(now);
		return;
	}

	//2. Start-up delay, and wait until every working sensor has a confirmed zone
	if (now < START_DELAY_MS || fz == ZONE_UNKNOWN ||
	   (lz == ZONE_UNKNOWN && !left_blind) || (rz == ZONE_UNKNOWN && !right_blind)) {
		halt(now);
		return;
	}

	//3. RGB: red = HALT until green again (green = go, other colors keep the state)
	if (!go_state) {
		halt(now);
		return;
	}

	//4. Ultrasonic rules. Only CONFIRMED zones are used here.
	//Front closer than 25 cm = HALT, and stay halted until the front is clear (35 cm or more)
	if (fz == ZONE_OBSTACLE) front_hold = 1;
	else if (fz == ZONE_CLEAR) front_hold = 0;
	/*ZONE_MID (25..35 cm): keep whatever it was*/

	//A side that cannot be seen counts as blocked when deciding whether both sides are blocked
	int left_close = left_blind || lz == ZONE_OBSTACLE;
	int right_close = right_blind || rz == ZONE_OBSTACLE;
	int want;

	if (front_hold) want = NAV_HALT;                                /*front < 25 cm*/
	else if (left_close && right_close) want = NAV_HALT;            /*both sides < 15 cm*/
	else if (right_close && !right_blind) want = NAV_TURN_LEFT;     /*right < 15 cm: turn left*/
	else if (left_close && !left_blind) want = NAV_TURN_RIGHT;      /*left < 15 cm: turn right*/
	else want = NAV_CRUISE;                                         /*...then cruise*/

	/*A turn lasts at least TURN_MIN_MS, so it is a real turn and not a twitch. (A halt is never delayed.)*/
	if (want == NAV_CRUISE && (nav_state == NAV_TURN_LEFT || nav_state == NAV_TURN_RIGHT) &&
	   (now - nav_t0) < TURN_MIN_MS) {
		want = nav_state;
	}
	setState(want, now);

	//5. Motor outputs for the state we are in: drive(left %, right %), + = wheel rolls forward
	if (nav_state == NAV_CRUISE) cruise();
	else if (nav_state == NAV_TURN_LEFT) drive(TURN_INNER_SPEED, TURN_OUTER_SPEED);     /*left wheel back, right forward*/
	else if (nav_state == NAV_TURN_RIGHT) drive(TURN_OUTER_SPEED, TURN_INNER_SPEED);    /*left wheel forward, right back*/
	else drive(0, 0);                                                                   /*NAV_HALT*/
}

//Serial monitor (every 100 ms), for example:  Cruise     F=045 L=102 R=023 Color=Green RGB=030,200,020
int norm8(int x, int c) {         /*color channel as 0..255 of the clear channel*/
	if (c == 0) return 0;
	x = x * 255 / c;
	return (x > 255) ? 255 : x;
}

void uartReport(void) {
	char label[3] = {'F', 'L', 'R'};

	uartPad(nav_name[nav_state], 11);              /*Cruise / Turn_Left / Turn_Right / HALT*/
	for (int i = 0; i < 3; i++) {                  /*F=  L=  R=  in cm*/
		uartPutc(label[i]);
		uartPutc('=');
		uartNum(dist_cm[i], 3);
		uartPutc(' ');
	}
	uartPuts("Color=");
	uartPad(color_name[rgb_color], 5);             /*Red / Green / Other*/
	uartPuts(" RGB=");
	uartNum(norm8(rgb_r, rgb_c), 3);
	uartPutc(',');
	uartNum(norm8(rgb_g, rgb_c), 3);
	uartPutc(',');
	uartNum(norm8(rgb_b, rgb_c), 3);
	uartPuts("\r\n");
}

void reportFaults(void) {         /*one line when a fault appears or clears*/
	const char *name[4] = {"RGB sensor", "Front sensor", "Left sensor", "Right sensor"};
	int now = (rgb_fault ? 1 : 0) | ((sensor_fault[0] ? 1 : 0) << 1) |
	          ((sensor_fault[1] ? 1 : 0) << 2) | ((sensor_fault[2] ? 1 : 0) << 3);
	int diff = now ^ fault_prev;

	if (diff == 0) return;
	for (int k = 0; k < 4; k++) {
		if (diff & (1 << k)) {
			uartPuts((now & (1 << k)) ? "!! " : "OK ");
			uartPuts(name[k]);
			uartPuts((now & (1 << k)) ? " FAULT\r\n" : " recovered\r\n");
		}
	}
	fault_prev = now;
}

int main(void) {
	//Clock frequencies
	SystemCoreClockUpdate();
	core_hz = SystemCoreClock;
	bus_hz = (core_hz * (((SIM_CLKDIV1 >> 28) & 0xF) + 1)) / (((SIM_CLKDIV1 >> 24) & 0xF) + 1);    /*PIT, FTM and I2C run from the bus clock*/

	//Enable clock gating
	SIM_SCGC5 |= SIM_SCGC5_PORTB_MASK; /*Enable Port B Clock Gate Control*/
	SIM_SCGC5 |= SIM_SCGC5_PORTC_MASK; /*Enable Port C Clock Gate Control*/
	SIM_SCGC5 |= SIM_SCGC5_PORTD_MASK; /*Enable Port D Clock Gate Control*/
	SIM_SCGC4 |= SIM_SCGC4_UART0_MASK; /*Enable UART0 Clock Gate Control*/
	SIM_SCGC4 |= SIM_SCGC4_I2C1_MASK;  /*Enable I2C1 Clock Gate Control*/
	SIM_SCGC6 |= SIM_SCGC6_PIT_MASK;   /*Enable PIT Clock Gate Control*/
	SIM_SCGC6 |= SIM_SCGC6_FTM1_MASK;  /*Enable FTM1 Clock Gate Control*/

	//Configure Ports for GPIO
	PORTB_GPCLR = 0x0E0C0100; /*Configures Pins 2, 3, 9, 10, 11 on Port B to be GPIO (left motor IN1-IN4, right TRIG)*/
	PORTB_GPCHR = 0x000C0100; /*Configures Pins 18 & 19 on Port B to be GPIO (front and left TRIG)*/
	PORTC_GPCLR = 0x03AF0100; /*Configures Pins 0-3, 5 and 7-9 on Port C to be GPIO (right motor IN1-IN4, ENA/ENB of both boards)*/
	PORTD_PCR0 = 0xB0102;     /*PTD0 front ECHO: GPIO, pull-down, interrupt on both edges*/
	PORTD_PCR1 = 0xB0102;     /*PTD1 left ECHO*/
	PORTD_PCR2 = 0xB0102;     /*PTD2 right ECHO*/
	PORTB_PCR16 = 0x300;      /*PTB16 as UART0_RX (ALT3)*/
	PORTB_PCR17 = 0x300;      /*PTB17 as UART0_TX (ALT3)*/

	//Everything off: TRIGs idle low, motors released
	GPIOB_PCOR = 0x000C0E0C;
	GPIOC_PCOR = 0x000003AF;

	//Configure Data Direction (Inputs & Outputs) for GPIO
	GPIOB_PDDR = 0x000C0E0C;      /*Configure Port B Pins 2, 3, 9, 10, 11, 18, 19 for Output*/
	GPIOC_PDDR = 0x000003AF;      /*Configure Port C Pins 0-3, 5, 7-9 for Output*/
	GPIOD_PDDR &= ~(0x00000007);  /*Configure Port D Pins 0-2 for Input*/

	//Initialize the variables that do not start at 0
	step_dir[0] = 1;
	step_dir[1] = 1;
	for (int i = 0; i < 3; i++) {    /*nothing is trusted until confirmed*/
		zone_now[i] = ZONE_UNKNOWN;
		zone_ok[i] = ZONE_UNKNOWN;
	}

	//Initialize FTM1 as a free-running counter (system clock / 64): times the echoes and the 10 us TRIG pulse
	FTM1_MODE = 0x5;     /*Enable FTM1*/
	FTM1_MOD = 0xFFFF;
	FTM1_SC = 0x0E;      /*System clock / 64*/
	ftm_hz = bus_hz / 64;
	ticks_per_100cm = ftm_hz * 58 / 10000;                      /*58 us per cm*/
	trig_ticks = (ftm_hz * 10 + 999999) / 1000000 + 1;          /*at least 10 us*/

	//Initialize UART0 for 115200 baud (transmit only)
	int t = (2 * core_hz + 115200 / 2) / 115200;                /*= 32*SBR + BRFA (UART0 uses the core clock)*/
	UART0_C2 = 0;
	UART0_C1 = 0;
	UART0_BDH = ((t >> 5) >> 8) & 0x1F;
	UART0_BDL = (t >> 5) & 0xFF;
	UART0_C4 = t & 0x1F;
	UART0_C2 = 0x08;     /*Transmitter on*/

	uartPuts("\r\nAuto RG Rover - final project code\r\n");
	uartPuts("  F: TRIG PTB18, ECHO PTD0   L: TRIG PTB19, ECHO PTD1   R: TRIG PTB9, ECHO PTD2\r\n");
	uartPuts("  State (Cruise/Turn_Left/Turn_Right/HALT)  F L R = cm  Color (Red/Green/Other)  RGB 0..255\r\n");

	//Initialize interrupts: PORTD echo edges (highest), PIT1 step timer, PIT0 1 ms tick
	PORTD_ISFR = 0xFFFFFFFF;       /*Clear old edge flags*/
	NVIC_SetPriority(PORTD_IRQn, 1);
	NVIC_EnableIRQ(PORTD_IRQn);

	PIT_MCR = 0;                   /*Enable the PIT module*/
	PIT_LDVAL0 = bus_hz / 1000 - 1;           /*1 ms*/
	PIT_LDVAL1 = bus_hz / STEP_TICK_HZ - 1;   /*0.1 ms*/
	PIT_TFLG0 = 1;
	PIT_TFLG1 = 1;
	NVIC_SetPriority(PIT0_IRQn, 3);
	NVIC_SetPriority(PIT1_IRQn, 2);
	NVIC_EnableIRQ(PIT0_IRQn);
	NVIC_EnableIRQ(PIT1_IRQn);
	PIT_TCTRL0 = 0x3;              /*Timer on + interrupt on: the 1 ms tick starts the whole schedule*/
	PIT_TCTRL1 = 0x3;              /*Timer on + interrupt on: the motors can run now*/
	__enable_irq();

	if (WHEEL_DIR_TEST) {
		uartPuts("WHEEL TEST: RIGHT wheel alone - must turn CLOCKWISE seen from outside\r\n");
		drive(0, CRUISE_SPEED);
		delayMs(3000);
		drive(0, 0);
		delayMs(1000);
		uartPuts("WHEEL TEST: LEFT wheel alone - must turn COUNTER-CLOCKWISE seen from outside\r\n");
		drive(CRUISE_SPEED, 0);
		delayMs(3000);
		drive(0, 0);
		uartPuts("WHEEL TEST done - set WHEEL_DIR_TEST back to 0 when the wheels are right\r\n");
	}

	if (USE_RGB) {
		i2cInit();
		if (tcsStart() == 0) rgb_started = 1;
		else rgbSetFault();        /*no color sensor: halt, keep searching*/
	}

	for (;;) {
		//Ultrasonic TRIG: one sensor at a time, staggered by the tick
		if (flag_us) {
			for (int i = 0; i < 3; i++) {
				if (flag_us & (1 << i)) {
					__disable_irq();
					flag_us &= ~(1 << i);
					__enable_irq();
					sensorTrigger(i);
				}
			}
		}

		ultrasonicService();      /*finished echoes and missed echoes*/

		if (flag_ctrl) {
			flag_ctrl = 0;
			navigation();
		}
		if (USE_RGB && flag_rgb) {
			flag_rgb = 0;
			rgbPoll();
		}
		if (flag_uart) {
			flag_uart = 0;
			uartReport();
		}
		reportFaults();
	}
}
