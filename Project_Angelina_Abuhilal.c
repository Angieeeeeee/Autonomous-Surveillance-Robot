// Angelina Abuhilal
// Lab 6: odometry

//-----------------------------------------------------------------------------
// Hardware Target
//-----------------------------------------------------------------------------

// Target Platform: EK-TM4C123GXL Evaluation Board
// Target uC:       TM4C123GH6PM
// System Clock:    40 MHz

// Hardware configuration:
// Motor PWM:
//   STUFF
// UART Interface:
//   U0TX (PA1) and U0RX (PA0) are connected to the 2nd controller
//   The USB on the 2nd controller enumerates to an ICDI interface and a virtual COM port
//   Configured to 115,200 baud, 8N1
// IR Sensor:
// Sensor:
//

//20 holes = 1 circ

//-----------------------------------------------------------------------------
// Device includes, defines, and assembler directives
//-----------------------------------------------------------------------------

#include <stdint.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>
#include "clock.h"
#include "uart0.h"
#include "wait.h"
#include "tm4c123gh6pm.h"

// Motor Bitbands
#define SLEEP               (*((volatile uint32_t *)(0x42000000 + (0x400073FC-0x40000000)*32 + 7*4)))  //D7

// Motor Masks
#define LEFT_MOTOR_1_MASK   16
#define LEFT_MOTOR_2_MASK   32
#define RIGHT_MOTOR_1_MASK  16
#define RIGHT_MOTOR_2_MASK  32
#define SLEEP_MASK          128

// LED Bitbands
#define RED_LED             (*((volatile uint32_t *)(0x42000000 + (0x400253FC-0x40000000)*32 + 1*4)))  //F1
#define BLUE_LED            (*((volatile uint32_t *)(0x42000000 + (0x400253FC-0x40000000)*32 + 2*4)))  //F2

// LED Sensor Masks
#define PT_OUT_1_MASK       1       // D0
#define PT_OUT_2_MASK       2       // E1
#define RED_LED_MASK        2       // F1
#define BLUE_LED_MASK       4       // F2

#define TRIG                (*((volatile uint32_t *)(0x42000000 + (0x400053FC-0x40000000)*32 + 0*4)))  //B0
#define PIR                 (*((volatile uint32_t *)(0x42000000 + (0x400243FC-0x40000000)*32 + 2*4)))  //E2

// IR and Ultrasonic Sensor Masks
#define IR_MASK             4       // D2  WT3
#define TRIG_MASK           1       // B0
#define ECHO_MASK           64      // D6  WT5
#define PIR_MASK            4       // E2

// Constant
#define tau                 0.5625  // ms

//-----------------------------------------------------------------------------
// Global variables
//-----------------------------------------------------------------------------

int distanceLeft;
int distanceRight;
int setDistance;
int speed;
int speedRight;
int speedLeft;
int echostate = 0;// 0=first ; 1=second ;
int direction;    // 1=forward ; 2=reverse ; 3=ccw ; 4=cw ;
int ButtonSelect; // 1=forward ; 2=reverse ; 3=ccw ; 4=cw ; 5=stop ;
int navigateMode; // 1=ON ; 0=OFF ;
int state = 0;    // 0 = Idle Mode ; 1 = Preamble State ; 2 = Rx Bit ;
bool flag = false;// true=remote signal found ; false=no remote signal

//-----------------------------------------------------------------------------
// Subroutines
//-----------------------------------------------------------------------------

// Initialize Hardware
void initHw()
{
    // Initialize system clock to 40 MHz
    initSystemClockTo40Mhz();

    // Enable clocks
    SYSCTL_RCGCGPIO_R |= SYSCTL_RCGCGPIO_R5 | SYSCTL_RCGCGPIO_R1 | SYSCTL_RCGCGPIO_R2 | SYSCTL_RCGCGPIO_R3 | SYSCTL_RCGCGPIO_R4;
    SYSCTL_RCGCTIMER_R |= SYSCTL_RCGCTIMER_R1 | SYSCTL_RCGCTIMER_R0;
    SYSCTL_RCGCPWM_R |= SYSCTL_RCGCPWM_R0 | SYSCTL_RCGCPWM_R1;
    _delay_cycles(3);

    // Configure PWM module 0 to drive Motors
        // LEFT_MOTOR_1    on M0PWM2 (PB4), M0PWM1a
        // LEFT_MOTOR_2    on M0PWM3 (PB5), M0PWM1b
        // RIGHT_MOTOR_1   on M0PWM6 (PC4), M0PWM3a
        // RIGHT_MOTOR_2   on M0PWM7 (PC5), M0PWM3b

    // Configure motors
    GPIO_PORTB_DEN_R |= LEFT_MOTOR_1_MASK | LEFT_MOTOR_2_MASK ;
    GPIO_PORTC_DEN_R |= RIGHT_MOTOR_1_MASK | RIGHT_MOTOR_2_MASK ;

    GPIO_PORTB_AFSEL_R |= LEFT_MOTOR_1_MASK | LEFT_MOTOR_2_MASK;
    GPIO_PORTC_AFSEL_R |= RIGHT_MOTOR_1_MASK | RIGHT_MOTOR_2_MASK;

    GPIO_PORTB_PCTL_R &= ~(GPIO_PCTL_PB4_M | GPIO_PCTL_PB5_M);
    GPIO_PORTC_PCTL_R &= ~(GPIO_PCTL_PC4_M | GPIO_PCTL_PC5_M);

    GPIO_PORTB_PCTL_R |= GPIO_PCTL_PB4_M0PWM2 | GPIO_PCTL_PB5_M0PWM3;
    GPIO_PORTC_PCTL_R |= GPIO_PCTL_PC4_M0PWM6 | GPIO_PCTL_PC5_M0PWM7;

    GPIO_PORTD_DIR_R |= SLEEP_MASK;
    GPIO_PORTD_DEN_R |= SLEEP_MASK;

    SLEEP = 1;

    SYSCTL_SRPWM_R = SYSCTL_SRPWM_R0;                // reset PWM0 module
    SYSCTL_SRPWM_R = 0;                              // leave reset state
    PWM0_1_CTL_R = 0;                                // turn-off PWM0 generator 1 (drives outs 2 and 3)
    PWM0_3_CTL_R = 0;                                // turn-off PWM0 generator 3 (drives outs 6 and 7)

    PWM0_1_GENA_R |= PWM_1_GENA_ACTCMPAD_ONE | PWM_1_GENA_ACTLOAD_ZERO; // output 2 on PWM0, gen 1a, cmpb
    PWM0_1_GENB_R |= PWM_1_GENB_ACTCMPBD_ONE | PWM_1_GENB_ACTLOAD_ZERO; // output 3 on PWM0, gen 1b, cmpb
    PWM0_3_GENA_R |= PWM_3_GENA_ACTCMPAD_ONE | PWM_3_GENA_ACTLOAD_ZERO; // output 6 on PWM0, gen 3a, cmpa
    PWM0_3_GENB_R |= PWM_3_GENB_ACTCMPBD_ONE | PWM_3_GENB_ACTLOAD_ZERO; // output 7 on PWM0, gen 3b, cmpb

    PWM0_1_LOAD_R = 1024;                            // set frequency to 40 MHz sys clock / 2 / 1024 = 19.53125 kHz
    PWM0_3_LOAD_R = 1024;                            // (internal counter counts down from load value to zero)

    PWM0_1_CMPA_R = 0;
    PWM0_1_CMPB_R = 0;
    PWM0_3_CMPA_R = 0;
    PWM0_3_CMPB_R = 0;

    PWM0_1_CTL_R = PWM_1_CTL_ENABLE;                 // turn-on PWM0 generator 1
    PWM0_3_CTL_R = PWM_3_CTL_ENABLE;                 // turn-on PWM0 generator 3
    PWM0_ENABLE_R |= PWM_ENABLE_PWM2EN | PWM_ENABLE_PWM3EN | PWM_ENABLE_PWM6EN | PWM_ENABLE_PWM7EN;
                                                     // enable outputs

    // Configure falling edge interrupts on PT_OUT
        // PT_OUT_1  (D0)
        // PT_OUT_2  (E1)
    // (edge mode, single edge, falling edge, clear any interrupts, turn on)
    GPIO_PORTF_DIR_R |= RED_LED_MASK | BLUE_LED_MASK;
    GPIO_PORTF_DEN_R |= RED_LED_MASK | BLUE_LED_MASK;

    GPIO_PORTD_DEN_R |= PT_OUT_1_MASK ;    //enable
    GPIO_PORTE_DEN_R |= PT_OUT_2_MASK ;
    GPIO_PORTD_DIR_R &= ~(PT_OUT_1_MASK); //set input
    GPIO_PORTE_DIR_R &= ~(PT_OUT_2_MASK);
    GPIO_PORTD_PUR_R |= PT_OUT_1_MASK;     //pull down resistor
    GPIO_PORTE_PUR_R |= PT_OUT_2_MASK;

    GPIO_PORTD_IS_R &= ~(PT_OUT_1_MASK);
    GPIO_PORTE_IS_R &= ~(PT_OUT_2_MASK);
    GPIO_PORTD_IBE_R &= ~(PT_OUT_1_MASK);
    GPIO_PORTE_IBE_R &= ~(PT_OUT_2_MASK);
    GPIO_PORTD_IEV_R &= ~(PT_OUT_1_MASK);
    GPIO_PORTE_IEV_R &= ~(PT_OUT_2_MASK);
    GPIO_PORTD_ICR_R |= PT_OUT_1_MASK;
    GPIO_PORTE_ICR_R |= PT_OUT_2_MASK;
    GPIO_PORTD_IM_R |= PT_OUT_1_MASK;
    GPIO_PORTE_IM_R |= PT_OUT_2_MASK;

    NVIC_EN0_R = 1 << (INT_GPIOD-16);                // turn-on interrupt 16 (GPIOD)
    NVIC_EN0_R = 1 << (INT_GPIOE-16);                // turn-on interrupt 16 (GPIOD)

    // Configure Timer 1 for PT_OUT
    TIMER1_CTL_R &= ~TIMER_CTL_TAEN;                 // turn-off timer before reconfiguring
    TIMER1_CFG_R = TIMER_CFG_32_BIT_TIMER;           // configure as 32-bit timer (A+B)
    TIMER1_TAMR_R = TIMER_TAMR_TAMR_1_SHOT;          // configure for periodic mode (count down)
    TIMER1_TAILR_R = 200000;                         // set load value to 2e5 for 200 Hz interrupt rate
    TIMER1_IMR_R |= TIMER_IMR_TATOIM;
    NVIC_EN0_R = 1 << (INT_TIMER1A-16);              // turn-on interrupt 37 (TIMER1A)
}
void initIR()
{
    // Clocks
    SYSCTL_RCGCWTIMER_R |= SYSCTL_RCGCWTIMER_R3;
    SYSCTL_RCGCGPIO_R |= SYSCTL_RCGCGPIO_R3;
    _delay_cycles(3);

    GPIO_PORTD_DIR_R &= ~IR_MASK;                    // set IR sensor as input
    GPIO_PORTD_DEN_R |= IR_MASK;                     // Enable pin

    // Configure SIGNAL_IN for time measurements
    GPIO_PORTD_AFSEL_R |= IR_MASK;
    GPIO_PORTD_PCTL_R &= ~GPIO_PCTL_PD2_M;           // map alt fns to SIGNAL_IN
    GPIO_PORTD_PCTL_R |= GPIO_PCTL_PD2_WT3CCP0;
    GPIO_PORTD_DEN_R |= IR_MASK;

    WTIMER3_CTL_R &= ~TIMER_CTL_TAEN;                // turn-off counter before reconfiguring
    WTIMER3_CFG_R = 4;                               // configure as 32-bit counter (A only)
    WTIMER3_TAMR_R = TIMER_TAMR_TACMR | TIMER_TAMR_TAMR_CAP | TIMER_TAMR_TACDIR;// configure for edge time mode, count up
    WTIMER3_CTL_R = TIMER_CTL_TAEVENT_NEG;           // measure time from negative edge to negative edge
    WTIMER3_IMR_R = TIMER_IMR_CAEIM;                 // turn-on interrupts
    WTIMER3_TAR_R = 0;                               // Zero timer
    WTIMER3_TAV_R = 0;                               // zero counter for first period
    WTIMER3_CTL_R |= TIMER_CTL_TAEN;                 // turn-on counter
    NVIC_EN3_R = 1 << (INT_WTIMER3A-16-96);          // turn-on interrupt 39 (WTIMER3A)
}
void initUS()
{
    // Clocks
    SYSCTL_RCGCWTIMER_R |= SYSCTL_RCGCWTIMER_R5;     // wide timer 5 for D6
    SYSCTL_RCGCGPIO_R |= SYSCTL_RCGCGPIO_R3 | SYSCTL_RCGCGPIO_R1 | SYSCTL_RCGCGPIO_R4;
    _delay_cycles(3);
// ECHO config
    GPIO_PORTD_DIR_R &= ECHO_MASK;                   // set ECHO as input
    GPIO_PORTD_DEN_R |= ECHO_MASK;                   // Enable pin

    // Configure SIGNAL_IN for time measurements
    GPIO_PORTD_AFSEL_R |= ECHO_MASK;
    GPIO_PORTD_PCTL_R &= ~GPIO_PCTL_PD6_M;           // map alt fns to SIGNAL_IN
    GPIO_PORTD_PCTL_R |= GPIO_PCTL_PD6_WT5CCP0;
    GPIO_PORTD_DEN_R |= ECHO_MASK;

    WTIMER5_CTL_R &= ~TIMER_CTL_TAEN;                // turn-off counter before reconfiguring
    WTIMER5_CFG_R = 4;                               // configure as 32-bit counter (A only)
    WTIMER5_TAMR_R = TIMER_TAMR_TACMR | TIMER_TAMR_TAMR_CAP | TIMER_TAMR_TACDIR;// configure for edge time mode, count up
    WTIMER5_CTL_R = TIMER_CTL_TAEVENT_BOTH;           // measure time from negative edge to negative edge
    WTIMER5_IMR_R = TIMER_IMR_CAEIM;                 // turn-on interrupts
    WTIMER5_TAR_R = 0;                               // Zero timer
    WTIMER5_TAV_R = 0;                               // zero counter for first period
    WTIMER5_CTL_R |= TIMER_CTL_TAEN;                 // turn-on counter
    NVIC_EN3_R = 1 << (INT_WTIMER5A-16-96);          // turn-on interrupt 39 (WTIMER5A)

// TRIG config
    GPIO_PORTB_DIR_R |= TRIG_MASK;            // TRIG is output
    GPIO_PORTB_DEN_R |= TRIG_MASK;            // enable TRIG pin

//init PIR
    GPIO_PORTE_DIR_R &= ~TRIG_MASK;            // PIR is input
    GPIO_PORTE_DEN_R |= TRIG_MASK;             // enable PIR pin
}




void setMotors(int left_forward, int left_reverse, int right_forward, int right_reverse)  // motors off (0=always low, 1023=always high)
{
    if (left_forward > 0 && right_forward > 0) //going forward
    {
        PWM0_3_CMPB_R = left_forward-60;
        PWM0_3_CMPA_R = left_reverse;
        PWM0_1_CMPA_R = right_forward;
        PWM0_1_CMPB_R = right_reverse;
    }
    else if (left_reverse > 0 && right_reverse > 0) //going in reverse
    {
        PWM0_3_CMPB_R = left_forward;
        PWM0_3_CMPA_R = left_reverse-50;
        PWM0_1_CMPA_R = right_forward;
        PWM0_1_CMPB_R = right_reverse-10;
    }
    else
    {
        PWM0_3_CMPB_R = left_forward;
        PWM0_3_CMPA_R = left_reverse;
        PWM0_1_CMPA_R = right_forward;
        PWM0_1_CMPB_R = right_reverse;
    }
}

void portDISR()
{
    if (GPIO_PORTD_RIS_R & PT_OUT_1_MASK)
    {
  //      RED_LED ^= 1;
        GPIO_PORTD_IM_R &= ~PT_OUT_1_MASK;
        TIMER1_TAILR_R = 100000;
        TIMER1_CTL_R |= TIMER_CTL_TAEN;                     // turn-on timer
        GPIO_PORTD_ICR_R |= PT_OUT_1_MASK;
        distanceLeft++;                                    // distance is calculated in terms of how many interrupts are triggered
    }
}

void portEISR()
{
//    BLUE_LED ^= 1;
    GPIO_PORTE_IM_R &= ~PT_OUT_2_MASK;
    GPIO_PORTE_ICR_R |= PT_OUT_2_MASK;
    distanceRight++;                                   // distance is calculated in terms of how many interrupts are triggered
    processDist();
}

void oneShotRISR()
{
    GPIO_PORTD_ICR_R |= PT_OUT_1_MASK;
    GPIO_PORTD_IM_R |= PT_OUT_1_MASK;
//    TIMER1_TAILR_R = 200000;                         // set load value to 2e5 for 200 Hz interrupt rate
    TIMER1_ICR_R = TIMER_ICR_TATOCINT;
}


void processDist()
{
    // set distance is reached
    if ((distanceRight+distanceLeft)/2 == setDistance && setDistance > 0)  // if the distance is declared and right and left av is the set distance
    {
        setMotors(1023,1023,1023,1023);                                    // hit the breaks sis
    }
    else
    {
        // left is faster, going to the right
        if (distanceLeft - distanceRight > 1)
        {
            if (speedRight < 1023)  speedRight++;               // to make sure speed does not exceed max load and turn off
            if (speedLeft > 700)    speedLeft--;                // to make sure speed does not exceed min load and turn off
        }
        // right is faster, going to the left
        else if (distanceRight - distanceLeft > 1)
        {
            if (speedLeft < 1023)  speedLeft++;                 // to make sure speed does not exceed max load and turn off
            if (speedRight > 700)  speedRight--;                // to make sure speed does not exceed min load and turn off
        }
        // reset the motor speeds
             if (direction == 1)    setMotors(speedLeft,0,speedRight,0);                       // forward
        else if (direction == 2)    setMotors(0,speedLeft,0,speedRight);                       // reverse
        else if (direction == 3)    setMotors(0,speedLeft,speedRight,0);                       // ccw
        else if (direction == 4)    setMotors(speedLeft,0,0,speedRight);                       // cw
    }
}


void checkPIR()
{

     waitMicrosecond(3000000);
     if (PIR > 0){
         putsUart0("motion detected");
         RED_LED = 1;
         waitMicrosecond(3000000);
         RED_LED = 0;}
}


void TRIGtimerISR()
{
    TRIG = 1;
    waitMicrosecond(10);
    TRIG = 0;
}

void echoISR()
{
    //state 0
    if (echostate == 0)
    {
       WTIMER5_TAV_R =0;
    }
    //state 1
    if (echostate == 1)
    {
        if (WTIMER5_TAV_R < 150)
        {
            if (navigateMode == 1){
            setMotors(0,0,0,0);
            waitMicrosecond(1000000);  //waits a bit
            setMotors(1023,0,0,1023);
            waitMicrosecond(700000);  //turns
            setMotors(1023,0,1023,0); //goes straight
            }
            else
                setMotors(0,0,0,0);
        }
    TRIGtimerISR();
    echostate ^= 1;
    }
}





void IRfallingISR()
{
        int32_t fallTime = WTIMER3_TAV_R;
        WTIMER3_TAV_R = 0;                  // zero timer

        static uint32_t code;
        static uint8_t bit;
        static uint8_t address;
        static uint8_t addressNot;
        static uint8_t data;
        static uint8_t dataNot;

        WTIMER3_ICR_R = TIMER_ICR_CAECINT;      // clear interrupt flag

        // idle mode 0
        if (state == 0) {
            code = 0;
            bit = 0;
            state++;
//            putcUart0('.');
        }
        // pre-amble
        else if (state == 1) {
            if (1 || (fallTime > 520000 && fallTime < 560000))   // 13ms - 14ms

                state++;
            else {
                state = 0;
//                putcUart0('^');
                return;
            }
        }
        // process bits
        else if (state == 2) {
            if (bit < 32) {
                bit++;
                code = code << 1;

                if (fallTime > 78750 && fallTime < 101250) {      // 1 bit: 3.5tau - 4.5tau
                    code += 1;
                    //putcUart0('1');
                }
                else if (fallTime > 33750 && fallTime < 56250) {  // 0 bit: 1.5tau - 2.5tau
                    // bit is already zero
                    //putcUart0('0');
                }
                else {                                                // bad bit
                    state = 0;
//                    putcUart0('*');
                }
            }
            else if (bit == 32) {
                address = code >> 24;
                addressNot = (code & 0x00FF0000) >> 16;
                data = (code & 0x0000FF00) >> 8;
                dataNot = code & 0x000000FF;

                if (address != (uint8_t) ~addressNot || data != (uint8_t) ~dataNot) {
                    state = 0;
                    return;
                }
                state = 0;
                // process command
                switch (data)
                {
                    case 2:   setMotors(1023,0,1023,0); break;      // forward (0000 0010)
                    case 130: setMotors(0,1023,0,1023); break;      //reverse (10000010)
                    case 96:  setMotors(1023,0,0,1023); break;      //cw (01100000)
                    case 224: setMotors(0,1023,1023,0); break;      //ccw (11100000)
                    case 34:  setMotors(0,0,0,0); checkPIR(); break;      //stop (00100010)
                    case 16:  navigateMode ^= 1;
                    if (navigateMode == 1){
                        setMotors(1023,0,1023,0);
                        putsUart0("navigate ON");
                        TRIGtimerISR();
                    }
                    else{
                        setMotors(0,0,0,0);
                        checkPIR();
                        putsUart0("navigate OFF");
                    }
                    break;     //navigate (00010000)

                }
                WTIMER3_TAV_R = 0;
                state = 0;
            }
            else {
                state = 0;
                //putcUart0('?');
                return;
            }
            WTIMER3_ICR_R = TIMER_ICR_CAECINT;
        }
 }

//void initUS()
//{
//    SYSCTL_RCGCTIMER_R |= SYSCTL_RCGCTIMER_R2 | SYSCTL_RCGCTIMER_R5;
//    // init wide Timer 2 for ECHO
//    WTIMER2_CTL_R &= ~TIMER_CTL_TAEN;                // turn-off counter before reconfiguring
//    WTIMER2_CFG_R = 4;                               // configure as 32-bit counter (A only)
//    WTIMER2_TAMR_R = TIMER_TAMR_TACMR | TIMER_TAMR_TAMR_CAP | TIMER_TAMR_TACDIR;// configure for edge time mode, count up
//    WTIMER2_CTL_R = TIMER_CTL_TAEVENT_NEG;           // measure time from negative edge to negative edge
//    WTIMER2_IMR_R = TIMER_IMR_CAEIM;                 // turn-on interrupts
//    WTIMER2_TAV_R = 0;                               // zero counter for first period
//    WTIMER2_CTL_R |= TIMER_CTL_TAEN;                 // turn-on counter
//    NVIC_EN3_R = 1 << (INT_WTIMER2A-16-96);          // turn-on interrupt 112 (WTIMER2A)

//    // init wide Timer 5 for TRIG
//    WTIMER5_CTL_R &= ~TIMER_CTL_TAEN;                // turn-off counter before reconfiguring
//    WTIMER5_CFG_R = 4;                               // configure as 32-bit counter (A only)
//    WTIMER5_TAMR_R = TIMER_TAMR_TACMR | TIMER_TAMR_TAMR_CAP | TIMER_TAMR_TACDIR;// configure for edge time mode, count up
//    WTIMER5_CTL_R = TIMER_CTL_TAEVENT_NEG;           // measure time from negative edge to negative edge
//    WTIMER5_IMR_R = TIMER_IMR_CAEIM;                 // turn-on interrupts
//    WTIMER5_TAV_R = 0;                               // zero counter for first period
//    WTIMER5_CTL_R |= TIMER_CTL_TAEN;                 // turn-on counter
//    NVIC_EN3_R = 1 << (INT_WTIMER5A-16-96);          // turn-on interrupt 112 (WTIMER2A)
//}
//
//void TRIGtimerISR()
//{
//    TRIG = 1;
//    waitMicrosecond(10);
//    TRIG = 0;
//}
//
//void echoISR()
//{
//      if (WTIMER3_TAV_R< number)
//          setMotors(0,0,0,0);
//          rotate cw and waitmicroseconds(90deg) then go setMotors(1023,0,1023,0);
//}

//-----------------------------------------------------------------------------
// Main
//-----------------------------------------------------------------------------

int main(void)
{
    initHw();
    initUart0();
    initIR();
    setUart0BaudRate(115200, 40e6);
    USER_DATA data;

    while(true)
    {
            getsUart0(&data);                             // Get the string from the user
            parseFields(&data);                           // classify fields

// DEBUG Check parse by printing:  field type   buffer data
//-----------------------------------------------------------------------------
//            int i;
//            for (i = 0; i< data.fieldCount; i++)
//            {
//                putcUart0(data.fieldType[i]);
//                putcUart0('\t');
//                putsUart0(&data.buffer[data.fieldPosition[i]]);
//                putcUart0('\n');
//            }
//-----------------------------------------------------------------------------

     //  -----------------
     // |     FORWARD     |    -===≡≡≡┌( ͝° ͜ʖ͡°)┘
     //  -----------------
            if (isCommand(&data, "forward", 0) || (ButtonSelect == 1))
            {
                if (data.fieldCount == 3)                  // input is "forward SPEED DISTANCE"
                {
                    speed = (getFieldInteger(&data, 1) + 14378) / 22;                     // get the speed value 3000<speed<8100, this calculation is based on the maximum load value being 8100 mm/sec and load value 800 being 3200mm/sec
                    setDistance = (((getFieldInteger(&data, 2) * 100) / 286) * 20) / 100; //number of interrupts to do,  distance*100(make it possible to process int) / circumference * number of holes / 100 (to get rid of that first 100)
                }
                else if (data.fieldCount == 2)             // input is "forward SPEED"
                {
                    speed = (getFieldInteger(&data, 1) + 14378) / 22;
                    setDistance = 0;
                }
                else                                       // full speed until "stop" command
                {
                    speed = 1023;
                    setDistance = 0;
                }
                    speedRight = speed;                    // this will be used as the base speed value for each wheel and be adjusted to go straight
                    speedLeft = speed;
                    setMotors(speed,0,speed,0);
                    //distanceRight = 0;                     // start at distance 0
                    distanceLeft = 0;                      // start at distance 0
                    direction = 1;
                    putsUart0("going forward ");
            }

     //  -----------------
     // |     REVERSE     |    ┗(^o^　)┓三三三
     //  -----------------

            else if (isCommand(&data, "reverse", 0) || (ButtonSelect == 2))
            {
                if (data.fieldCount == 3)                                        //check if speed value was inputed
                {
                    speed = (getFieldInteger(&data, 1) + 14378) / 22;                     // get the speed value 3000<speed<8100, this calculation is based on the maximum load value being 8100 mm/sec and load value 800 being 3200mm/sec
                    setDistance = (((getFieldInteger(&data, 2) * 100) / 286) * 20) / 100; // number of interrupts to do, distance*100(make it possible to process int) / circumference * number of holes / 100 (to get rid of that first 100)
                }
                else if (data.fieldCount == 2)
                {
                    speed = (getFieldInteger(&data, 1) + 14378) / 22;
                    setDistance = 0;
                }
                else                                       //full speed until "stop" command
                {
                    speed = 1023;
                    setDistance = 0;
                }
                    setMotors(0,speed,0,speed);
                    speedRight = speed;                    // this will be used as the base speed value for each wheel and be adjusted to go straight
                    speedLeft = speed;
                    //distanceRight = 0;                     // start at distance 0
                    distanceLeft = 0;                      // start at distance 0
                    direction = 2;
            }

     //  -----------------
     // | COUNT CLOCKWISE |    ┬─┬ノ(ಠ_ಠノ)
     //  -----------------

            else if (isCommand(&data, "ccw", 0) || (ButtonSelect == 3))
            {
                if (data.fieldCount == 2)                  // angle is given
                {
                    int angleccw = getFieldInteger(&data, 1);
                    switch (angleccw)
                    {
                         case 45:  setDistance = 4; break;
                         case 90:  setDistance = 8; break;
                         case 180: setDistance = 15; break;
                         case 225: setDistance = 17; break;
                         case 270: setDistance = 22; break;
                         case 360: setDistance = 30; break;
                         default:                         // break into multiple 45 deg angles
                                   angleccw/=45;
                                   setDistance = (angleccw*4); break;
                    }
                }
                else
                {
                    setDistance = 0;
                }
                    setMotors(0,1023,1023,0);
                    speedRight = 1023;                     // this will be used as the base speed value for each wheel and be adjusted to go straight
                    speedLeft = 1023;
                    //distanceRight = 0;                     // start at distance 0
                    distanceLeft = 0;                      // start at distance 0
                    direction = 3;
            }

     //  -----------------
     // |    CLOCKWISE    |    (ノಠ益ಠ)ノ彡┻━┻
     //  -----------------

            else if (isCommand(&data, "cw", 0) || (ButtonSelect == 4))
            {
                if (data.fieldCount == 2)
                {
                    int anglecw = getFieldInteger(&data, 1);
                    switch (anglecw)
                    {
                         case 45:  setDistance = 3; break;
                         case 90:  setDistance = 7; break;
                         case 180: setDistance = 15; break;
                         case 225: setDistance = 18; break;
                         case 270: setDistance = 21; break;
                         case 360: setDistance = 29; break;
                         default:                         // break into multiple 45 deg angles
                                   anglecw/=45;
                                   setDistance = (anglecw*4); break;
                    }
                }
                else
                {
                    setDistance = 0;
                }
                    setMotors(0,1023,1023,0);
                    speedRight = 1023;                    // this will be used as the base speed value for each wheel and be adjusted to go straight
                    speedLeft = 1023;
                    //distanceRight = 0;                     // start at distance 0
                    distanceLeft = 0;                      // start at distance 0
                    direction = 4;
            }

     //  ------------------
     // |       STOP       |    (- _ -) zzz
     //  ------------------

            else if (isCommand(&data, "stop", 0) || (ButtonSelect == 5))
            {
                setMotors(1023,1023,1023,1023);
            }
//
//            else if (isCommand(&data, "navigation", 1) || (flag && (navigateMode == 1)))
//            {
//                if (getFieldString(&data, 1) == "ON") // navigation ON
//                  navigateMode = 1;
//                else  //navigation OFF
//                  navigateMode = 0;
//            }
            // if the command doesnt match any of the above then send error message
            else
            {
                 putsUart0("Invalid command\n");
                 setMotors(0,0,0,0);                       //keyboard smash to make it stop
            }
            putcUart0('\n\n\n');
}
}
