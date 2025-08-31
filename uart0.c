// UART0 Library
// Jason Losh

//-----------------------------------------------------------------------------
// Hardware Target
//-----------------------------------------------------------------------------

// Target Platform: EK-TM4C123GXL
// Target uC:       TM4C123GH6PM
// System Clock:    -

// Hardware configuration:
// UART Interface:
//   U0TX (PA1) and U0RX (PA0) are connected to the 2nd controller
//   The USB on the 2nd controller enumerates to an ICDI interface and a virtual COM port

//-----------------------------------------------------------------------------
// Device includes, defines, and assembler directives
//-----------------------------------------------------------------------------

#include <stdint.h>
#include <stdbool.h>
#include "tm4c123gh6pm.h"
#include "uart0.h"

// PortA masks
#define UART_TX_MASK 2
#define UART_RX_MASK 1

//-----------------------------------------------------------------------------
// Global variables
//-----------------------------------------------------------------------------

//-----------------------------------------------------------------------------
// Subroutines
//-----------------------------------------------------------------------------

// Initialize UART0
void initUart0()
{
    // Enable clocks
    SYSCTL_RCGCUART_R |= SYSCTL_RCGCUART_R0; // Uart 0 40MHz
    SYSCTL_RCGCGPIO_R |= SYSCTL_RCGCGPIO_R0; // port A 40MHz
    _delay_cycles(3);

    // Configure UART0 pins
    GPIO_PORTA_DEN_R |= UART_TX_MASK | UART_RX_MASK;    // enable digital on UART0 pins
    GPIO_PORTA_AFSEL_R |= UART_TX_MASK | UART_RX_MASK;  // use peripheral to drive PA0, PA1
    GPIO_PORTA_PCTL_R &= ~(GPIO_PCTL_PA1_M | GPIO_PCTL_PA0_M); // clear bits 0-7
    GPIO_PORTA_PCTL_R |= GPIO_PCTL_PA1_U0TX | GPIO_PCTL_PA0_U0RX;
                                                        // select UART0 to drive pins PA0 and PA1: default, added for clarity

    // Configure UART0 to 115200 baud (assuming fcyc = 40 MHz), 8N1 format
    UART0_CTL_R = 0;                                    // turn-off UART0 to allow safe programming
    UART0_CC_R = UART_CC_CS_SYSCLK;                     // use system clock (40 MHz)
    UART0_IBRD_R = 21;                                  // r = 40 MHz / (Nx115.2kHz), set floor(r)=21, where N=16
    UART0_FBRD_R = 45;                                  // round(fract(r)*64)=45
    UART0_LCRH_R = UART_LCRH_WLEN_8 | UART_LCRH_FEN;    // configure for 8N1 w/ 16-level FIFO
    UART0_CTL_R = UART_CTL_TXE | UART_CTL_RXE | UART_CTL_UARTEN;
                                                        // enable TX, RX, and module
}

// Set baud rate as function of instruction cycle frequency
void setUart0BaudRate(uint32_t baudRate, uint32_t fcyc)
{
    uint32_t divisorTimes128 = (fcyc * 8) / baudRate;   // calculate divisor (r) in units of 1/128,
                                                        // where r = fcyc / 16 * baudRate
    divisorTimes128 += 1;                               // add 1/128 to allow rounding
    UART0_CTL_R = 0;                                    // turn-off UART0 to allow safe programming
    UART0_IBRD_R = divisorTimes128 >> 7;                // set integer value to floor(r)
    UART0_FBRD_R = ((divisorTimes128) >> 1) & 63;       // set fractional value to round(fract(r)*64)
    UART0_LCRH_R = UART_LCRH_WLEN_8 | UART_LCRH_FEN;    // configure for 8N1 w/ 16-level FIFO
    UART0_CTL_R = UART_CTL_TXE | UART_CTL_RXE | UART_CTL_UARTEN;
                                                        // turn-on UART0
}

// DONT CHANGE
// Blocking function that writes a serial character when the UART buffer is not full
void putcUart0(char c)
{
    while (UART0_FR_R & UART_FR_TXFF);               // wait if uart0 tx fifo full
    UART0_DR_R = c;                                  // write character to fifo
}

// DONT CHANGE
// Blocking function that writes a string when the UART buffer is not full
void putsUart0(char* str)
{
    uint8_t i = 0;
    while (str[i] != '\0')
        putcUart0(str[i++]);
}

// DONT CHANGE
// Blocking function that returns with serial data once the buffer is not empty
char getcUart0()
{
    while (UART0_FR_R & UART_FR_RXFE);               // wait if uart0 rx fifo empty
    return UART0_DR_R & 0xFF;                        // get character from fifo, masking off the flags
}

// Returns the status of the receive buffer
bool kbhitUart0()
{
    return !(UART0_FR_R & UART_FR_RXFE);
}


//lab 4
// Function that stores the inputed characters
void getsUart0(USER_DATA *data)
{
    int count = 0;
    while (count < MAX_CHARS)
    {
        // get the character input and store in variable
        char c = getcUart0();

        // backspace and not first char
        if ((c == 8 || c == 127) && count > 0)
        {
            count --;
        }
        // carriage return
        else if (c == 13)
        {
            break;
        }
        // space bar or printable characters
        else if (c >= 32)
        {
            data->buffer[count] = c;
            count ++;
        }
    }
    data->buffer[count] = 0;
    return;
}

void parseFields(USER_DATA *data)
{
    data->fieldCount = 0;

    char current;
    char prev = '\0';

    int i = 0;
    for (i = 0; i < MAX_CHARS && data->buffer[i] != '\0' && data->fieldCount < MAX_FIELDS; i ++)
    {
        bool alpha = (data->buffer[i] > 64 && data->buffer[i] < 91) || (data->buffer[i] > 96 && data->buffer[i] < 123);
        bool numeric = data->buffer[i] > 47 && data->buffer[i] < 58;
        current = data->buffer[i];

        if(prev == '\0' && current != '\0')
                {
                    if(alpha)
                    {
                        data->fieldPosition[data->fieldCount] = i;
                        data->fieldType[data->fieldCount] = 'a';
                        data->fieldCount++;
                    }
                    else if(numeric)
                    {
                        data->fieldPosition[data->fieldCount] = i;
                        data->fieldType[data->fieldCount] = 'n';
                        data->fieldCount++;
                    }
                }
                if(!(alpha || numeric))
                {
                    data->buffer[i] = '\0';
                    current = '\0';
                }
                prev = current;
    }
    return;
}

// function to return the value of a field requested if the field number is in range or NULL otherwise.
char* getFieldString(USER_DATA* data, uint8_t fieldNumber)
{
    if (fieldNumber <= data->fieldCount)
    {
        return &data->buffer[data->fieldPosition[fieldNumber]];
    }
    else
    {
        return NULL;
    }

}

// function to return the integer value of the field if the field number is in range and the field type is numeric or 0 otherwise.
int32_t getFieldInteger(USER_DATA* data, uint8_t fieldNumber)
{
    // Check if fieldNumber is within range and if the field type is numeric
        if (fieldNumber > data->fieldCount || data->fieldType[fieldNumber] != 'n')
        {
            return 0; // Return NULL if fieldNumber is out of range or non numeric
        }
        else
        {
            //char* str = &data->buffer[data->fieldPosition[fieldNumber]]; //get the field addy
            return atoi(&data->buffer[data->fieldPosition[fieldNumber]]);
        }
}

bool strComp(char strA[], char strB[])
{
    int i;
    for (i = 0; strA[i] != 0; i++)
    {
        if (strA[i] != strB[i])
            return false;
    }
    return true;
}

// function which returns true if the command matches the first field and the number of arguments (excluding the command field) is greater than or equal to the requested number of minimum arguments.
bool isCommand(USER_DATA* data, const char strCommand[], uint8_t minArguments)
{
    // check if command matches the first field
    char* firstField = getFieldString(data, 0);
    if(!(strComp(strCommand, firstField)))
    {
        return false;
    }

    // check if number of arguments (-command) is >= requested min arguments
    if ((data->fieldCount - 1) < minArguments)
    {
        return false;     // Return false if there aren't enough args
    }

    return true; // if it hasn't returned false then it has a matching command and enough args

}
