//*********************************************
// Assignment 2 of Embedded Simulation Class.
// Autor: Anonmixs Amaro Afonso
//*********************************************

//
// Included Files
//
#include "driverlib.h"
#include "device.h"
#include "board.h"
#include "scicomm.h"
#include <math.h>
#include "controller/controller.h"
#include "gen_refs/gen_refs.h"
#include "plant/plant.h"

#define SAMPLE_RATE     10000.0f   // Hz — must match your timer period
#define SINE_FREQ       60.0f      // Hz
#define TWO_PI          6.28318530718f
#define BUFFER_SIZE  500           // ~5 complete 60 Hz cycles at 10 kHz

#define I_MAX        20.0f      // ±20A full scale
#define DAC_MIDPOINT 2048.0f    // 12-bit midpoint = zero current
#define DAC_SCALE    (4095.0f / (2.0f * I_MAX))  // counts per Amp

// Variables from CPU that CLA uses
#pragma DATA_SECTION(input,"CpuToCla1MsgRAM");
float input[3] = {0};

// Variables from CLA that CPU uses
#pragma DATA_SECTION(output, "Cla1ToCpuMsgRAM");
#pragma DATA_SECTION(e, "Cla1ToCpuMsgRAM");
#pragma DATA_SECTION(xe1, "Cla1ToCpuMsgRAM");
#pragma DATA_SECTION(xe2, "Cla1ToCpuMsgRAM");
#pragma DATA_SECTION(xv1, "Cla1ToCpuMsgRAM");
#pragma DATA_SECTION(xv2, "Cla1ToCpuMsgRAM");
#pragma DATA_SECTION(vref, "Cla1ToCpuMsgRAM");
#pragma DATA_SECTION(ctrl_count, "Cla1ToCpuMsgRAM");
float output[4] = {0};
float e   = 0.0f;
float xe1 = 0.0f; // e[k-1]
float xe2 = 0.0f; // e[k-2]
float xv1 = 0.0f; // vr[k-1]
float xv2 = 0.0f; // vr[k-2]
float vref = 0.0f;
int ctrl_count;  // counts FCLK ticks per control period

// flag to avoid CLA enter before a input value arrive.
bool receive_value = false;

// Variables to genarate references
float refs[2];
float Ts = 10e-6f;   // 10 µs control period
float t = 0.0f;

// Variables to generate sin waves (vt)
volatile float sine_buffer[BUFFER_SIZE];
volatile float sine_buffer_iref[BUFFER_SIZE];
volatile float sine_buffer_iinv[BUFFER_SIZE];
volatile uint16_t buf_index = 0;
static float phase = 0.0f;
float amplitude_vt = 311.1f;
float amplitude_iref = 1.0f;

void main(void)
{
        Device_init();

        Interrupt_initModule();

        Interrupt_initVectorTable();

        Board_init();
        EINT;
        ERTM;

        for(;;)
        {

        }
}

// CLA interrupt to calculate the control law of the conversor.
__interrupt void cla1Isr1(void)
{
    Interrupt_clearACKGroup(INT_myCLA01_INTERRUPT_ACK_GROUP);
}

// Creates the refereces of the converter (vt, ref)
__interrupt void INT_Gen_References_Waves_ISR(void)
{
    // 1. Read ADC — i_k from previous cycle via DAC→ADC loopback
    uint16_t raw = ADC_readResult(ADC0_RESULT_BASE, ADC_SOC_NUMBER0);

    // 2. Remove offset and scale back to Amps
    //    raw=2048 → 0A, raw=4095 → +I_MAX, raw=0 → -I_MAX
    input[1] = ((float)raw - DAC_MIDPOINT) / DAC_SCALE;

    // 3. Compute references
    float sample      = amplitude_vt   * sinf(phase);
    float sample_iref = amplitude_iref * sinf(phase);

    // 4. Store for graph tool
    sine_buffer_iinv[buf_index] = input[1];   // now shows real ADC reading
    buf_index++;
    if (buf_index >= BUFFER_SIZE) buf_index = 0;

    phase += TWO_PI * SINE_FREQ / SAMPLE_RATE;
    if (phase >= TWO_PI) phase -= TWO_PI;

    // 5. Feed references to controller
    input[2] = sample;
    input[0] = sample_iref;

    // 6. Run CLA controller → computes new vref
    CLA_forceTasks(myCLA0_BASE, CLA_TASKFLAG_1);
    while(CLA_getTaskRunStatus(myCLA0_BASE, CLA_TASK_1) == true);

    // 7. Run plant 1500x → writes new i_k to DAC at end of each call
    int i;
    for(i = 0; i < 1500; i++)
    {
        temp_pwm_creator(output[0], input[2]);
    }
    // DAC now holds the latest i_k — ADC will read it next cycle

    Interrupt_clearACKGroup(INT_Gen_References_Waves_INTERRUPT_ACK_GROUP);
}

__interrupt void INT_ADC0_1_ISR(void)
{
    ADC_clearInterruptStatus(ADC0_BASE, ADC_INT_NUMBER1);
    Interrupt_clearACKGroup(INT_ADC0_1_INTERRUPT_ACK_GROUP);
}

__interrupt void INT_myCPUTIMER1_ISR(void)
{
    uint16_t test = 2;
    DAC_setShadowValue(DAC0_BASE, (uint16_t) (test));
}
