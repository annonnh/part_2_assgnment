#include "plant.h"
#include <math.h>
#include <stdbool.h>
#include "shared_vars.h"
#include "board.h"

// Plant defines
//__________________________________________________________________
#define FS    15e6f
#define TS    (1.0f/FS)   // = 6.67e-8 seconds

/* Filtro */
#define L1 3e-3f
#define L2 3e-3f
#define R1 0.0377f
#define R2 0.0377f

/* Equivalentes */
#define LEQ (L1 + L2)
#define REQ (R1 + R2)

// Coeficientes de Tustin
#define A ((2.0f*LEQ - REQ*TS)/(2.0f*LEQ + REQ*TS))
#define B (TS/(2.0f*LEQ + REQ*TS))
//__________________________________________________________________

// Controleller defines (second controller part)
//__________________________________________________________________
// Parâmetros do PWM
#define FCLK 15e6f
#define FSW 20000.0f
#define VDC 400.0f
//__________________________________________________________________

void temp_pwm_creator(float vref, float vt)
{
    //____________________________________________________________________
    // PWM variables
    static int N = (int)(FCLK / FSW / 2);
    static int M = (int)(FCLK / FSW);           // FCLK ticks per control period = FCLK/FSW
    static int count = 0; 
    static int dir = 1;
    static float carrier = 0;

    //static int ctrl_count;  // counts FCLK ticks per control period
    static int ctrl_tick = 0;

    // PWM outputs
    static int swt_output[4] = {0};
    static int S1, S2, S3, S4 = 0;
    static bool sync_controller = false;
    //_____________________________________________________________________

    // 1. PWM CARRIER GENERATION (Runs every single FCLK step)
    count += dir;
    if (count >= N) { count = N; dir = -1; }
    else if (count <= 0) { count = 0; dir = 1; }
    carrier = 2.0f * ((float)count / (float)N) - 1.0f;
    
    // 2. GATED CONTROL LOOP (Only communicates every 750 steps = 20kHz)
    ctrl_tick++;

    if (ctrl_tick >= M)
    { 
        ctrl_tick = 0;
        sync_controller = true;
    }

   // if (sync_controller)
    //{
        // 3. APPLY SWITCHING STATES (Evaluated every step using the current vref)
        S1 = (vref >= carrier);
        S2 = !S1;
        S3 = (-vref >= carrier);
        S4 = !S3;

        /*
        swt_output[0] = S1;
        swt_output[1] = S2;
        swt_output[2] = S3;
        swt_output[3] = S4;
        */

        // Write to GPIO outputs
        GPIO_writePin(s1Out, S1);
        GPIO_writePin(s2Out, S2);
        GPIO_writePin(s3Out, S3);
        GPIO_writePin(s4Out, S4);

        // Read back from GPIO inputs (through jumper wires)
        swt_output[0] = (int)GPIO_readPin(s1Input);
        swt_output[1] = (int)GPIO_readPin(s2Input);
        swt_output[2] = (int)GPIO_readPin(s3Input);
        swt_output[3] = (int)GPIO_readPin(s4Input);

        sync_controller = false;
    //}
    
    input[1] = inverter_plant(swt_output, vt);
    //return swt_output;
}

float inverter_plant (int* swt_out_from_ctr, float vt)
{
    static float va = 0.0f;
    static float vb = 0.0f;

    static float vinv = 0.0f;

    /* estados Tustin */
    static float i_k  = 0.0f;
    static float i_k1 = 0.0f;
    static float u_k  = 0.0f;
    static float u_k1 = 0.0f;

    //__________________________________________________________________
    // Tensão do braço esquerdo
    //
    // va = +(Vdc/2) quando S1=1 e S2=0
    // va = -(Vdc/2) quando S1=0 e S2=1

    va = (VDC/2.0)*(swt_out_from_ctr[0] - swt_out_from_ctr[1]);

    //__________________________________________________________________
    // Tensão do braço direito
    vb = (VDC/2.0)*(swt_out_from_ctr[2] - swt_out_from_ctr[3]);
    //__________________________________________________________________

    // Tensão diferencial do inversor
    vinv = va - vb;
    //__________________________________________________________________

    // Entrada do sistema
    u_k = vinv - vt;
    //__________________________________________________________________

    // Método de Tustin
    i_k = A*i_k1 + B*(u_k + u_k1);
    //__________________________________________________________________
    
    // Atualização de estados
    i_k1 = i_k;
    u_k1 = u_k;
    //__________________________________________________________________

    // Write current to DAC
    // Scale i_k: [-I_MAX, +I_MAX] → [0, 4095]
    float dac_f = DAC_MIDPOINT + i_k * DAC_SCALE;
    // Clamp to valid range
    if (dac_f > 4095.0f) dac_f = 4095.0f;
    if (dac_f < 0.0f)    dac_f = 0.0f;
    DAC_setShadowValue(DAC0_BASE, (uint16_t)dac_f);
    
    return i_k;
}
