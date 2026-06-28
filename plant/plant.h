#ifndef PLANT_SIMULATION_
#define PLANT_SIMULATION_

#define I_MAX        20.0f
#define DAC_MIDPOINT 2048.0f
#define DAC_SCALE    (4095.0f / (2.0f * I_MAX))

void temp_pwm_creator(float vref, float vt);
float inverter_plant (int* swt_out_from_ctr, float vt);

#endif
