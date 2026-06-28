#ifndef PLANT_SIMULATION_
#define PLANT_SIMULATION_

void temp_pwm_creator(float vref, float vt);
float inverter_plant (int* swt_out_from_ctr, float vt);

#endif
