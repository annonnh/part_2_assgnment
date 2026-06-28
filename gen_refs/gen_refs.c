#include <math.h>

#define PI      3.14159265358979323846f
#define FREQ    60.0f
#define OMEGA   (2.0f * PI * FREQ)

void gen_refs_to_plant(float t, float refs[2])
{
    refs[0] = 311.0f * (float)sinf(OMEGA * t);   // Voltage reference (V)
    refs[1] = 13.0f  * (float)sinf(OMEGA * t);   // Current reference (A)
}