#pragma once
bool soc_init();
// v [V], i [A, NEGATIVE while discharging], t [degC]. Call once per second.
// Returns true and sets *soc (0..1) when the model ran.
bool soc_update(float v, float i, float t, float *soc);
