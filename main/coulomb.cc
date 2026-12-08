#include "coulomb.h"

void cc_init(CoulombCounter *c, float capacity_ah, float soc_init, float max_gap_s) {
  c->capacity_as = (double)capacity_ah * 3600.0;
  c->soc = soc_init < 0.0f ? 0.0 : (soc_init > 1.0f ? 1.0 : (double)soc_init);
  c->net_as = 0.0;
  c->max_gap_s = max_gap_s;
  c->last_i = 0.0f;
  c->have_last = false;
}

void cc_update(CoulombCounter *c, float i_a, float dt_s) {
  if (!c->have_last || dt_s <= 0.0f || dt_s > c->max_gap_s) {
    c->last_i = i_a;
    c->have_last = true;
    return;
  }
  const double i_avg = 0.5 * ((double)c->last_i + (double)i_a);   // trapezoid
  const double dq = i_avg * (double)dt_s;                         // A*s, negative when discharging
  c->net_as += dq;
  c->soc += dq / c->capacity_as;
  if (c->soc < 0.0) c->soc = 0.0;
  if (c->soc > 1.0) c->soc = 1.0;
  c->last_i = i_a;
}
