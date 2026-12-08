#pragma once
// Plain C++ coulomb counter (no ESP-IDF dependencies).
// Current convention: NEGATIVE while discharging, POSITIVE while charging.
struct CoulombCounter {
  double soc;          // 0..1, clamped
  double capacity_as;  // full capacity in ampere-seconds
  double net_as;       // net charge since start in A*s (negative = net discharged)
  double max_gap_s;    // do not integrate across gaps longer than this
  float  last_i;       // previous current sample (for the trapezoid rule)
  bool   have_last;
};

void cc_init(CoulombCounter *c, float capacity_ah, float soc_init, float max_gap_s);

// i_a: current in A (negative = discharging), dt_s: seconds since the previous call.
// The first call, or a gap longer than max_gap_s, only stores the sample.
void cc_update(CoulombCounter *c, float i_a, float dt_s);
