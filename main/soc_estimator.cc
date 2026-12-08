#include "soc_estimator.h"
#include "soc_constants.h"
#include "soc_model.h"
#include <math.h>
#include <stdint.h>
#include "tensorflow/lite/micro/micro_interpreter.h"
#include "tensorflow/lite/micro/micro_mutable_op_resolver.h"
#include "tensorflow/lite/micro/schema/schema_generated.h"

namespace {
constexpr int kArenaSize = 8 * 1024;
alignas(16) uint8_t g_arena[kArenaSize];
tflite::MicroMutableOpResolver<3> g_resolver;
tflite::MicroInterpreter *g_interp = nullptr;
TfLiteTensor *g_in = nullptr, *g_out = nullptr;

float bufV[SOC_WINDOW], bufI[SOC_WINDOW], bufP[SOC_WINDOW];
int g_head = 0, g_count = 0;

float mean_of(const float *b) {
  int n = g_count < SOC_WINDOW ? g_count : SOC_WINDOW;
  float s = 0;
  for (int k = 0; k < n; k++) s += b[k];
  return s / n;
}
float clamp01(float x) { return x < 0 ? 0 : (x > 1 ? 1 : x); }
}  // namespace

bool soc_init() {
  const tflite::Model *model = tflite::GetModel(soc_model);
  g_resolver.AddFullyConnected();
  g_resolver.AddRelu();
  g_resolver.AddReshape();
  static tflite::MicroInterpreter interp(model, g_resolver, g_arena, kArenaSize);
  g_interp = &interp;
  if (g_interp->AllocateTensors() != kTfLiteOk) return false;
  g_in = g_interp->input(0);
  g_out = g_interp->output(0);
  return true;
}

bool soc_update(float v, float i, float t, float *soc) {
  float p = v * i;
  bufV[g_head] = v; bufI[g_head] = i; bufP[g_head] = p;
  g_head = (g_head + 1) % SOC_WINDOW;
  g_count++;

  // Same order as training: V, I, T, P, V avg, I avg, P avg
  float f[7] = {v, i, t, p, mean_of(bufV), mean_of(bufI), mean_of(bufP)};

  const float sc = g_in->params.scale;
  const int zp = g_in->params.zero_point;
  for (int k = 0; k < 7; k++) {
    float x = clamp01((f[k] - SOC_FEAT_MIN[k]) / (SOC_FEAT_MAX[k] - SOC_FEAT_MIN[k]));
    int q = (int)lroundf(x / sc) + zp;
    g_in->data.int8[k] = (int8_t)(q < -128 ? -128 : (q > 127 ? 127 : q));
  }
  if (g_interp->Invoke() != kTfLiteOk) return false;

  float y = ((int)g_out->data.int8[0] - g_out->params.zero_point) * g_out->params.scale;
  *soc = clamp01(y * (SOC_MAX - SOC_MIN) + SOC_MIN);
  return true;
}
