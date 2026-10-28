#include "policy.h"
#include <math.h>

void policyForward(const float obs[POLICY_OBS_DIM], float act[POLICY_ACT_DIM]) {
  float h0[POLICY_HIDDEN], h1[POLICY_HIDDEN];

  for (int i = 0; i < POLICY_HIDDEN; i++) {
    float s = POLICY_B0[i];
    for (int j = 0; j < POLICY_OBS_DIM; j++) s += POLICY_W0[i][j] * obs[j];
    h0[i] = tanhf(s);
  }
  for (int i = 0; i < POLICY_HIDDEN; i++) {
    float s = POLICY_B1[i];
    for (int j = 0; j < POLICY_HIDDEN; j++) s += POLICY_W1[i][j] * h0[j];
    h1[i] = tanhf(s);
  }
  for (int i = 0; i < POLICY_ACT_DIM; i++) {
    float s = POLICY_B2[i];
    for (int j = 0; j < POLICY_HIDDEN; j++) s += POLICY_W2[i][j] * h1[j];
    act[i] = s;
  }
}

float policySelfTest() {
  float worst = 0.0f;
  float act[POLICY_ACT_DIM];
  for (int t = 0; t < POLICY_N_TESTS; t++) {
    policyForward(POLICY_TEST_OBS[t], act);
    for (int i = 0; i < POLICY_ACT_DIM; i++) {
      float e = fabsf(act[i] - POLICY_TEST_ACT[t][i]);
      if (e > worst) worst = e;
    }
  }
  return worst;
}
