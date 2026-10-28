#ifndef POLICY_H
#define POLICY_H

#include "policy_weights.h"

// Actor network forward pass: obs -> action mean (not clipped).
void policyForward(const float obs[POLICY_OBS_DIM], float act[POLICY_ACT_DIM]);

// Runs the exported test vectors; returns the max |error| vs. Python.
float policySelfTest();

#endif
