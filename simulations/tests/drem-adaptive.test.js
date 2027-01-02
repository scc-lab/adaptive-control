import {
  DEFAULT_PARAMS,
  buildViewModel,
  formatDremCsv,
  simulateDremAdaptive,
} from "../drem-adaptive/simulation.js";

function assert(condition, message) {
  if (!condition) throw new Error(message);
}

export function runDremAdaptiveTests() {
  const t0 = Date.now();
  const params = { ...DEFAULT_PARAMS };
  const { cl, drem } = simulateDremAdaptive(params);
  const elapsed = Date.now() - t0;
  assert(elapsed < 400, `DREM simulation took too long: ${elapsed} ms.`);
  assert(!cl.stopped && !drem.stopped, "Both CL and DREM runs must complete.");

  let maxInc1Cl = 0;
  let maxInc2Cl = 0;
  let maxInc1D = 0;
  let maxInc2D = 0;
  for (let i = 1; i < cl.samples.length; i++) {
    const d1 = Math.abs(params.theta1 - cl.samples[i].state[1]) - Math.abs(params.theta1 - cl.samples[i - 1].state[1]);
    const d2 = Math.abs(params.theta2 - cl.samples[i].state[2]) - Math.abs(params.theta2 - cl.samples[i - 1].state[2]);
    if (d1 > maxInc1Cl) maxInc1Cl = d1;
    if (d2 > maxInc2Cl) maxInc2Cl = d2;
  }
  for (let i = 1; i < drem.samples.length; i++) {
    const d1 = Math.abs(params.theta1 - drem.samples[i].state[1]) - Math.abs(params.theta1 - drem.samples[i - 1].state[1]);
    const d2 = Math.abs(params.theta2 - drem.samples[i].state[2]) - Math.abs(params.theta2 - drem.samples[i - 1].state[2]);
    if (d1 > maxInc1D) maxInc1D = d1;
    if (d2 > maxInc2D) maxInc2D = d2;
  }
  assert(maxInc1Cl > 0.5 && maxInc2Cl > 0.5, "CL should show non-monotonic component transients.");
  assert(maxInc1D < 1e-4 && maxInc2D < 1e-4, `DREM must be componentwise monotone, got (${maxInc1D}, ${maxInc2D}).`);

  const ld = drem.samples[drem.samples.length - 1].state;
  assert(Math.hypot(params.theta1 - ld[1], params.theta2 - ld[2]) < 1e-4, "DREM must converge accurately.");

  const csvLines = formatDremCsv(params, cl, drem).trimEnd().split("\r\n");
  assert(csvLines[0].includes("theta_tilde_1_drem") && csvLines.length > 200, "Unexpected DREM CSV.");

  const vm = buildViewModel(params);
  assert(vm.plots.length === 3 && vm.plots[0].yScale === "log", "Expected 3 semilog plots for DREM.");
}
