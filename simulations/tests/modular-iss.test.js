import {
  DEFAULT_PARAMS,
  buildViewModel,
  formatModularIssCsv,
  simulateModularIss,
} from "../modular-iss/simulation.js";

function assert(condition, message) {
  if (!condition) throw new Error(message);
}

export function runModularIssTests() {
  const params = { ...DEFAULT_PARAMS };
  const runs = simulateModularIss(params);
  assert(!runs.off.stopped && !runs.iir.stopped && !runs.mre.stopped, "All modular ISS runs must complete.");

  // Check exact IIR filter identity w_f = Y_f * theta on IIR run
  let maxFiltErr = 0;
  for (const s of runs.iir.samples) {
    const [x1, , , yf, wf1] = s.state;
    const wf = wf1 + params.beta * x1 - params.beta * Math.exp(-params.beta * s.time) * params.x1_0;
    const err = Math.abs(wf - yf * params.theta);
    if (err > maxFiltErr) maxFiltErr = err;
  }
  assert(maxFiltErr < 1e-4, `Modular ISS IIR filter error too large: ${maxFiltErr}.`);

  const x1Off = Math.abs(runs.off.samples[runs.off.samples.length - 1].state[0]);
  const x1Iir = Math.abs(runs.iir.samples[runs.iir.samples.length - 1].state[0]);
  const x1Mre = Math.abs(runs.mre.samples[runs.mre.samples.length - 1].state[0]);
  const thMre = Math.abs(params.theta - runs.mre.samples[runs.mre.samples.length - 1].state[2]);

  assert(x1Off > 0.5 && x1Off < 10, `Adaptation OFF should stay bounded with nonzero error, got ${x1Off}.`);
  assert(x1Iir < 1e-4, `IIR gradient should regulate x1 -> 0, got ${x1Iir}.`);
  assert(x1Mre < 1e-4 && thMre < 1e-4, `IIR+MRE should drive x1 and theta_tilde -> 0, got x1=${x1Mre}, th=${thMre}.`);

  const csvLines = formatModularIssCsv(params, runs).trimEnd().split("\r\n");
  assert(csvLines[0].includes("theta_tilde_mre") && csvLines.length > 250, "Unexpected modular-iss CSV.");

  const vm = buildViewModel(params);
  assert(vm.plots.length === 3 && vm.plots[0].yScale === "log", "Expected 3 semilog plots.");
}
