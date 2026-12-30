import {
  DEFAULT_PARAMS,
  buildViewModel,
  formatCompositeCsv,
  simulateCompositeAdaptive,
} from "../composite-adaptive/simulation.js";

function assert(condition, message) {
  if (!condition) throw new Error(message);
}

export function runCompositeAdaptiveTests() {
  const params = { ...DEFAULT_PARAMS };
  const { traditional, composite } = simulateCompositeAdaptive(params);
  assert(!traditional.stopped && !composite.stopped, "Default composite runs must complete.");

  // Check exact IIR filter regression identity u_f = Y_f * theta
  let maxFilterErr = 0;
  for (const s of composite.samples) {
    const [x, , , yf1, yf2, uf1] = s.state;
    const uf = uf1 + params.beta * x - params.beta * Math.exp(-params.beta * s.time) * params.x0;
    const err = Math.abs(uf - (yf1 * params.theta1 + yf2 * params.theta2));
    if (err > maxFilterErr) maxFilterErr = err;
  }
  assert(maxFilterErr < 1e-4, `IIR filter identity error too large: ${maxFilterErr}.`);

  const lt = traditional.samples[traditional.samples.length - 1].state;
  const lc = composite.samples[composite.samples.length - 1].state;
  assert(Math.abs(Math.sin(params.endTime) - lt[0]) < 0.25, "Traditional tracking must stay close.");
  assert(Math.abs(Math.sin(params.endTime) - lc[0]) < 0.25, "Composite tracking must stay close.");

  const csvLines = formatCompositeCsv(params, traditional, composite).trimEnd().split("\r\n");
  assert(csvLines.length > 200, "Composite CSV should contain uniformly sampled trajectory rows.");

  const vm = buildViewModel(params);
  assert(vm.plots.length === 2 && vm.tableRows.length === 2, "Expected 2 plots and 2 summary rows.");
  assert(vm.plots[0].yScale === "log" && vm.plots[1].yScale === "log", "Expected semilog plots by default.");
}
