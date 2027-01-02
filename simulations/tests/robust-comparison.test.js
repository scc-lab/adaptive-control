import {
  DEFAULT_PARAMS,
  buildViewModel,
  formatRobustCsv,
  simulateRobustComparison,
} from "../robust-comparison/simulation.js";

function assert(condition, message) {
  if (!condition) throw new Error(message);
}

export function runRobustComparisonTests() {
  // Zero disturbance: sigma-mod retains bias while projection & memory converge
  const p0 = { ...DEFAULT_PARAMS, distAmp: 0, endTime: 30 };
  const r0 = simulateRobustComparison(p0);
  assert(!r0.sigma.stopped && !r0.proj.stopped && !r0.memory.stopped, "Zero-disturbance runs must complete.");
  const errOf = (res) => Math.abs(2 - res.samples[res.samples.length - 1].state[1]);
  assert(errOf(r0.sigma) > 0.2, `sigma-mod should retain bias when d=0, got ${errOf(r0.sigma)}.`);
  assert(errOf(r0.proj) < 0.02, `Projection should converge when d=0, got ${errOf(r0.proj)}.`);
  assert(errOf(r0.memory) < 1e-4, `Memory mod should converge rapidly when d=0, got ${errOf(r0.memory)}.`);

  // Biased disturbance: all three stay bounded
  const p1 = { ...DEFAULT_PARAMS, distAmp: 1, endTime: 40 };
  const r1 = simulateRobustComparison(p1);
  assert(!r1.sigma.stopped && !r1.proj.stopped && !r1.memory.stopped, "Disturbed runs must stay bounded.");
  const maxProj = Math.max(...r1.proj.samples.map((s) => Math.abs(s.state[1])));
  assert(maxProj <= p1.projBound + 0.05, `Projection exceeded bound ${p1.projBound}: ${maxProj}.`);

  const csvLines = formatRobustCsv(p0, r0).trimEnd().split("\r\n");
  assert(csvLines[0].includes("theta_tilde_memory") && csvLines.length > 300, "Unexpected robust-comparison CSV.");

  const vm = buildViewModel(p0);
  assert(vm.plots.length === 2 && vm.plots[0].yScale === "log", "Expected 2 semilog plots.");
}
