import {
  DEFAULT_PARAMS,
  buildViewModel,
  formatRohrsCsv,
  simulateRohrs,
} from "../rohrs-counterexample/simulation.js";

function assert(condition, message) {
  if (!condition) throw new Error(message);
}

export function runRohrsTests() {
  // Default: nominal exact, unmodeled diverges past -17.03
  const def = simulateRohrs(DEFAULT_PARAMS);
  assert(!def.nominal.stopped, "Nominal plant must stay bounded.");
  assert(def.unmodeled.stopped, "Unmodeled plant must hit cutoff in Rohrs' instability preset.");
  const maxNomErr = Math.max(...def.nominal.samples.map((s) => Math.abs(s.state[0] - s.state[3])));
  assert(maxNomErr < 1e-6, `Nominal matching error should be ~0, got ${maxNomErr}.`);
  const lastUnm = def.unmodeled.samples[def.unmodeled.samples.length - 1];
  assert(lastUnm.time < 12, `Expected divergence before 12 s, got ${lastUnm.time}.`);
  assert(lastUnm.state[4] < -17.03, `Expected ky below stability boundary, got ${lastUnm.state[4]}.`);

  // Low frequency: both stay bounded
  const low = simulateRohrs({ ...DEFAULT_PARAMS, omega: 2 });
  assert(!low.nominal.stopped && !low.unmodeled.stopped, "Low-frequency reference should keep both bounded.");

  // With sigma-mod: stays bounded
  const sig = simulateRohrs({ ...DEFAULT_PARAMS, sigma: 0.2 });
  assert(!sig.unmodeled.stopped, "sigma-modification (0.2) should prevent divergence.");

  const csvLines = formatRohrsCsv(DEFAULT_PARAMS, def.nominal, def.unmodeled).trimEnd().split("\r\n");
  assert(csvLines[0].includes("ky_unmodeled") && csvLines.length > 500, "Unexpected Rohrs CSV.");

  const vm = buildViewModel(DEFAULT_PARAMS);
  assert(vm.plots.length === 2 && vm.plots[0].yScale === "log" && vm.plots[1].yScale === "linear", "Unexpected Rohrs plot specs.");
}
