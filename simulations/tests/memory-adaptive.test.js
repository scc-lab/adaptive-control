import {
  DEFAULT_PARAMS,
  buildViewModel,
  formatMemoryCsv,
  simulateMemoryAdaptive,
  sym2x2Eigenvalues,
} from "../memory-adaptive/simulation.js";

function assert(condition, message) {
  if (!condition) throw new Error(message);
}

export function runMemoryAdaptiveTests() {
  // Check closed-form 2x2 symmetric eigenvalues
  const [l1, l2] = sym2x2Eigenvalues(3, 1, 3);
  assert(Math.abs(l1 - 2) < 1e-12 && Math.abs(l2 - 4) < 1e-12, "Eigenvalues of [[3,1],[1,3]] must be 2 and 4.");

  const t0 = Date.now();
  const params = { ...DEFAULT_PARAMS, refType: "const", paramJump: false };
  const { traditional, composite, memory } = simulateMemoryAdaptive(params);
  const elapsed = Date.now() - t0;
  assert(elapsed < 400, `Memory simulation took too long: ${elapsed} ms.`);
  assert(!traditional.stopped && !composite.stopped && !memory.stopped, "All three runs must complete.");

  const normErr = (res) => {
    const s = res.samples[res.samples.length - 1].state;
    return Math.hypot(params.theta1 - s[1], params.theta2 - s[2]);
  };
  const errTrad = normErr(traditional);
  const errComp = normErr(composite);
  const errMem = normErr(memory);
  assert(errMem < 0.05, `Memory controller must converge on constant ref with IE, got ${errMem}.`);
  assert(errMem < errTrad && errMem < errComp, "Memory must beat traditional and composite on IE test.");
  assert(memory.stackUpdates > 0 && memory.finalMinEig >= 1e-5, "History stack should populate and meet eigenvalue target.");

  // Check midpoint parameter jump scenario
  const jumpParams = { ...DEFAULT_PARAMS, refType: "sin", paramJump: true };
  const jumped = simulateMemoryAdaptive(jumpParams);
  assert(!jumped.memory.stopped, "Midpoint jump simulation must complete cleanly.");

  const csvLines = formatMemoryCsv(params, traditional, composite, memory).trimEnd().split("\r\n");
  assert(csvLines[0].includes("theta1_hat_memory") && csvLines[0].includes("theta1_hat_composite") && csvLines[0].includes("theta1_hat_traditional"), "CSV must include all three controllers.");

  const vm = buildViewModel(params);
  assert(vm.plots.length === 3 && vm.tableRows.length === 3, "Expected 3 plots and 3 summary rows.");
}
