import {
  DEFAULT_PARAMS,
  buildViewModel,
  formatMemoryCsv,
  simulateMemoryAdaptive,
  sym2x2Eigenvalues,
} from "../memory-adaptive/simulation.js";
import { renderPlotSvg } from "../shared/svg.js";

function assert(condition, message) {
  if (!condition) throw new Error(message);
}

export function runMemoryAdaptiveTests() {
  // Check closed-form 2x2 symmetric eigenvalues
  const [l1, l2] = sym2x2Eigenvalues(3, 1, 3);
  assert(Math.abs(l1 - 2) < 1e-12 && Math.abs(l2 - 4) < 1e-12, "Eigenvalues of [[3,1],[1,3]] must be 2 and 4.");

  const t0 = Date.now();
  const params = { ...DEFAULT_PARAMS, refType: "const", paramJump: false, minEigExp: -3 };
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
  assert(errMem < 1e-3, `Memory controller must converge on constant ref with IE, got ${errMem}.`);
  assert(errMem < errTrad && errMem < errComp, "Memory must beat traditional and composite on IE test.");
  assert(memory.stackUpdates > 0 && memory.finalMinEig >= 1e-3, "History stack should populate and meet target.");

  // Check Algorithm 1 alertness phase transition on sin + midpoint jump
  const alertRun = simulateMemoryAdaptive({
    ...DEFAULT_PARAMS,
    refType: "sin",
    paramJump: true,
    minEigExp: -2,
    eigImprove: 1.05,
  }).memory;
  const staleRun = simulateMemoryAdaptive({
    ...DEFAULT_PARAMS,
    refType: "sin",
    paramJump: true,
    minEigExp: -0.5,
    eigImprove: 1.05,
  }).memory;
  const t1End = 2 * DEFAULT_PARAMS.theta1;
  const t2End = 0.5 * DEFAULT_PARAMS.theta2;
  const alertErr = Math.hypot(
    t1End - alertRun.samples[alertRun.samples.length - 1].state[1],
    t2End - alertRun.samples[alertRun.samples.length - 1].state[2]
  );
  const staleErr = Math.hypot(
    t1End - staleRun.samples[staleRun.samples.length - 1].state[1],
    t2End - staleRun.samples[staleRun.samples.length - 1].state[2]
  );
  assert(alertErr < 0.1 && alertRun.postJumpUpdates > 200, `Alert CL should recover: err=${alertErr}, upd=${alertRun.postJumpUpdates}`);
  assert(staleErr > 2.0 && staleRun.postJumpUpdates < 50, `High-threshold CL should lose alertness: err=${staleErr}, upd=${staleRun.postJumpUpdates}`);

  // Verify semilog SVG renderer handles exact zeros cleanly
  const svg = renderPlotSvg({
    title: "Zero test",
    yLabel: "|e|",
    yScale: "log",
    logFloor: 1e-6,
    endTime: 2,
    series: [{ name: "s", color: "#005a9c", points: [{ t: 0, y: 1 }, { t: 1, y: 0 }, { t: 2, y: 1e-4 }] }],
  });
  assert(!svg.includes("NaN") && !svg.includes("Infinity"), "Log SVG must not emit NaN or Infinity.");

  const csvLines = formatMemoryCsv(params, traditional, composite, memory).trimEnd().split("\r\n");
  assert(csvLines[0].includes("lambda_min_Y") && csvLines[0].includes("theta_tilde_norm_memory"), "CSV must include error norms and lambda_min_Y.");

  const vm = buildViewModel(params);
  assert(vm.plots.length === 3 && vm.tableRows.length === 3, "Expected 3 plots and 3 summary rows.");
  assert(vm.plots[0].yScale === "log" && vm.plots[1].yScale === "log" && vm.plots[2].yScale === "log", "Expected semilog plots by default.");
}
