import {
  DEFAULT_PARAMS,
  buildViewModel,
  formatRlsCsv,
  frobeniusNorm,
  simulateRlsAdaptive,
  sym2x2Eigenvalues,
} from "../rls-adaptive/simulation.js";

function assert(condition, message) {
  if (!condition) throw new Error(message);
}

export function runRlsAdaptiveTests() {
  const params = { ...DEFAULT_PARAMS };
  const { composite, rls } = simulateRlsAdaptive(params);
  assert(!composite.stopped && !rls.stopped, "Default RLS runs must complete.");

  // Check exact IIR filter identity u_f = Y_f * theta along RLS trajectory
  let maxFilterErr = 0;
  let minEigAll = Infinity;
  let maxFrobAll = 0;
  for (const s of rls.samples) {
    const [x, , , yf1, yf2, uf1, g11, g12, g22] = s.state;
    const uf = uf1 + params.betaFilt * x - params.betaFilt * Math.exp(-params.betaFilt * s.time) * params.x0;
    const err = Math.abs(uf - (yf1 * params.theta1 + yf2 * params.theta2));
    if (err > maxFilterErr) maxFilterErr = err;
    const [lMin] = sym2x2Eigenvalues(g11, g12, g22);
    const fn = frobeniusNorm(g11, g12, g22);
    if (lMin < minEigAll) minEigAll = lMin;
    if (fn > maxFrobAll) maxFrobAll = fn;
  }
  assert(maxFilterErr < 1e-4, `RLS IIR filter identity error too large: ${maxFilterErr}.`);
  assert(minEigAll > 0, `RLS Gamma must stay positive definite, got min eig ${minEigAll}.`);
  assert(
    maxFrobAll <= params.gammaMax + 1e-2,
    `RLS Gamma Frobenius norm exceeded bound: ${maxFrobAll} > ${params.gammaMax}.`
  );

  // RLS beats composite gradient decisively on default sinusoid
  const lc = composite.samples[composite.samples.length - 1].state;
  const lr = rls.samples[rls.samples.length - 1].state;
  const compErr = Math.hypot(params.theta1 - lc[1], params.theta2 - lc[2]);
  const rlsErr = Math.hypot(params.theta1 - lr[1], params.theta2 - lr[2]);
  assert(
    rlsErr < 0.25 && compErr > 1.5,
    `Expected RLS (${rlsErr}) to decisively beat composite gradient (${compErr}).`
  );

  // Pure RLS (beta = 0): covariance winds down
  const pure = simulateRlsAdaptive({ ...params, betaForget: 0 }).rls;
  const lp = pure.samples[pure.samples.length - 1].state;
  const [, lMaxPure] = sym2x2Eigenvalues(lp[6], lp[7], lp[8]);
  assert(lMaxPure < params.gamma0, `Pure RLS max eig (${lMaxPure}) should drop below gamma0 (${params.gamma0}).`);

  // Constant reference with forgetting: projection keeps ||Gamma||_F bounded
  const cConst = simulateRlsAdaptive({ ...params, refType: "const", betaForget: 0.3 }).rls;
  let maxConstFrob = 0;
  for (const s of cConst.samples) {
    const fn = frobeniusNorm(s.state[6], s.state[7], s.state[8]);
    if (fn > maxConstFrob) maxConstFrob = fn;
  }
  assert(
    maxConstFrob <= params.gammaMax + 1e-2,
    `Constant-reference RLS exceeded projection bound: ${maxConstFrob}.`
  );

  const csvLines = formatRlsCsv(params, composite, rls).trimEnd().split("\r\n");
  assert(csvLines.length > 350, "RLS CSV should contain uniformly sampled trajectory rows.");
  assert(csvLines[0].includes("lambda_min_gamma") && csvLines[0].includes("frob_norm_gamma"), "CSV header missing Gamma metrics.");

  const vm = buildViewModel(params);
  assert(vm.plots.length === 3 && vm.tableRows.length === 2, "Expected 3 plots and 2 summary rows.");
  assert(vm.plots[0].yScale === "log" && vm.plots[1].yScale === "log", "Expected semilog plots by default.");
}
