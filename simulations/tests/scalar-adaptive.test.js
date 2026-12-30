import {
  DEFAULT_PARAMS,
  buildViewModel,
  formatScalarAdaptiveCsv,
  simulateScalarAdaptive,
  summarizeScalarAdaptive,
} from "../scalar-adaptive/simulation.js";

function assert(condition, message) {
  if (!condition) throw new Error(message);
}

export function runScalarAdaptiveTests() {
  const params = { ...DEFAULT_PARAMS };
  const { samples, stopped } = simulateScalarAdaptive(params);
  assert(!stopped, "Default scalar adaptive simulation must not stop early.");

  // Check closed-form invariant from Module 1 (@eq-star)
  const invariant = (s) => {
    const [x, th] = s.state;
    return 0.5 * x * x - (params.theta - params.k) * th + 0.5 * th * th;
  };
  const c0 = invariant(samples[0]);
  for (let i = 1; i < samples.length; i++) {
    assert(
      Math.abs(invariant(samples[i]) - c0) < 1e-6,
      `Invariant drift exceeded 1e-6 at t=${samples[i].time}.`
    );
    assert(
      samples[i].state[1] >= samples[i - 1].state[1] - 1e-12,
      "theta_hat must be monotonically nondecreasing."
    );
  }

  const last = samples[samples.length - 1];
  assert(Math.abs(last.state[0]) < 1e-3, "State x(t) must decay near zero.");
  const expectedInf =
    params.theta -
    params.k +
    Math.sqrt(Math.pow(params.theta - params.k - params.thetaHat0, 2) + params.x0 * params.x0);
  assert(Math.abs(last.state[1] - expectedInf) < 1e-3, "theta_hat must approach theoretical limit.");
  assert(Math.abs(last.state[1] - params.theta) > 1.0, "Default case should show theta_hat != theta.");

  const summary = summarizeScalarAdaptive(params, samples, stopped);
  assert(summary.length >= 2 && summary[0][0].includes("Start"), "Summary must include Start.");
  assert(summary[summary.length - 1][0].includes("End"), "Summary must include End.");

  const csvLines = formatScalarAdaptiveCsv(params, samples).trimEnd().split("\r\n");
  assert(csvLines.length === samples.length + 1, "CSV must include header plus every sample.");
  assert(csvLines[0] === "time_seconds,x,theta_hat,theta_true,theta_tilde,control_u", "Unexpected CSV header.");

  const vm = buildViewModel(params);
  assert(vm.plots.length === 2, "Expected 2 plots for scalar-adaptive.");
}
