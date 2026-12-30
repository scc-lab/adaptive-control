import * as creep from "../parameter-creep/simulation.js";
import * as sigmaCreep from "../sigma-mod-creep/simulation.js";
import * as sigmaGain from "../sigma-mod-gain/simulation.js";

function assert(condition, message) {
  if (!condition) throw new Error(message);
}

export function runSigmaModTests() {
  // Sim 4: Parameter creep (sigma = 0, biased bounded disturbance)
  const cRes = creep.simulateParameterCreep(creep.DEFAULT_PARAMS);
  assert(!cRes.stopped, "Parameter creep default run must complete.");
  const cMid = cRes.samples[Math.floor(cRes.samples.length / 2)].state[1];
  const cEnd = cRes.samples[cRes.samples.length - 1].state[1];
  assert(cMid > 4 && cEnd > cMid + 2, `Expected steady creep, got mid=${cMid}, end=${cEnd}.`);
  assert(creep.buildViewModel(creep.DEFAULT_PARAMS).plots.length === 2, "Expected 2 plots for parameter-creep.");

  // Sim 5: sigma-modification arrests creep
  const scRes = sigmaCreep.simulateSigmaModCreep(sigmaCreep.DEFAULT_PARAMS);
  assert(!scRes.unmodified.stopped && !scRes.modified.stopped, "sigma-mod-creep runs must complete.");
  const hat0 = scRes.unmodified.samples[scRes.unmodified.samples.length - 1].state[1];
  const hatMod = scRes.modified.samples[scRes.modified.samples.length - 1].state[1];
  assert(hatMod < hat0 * 0.4, `Expected sigma-mod (${hatMod}) well below unmodified (${hat0}).`);
  assert(sigmaCreep.buildViewModel(sigmaCreep.DEFAULT_PARAMS).plots.length === 2, "Expected 2 plots for sigma-mod-creep.");

  // Sim 6: Gain sweep reduces |x| without eliminating |theta_tilde|
  const sgRuns = sigmaGain.simulateSigmaModGain(sigmaGain.DEFAULT_PARAMS);
  assert(sgRuns.length === 4, "Expected 4 gain runs.");
  const tailX = sgRuns.map(({ result }) => {
    const half = result.samples[result.samples.length - 1].time / 2;
    let m = 0;
    for (const s of result.samples) {
      if (s.time >= half && Math.abs(s.state[0]) > m) m = Math.abs(s.state[0]);
    }
    return m;
  });
  for (let i = 1; i < tailX.length; i++) {
    assert(tailX[i] < tailX[i - 1], `Tail max |x| must decrease with K: ${tailX}.`);
  }
  const finalTilde = sgRuns.map(({ result }) =>
    Math.abs(2 - result.samples[result.samples.length - 1].state[1])
  );
  assert(finalTilde[3] > 1.0, `Expected large |theta_tilde| at K=200, got ${finalTilde[3]}.`);
  const sgVm = sigmaGain.buildViewModel(sigmaGain.DEFAULT_PARAMS);
  assert(sgVm.plots.length === 2, "Expected 2 plots for sigma-mod-gain.");
  assert(sgVm.plots[0].yScale === "log" && sgVm.plots[1].yScale === "log", "Expected semilog plots by default.");
}
