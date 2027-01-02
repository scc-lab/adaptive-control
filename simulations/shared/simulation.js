import { Dopri } from "./vendor/dopri-1.0.1.js";

export function integrateTrajectory({
  derivative,
  initialState,
  endTime,
  startTime = 0,
  breakpoints = [],
  stopEvent = null,
  relativeTolerance = 1e-8,
  absoluteTolerance = 1e-10,
  maxStep = 0.02,
  maxSteps = 1e4,
}) {
  if (!Number.isFinite(startTime) || !Number.isFinite(endTime) || endTime <= startTime ||
      !Array.isArray(initialState) || initialState.length === 0 ||
      initialState.some((value) => !Number.isFinite(value)) ||
      !Number.isFinite(maxStep) || maxStep <= 0 ||
      !Number.isFinite(maxSteps) || maxSteps < 1 ||
      !Number.isFinite(relativeTolerance) || relativeTolerance <= 0 ||
      !Number.isFinite(absoluteTolerance) || absoluteTolerance <= 0 ||
      typeof derivative !== "function" ||
      (stopEvent !== null && typeof stopEvent !== "function")) {
    throw new Error("Invalid integration settings.");
  }
  const switches = [...breakpoints].sort((a, b) => a - b);
  if (switches.some((time, i) =>
    !Number.isFinite(time) || time <= startTime || time >= endTime ||
    (i > 0 && time === switches[i - 1])
  )) {
    throw new Error("Breakpoints must be distinct times inside the integration interval.");
  }

  function eventValue(time, state) {
    const value = stopEvent(time, state);
    if (!Number.isFinite(value)) throw new Error("The stop event returned a non-finite value.");
    return value;
  }

  const samples = [{ time: startTime, state: [...initialState] }];
  if (stopEvent && eventValue(startTime, initialState) >= 0) {
    return { samples, stopped: true };
  }

  const boundaries = [startTime, ...switches, endTime];
  for (let segment = 0; segment < boundaries.length - 1; segment++) {
    const segmentStart = boundaries[segment];
    const segmentEnd = boundaries[segment + 1];
    const rhs = (time, state, result) => {
      const values = derivative(time, state, segment);
      if (!Array.isArray(values) || values.length !== initialState.length ||
          values.some((value) => !Number.isFinite(value))) {
        throw new Error("The derivative returned an invalid state.");
      }
      values.forEach((value, i) => { result[i] = value; });
    };
    const solver = new Dopri(rhs, initialState.length, {
      atol: absoluteTolerance,
      rtol: relativeTolerance,
      stepSizeMax: maxStep,
      maxSteps,
      tcrit: [segmentEnd],
    });
    solver.initialise(segmentStart, samples[samples.length - 1].state);
    let processed = 0;
    let target = segmentStart;
    while (target < segmentEnd) {
      target = Math.min(segmentEnd, target + 5 * maxStep);
      const solution = solver.run(target);
      const steps = solver.getHistory().slice(processed);
      processed += steps.length;
      const times = steps.map((step) => step.t + step.h);
      const states = solution(times);
      for (let i = 0; i < times.length; i++) {
        const time = times[i];
        const state = states[i];
        if (state.some((value) => !Number.isFinite(value))) {
          throw new Error("The solver produced a non-finite state.");
        }
        if (stopEvent && eventValue(time, state) >= 0) {
          let left = samples[samples.length - 1].time;
          let right = time;
          while (right - left > 1e-9) {
            const middle = (left + right) / 2;
            if (eventValue(middle, solution([middle])[0]) >= 0) right = middle;
            else left = middle;
          }
          samples.push({ time: right, state: solution([right])[0] });
          return { samples, stopped: true };
        }
        samples.push({ time, state });
      }
    }
  }
  return { samples, stopped: false };
}
