import { integrateTrajectory } from "../shared/simulation.js";

function assertClose(actual, expected, tolerance) {
  if (Math.abs(actual - expected) > tolerance) {
    throw new Error(`Expected ${expected}, received ${actual}.`);
  }
}

export function runSimulationTests() {
  const exponential = integrateTrajectory({
    derivative: (_time, state) => [state[0]],
    initialState: [1],
    endTime: 2,
  });
  assertClose(exponential.samples.at(-1).state[0], Math.exp(2), 1e-7);

  const switched = integrateTrajectory({
    derivative: (_time, _state, segment) => [[1, 2, -1][segment]],
    initialState: [0],
    endTime: 15,
    breakpoints: [12, 2],
  });
  assertClose(switched.samples.at(-1).state[0], 19, 1e-7);

  const stopped = integrateTrajectory({
    derivative: () => [1],
    initialState: [0],
    endTime: 5,
    stopEvent: (_time, state) => state[0] - 2.37,
  });
  if (!stopped.stopped) throw new Error("Stop event was not detected.");
  assertClose(stopped.samples.at(-1).time, 2.37, 1e-8);
  assertClose(stopped.samples.at(-1).state[0], 2.37, 1e-8);

  let rejected = false;
  try {
    integrateTrajectory({
      derivative: () => [NaN],
      initialState: [0],
      endTime: 1,
    });
  } catch (error) {
    rejected = error instanceof Error && error.message.includes("derivative");
  }
  if (!rejected) throw new Error("Non-finite derivatives must be rejected.");
}
