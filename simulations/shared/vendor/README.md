# JavaScript solver

`dopri-1.0.1.js` is the unmodified browser module from
[`@reside-ic/dopri` 1.0.1](https://www.npmjs.com/package/@reside-ic/dopri),
distributed under the MIT license in `dopri-LICENCE`. The pinned package is
recorded in `package.json`; the module is included locally so the book does
not require npm or an external server when it is rendered or viewed.

The npm archive has SHA-512 integrity
`sha512-bUPnFUQ6dwhcp58Zl5y0zy7lxGFNFLUXO1cmIqq3oiNcgISclQb4dv5MOo09Ct9WEqvSU1uY+R93j6R6ipFV6A==`.

Simulations in `simulations/mit-rule` can import `integrateTrajectory` from
`../shared/simulation.js`.
Supply a derivative function, an initial state, and an end time. Optional
breakpoints restart the solver at known discontinuities; the derivative
receives the zero-based segment number. An optional stop-event function
terminates when its value crosses from negative to nonnegative. Events are
checked at accepted step endpoints, so a crossing and return within one
step can be missed; reduce `maxStep` where necessary.

To run the focused browser tests, serve the project root locally and import
`/simulations/tests/simulation.test.js`, then call `runSimulationTests()`.
Import `/simulations/tests/mit-rule.test.js` and call `runMitRuleTests()` to
check the MIT-rule summary and CSV export.
