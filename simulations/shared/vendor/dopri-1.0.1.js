var x = Object.defineProperty;
var g = (n, s, t) => s in n ? x(n, s, { enumerable: !0, configurable: !0, writable: !0, value: t }) : n[s] = t;
var c = (n, s, t) => g(n, typeof s != "symbol" ? s + "" : s, t);
function z(n = {}) {
  const s = {
    atol: 1e-6,
    maxSteps: 1e4,
    rtol: 1e-6,
    stepSizeMax: 1 / 0,
    stepSizeMin: 1e-8,
    stepSizeMinAllow: !1,
    stiffCheck: 0,
    tcrit: []
  }, t = {
    atol: S(n.atol, s.atol),
    maxSteps: S(n.maxSteps, s.maxSteps),
    rtol: S(n.rtol, s.rtol),
    stepSizeMax: S(n.stepSizeMax, s.stepSizeMax),
    stepSizeMin: S(n.stepSizeMin, s.stepSizeMin),
    stepSizeMinAllow: S(n.stepSizeMinAllow, s.stepSizeMinAllow),
    stiffCheck: S(n.stiffCheck, s.stiffCheck),
    tcrit: S(n.tcrit, s.tcrit)
  };
  if (t.tcrit.length > 0 && (t.tcrit = [...t.tcrit].sort()), t.maxSteps < 1)
    throw k("maxSteps", "must be at least 1");
  if (t.atol <= 0)
    throw k("atol", "must be strictly positive");
  if (t.rtol <= 0)
    throw k("rtol", "must be strictly positive");
  return t;
}
function k(n, s) {
  return new Error(`Invalid control parameter: '${n}' ${s}`);
}
function S(n, s) {
  return n === void 0 ? s : n;
}
function d(n) {
  return n * n;
}
function D(n, s, t) {
  return Math.max(Math.min(n, t), s);
}
function m(n, s) {
  const t = n.length;
  for (let i = 0; i < t; i++)
    n[i] = s[i];
}
function b(n, s) {
  let t = 0, i = n.length - 1;
  if (n.length === 0 || s(n[t]))
    return -1;
  if (!s(n[i]))
    return i;
  for (; i - t > 1; ) {
    const r = Math.floor((t + i) / 2);
    s(n[r]) ? i = r : t = r;
  }
  return t;
}
class C {
  constructor() {
    // For scaling during adaptive stepping
    c(this, "factorSafe", 0.9);
    c(this, "factorMin", 0.2);
    // from dopri5.f:276, retard.f:328
    c(this, "factorMax", 10);
    // from dopri5.f:281, retard.f:333
    c(this, "beta", 0.04);
    c(this, "constant", 0.2 - this.beta * 0.75);
  }
}
class N {
  constructor(s) {
    c(this, "t");
    c(this, "h");
    c(this, "data");
    this.t = 0, this.h = 0, this.data = new Array(s);
  }
  clone() {
    const s = new N(this.data.length);
    return s.t = this.t, s.h = this.h, s.data = this.data.slice(0), s;
  }
}
const v = 0.2, j = 0.3, H = 0.8, I = 8 / 9, q = 0.2, R = 3 / 40, $ = 9 / 40, F = 44 / 45, O = -56 / 15, U = 32 / 9, L = 19372 / 6561, T = -25360 / 2187, B = 64448 / 6561, P = -212 / 729, Y = 9017 / 3168, G = -355 / 33, J = 46732 / 5247, K = 49 / 176, Q = -5103 / 18656, V = 35 / 384, W = 500 / 1113, X = 125 / 192, Z = -2187 / 6784, tt = 11 / 84, st = 71 / 57600, it = -71 / 16695, et = 71 / 1920, nt = -17253 / 339200, rt = 22 / 525, ot = -1 / 40, ht = -12715105075 / 11282082432, ct = 87487479700 / 32700410799, at = -10690763975 / 1880347072, ft = 701980252875 / 199316789632, lt = -1453857185 / 822651844, pt = 69997945 / 29380423;
class _t {
  constructor(s, t) {
    c(this, "rhs");
    c(this, "n");
    c(this, "order", 5);
    c(this, "stepControl", new C());
    // The variables at the beginning of the step
    c(this, "y");
    // The variables at the end of the step
    c(this, "yNext");
    // Array used for detecting stiffness
    c(this, "yStiff");
    // Work arrays:
    c(this, "k1");
    c(this, "k2");
    c(this, "k3");
    c(this, "k4");
    c(this, "k5");
    c(this, "k6");
    c(this, "history");
    c(this, "nEval", 0);
    this.rhs = s, this.n = t, this.y = new Array(t), this.yNext = new Array(t), this.yStiff = new Array(t), this.k1 = new Array(t), this.k2 = new Array(t), this.k3 = new Array(t), this.k4 = new Array(t), this.k5 = new Array(t), this.k6 = new Array(t), this.history = new N(this.order * t);
  }
  // This is the ugliest function - quite a lot goes on in here to
  // do the full step
  step(s, t) {
    const i = this.n, r = this.y, o = this.yNext, h = this.k1, a = this.k2, f = this.k3, p = this.k4, _ = this.k5, l = this.k6, u = this.history.data;
    let e = 0;
    for (e = 0; e < i; ++e)
      o[e] = r[e] + t * q * h[e];
    for (this.rhs(s + v * t, o, a), e = 0; e < i; ++e)
      o[e] = r[e] + t * (R * h[e] + $ * a[e]);
    for (this.rhs(s + j * t, o, f), e = 0; e < i; ++e)
      o[e] = r[e] + t * (F * h[e] + O * a[e] + U * f[e]);
    for (this.rhs(s + H * t, o, p), e = 0; e < i; ++e)
      o[e] = r[e] + t * (L * h[e] + T * a[e] + B * f[e] + P * p[e]);
    for (this.rhs(s + I * t, o, _), e = 0; e < i; ++e)
      this.yStiff[e] = r[e] + t * (Y * h[e] + G * a[e] + J * f[e] + K * p[e] + Q * _[e]);
    const y = s + t;
    for (this.rhs(y, this.yStiff, l), e = 0; e < i; ++e)
      o[e] = r[e] + t * (V * h[e] + W * f[e] + X * p[e] + Z * _[e] + tt * l[e]);
    this.rhs(y, o, a);
    let A = 4 * i;
    for (e = 0; e < i; ++e)
      u[A++] = t * (ht * h[e] + ct * f[e] + at * p[e] + ft * _[e] + lt * l[e] + pt * a[e]);
    for (e = 0; e < i; ++e)
      p[e] = t * (st * h[e] + it * f[e] + et * p[e] + nt * _[e] + rt * l[e] + ot * a[e]);
    this.nEval += 6;
  }
  stepComplete(s, t) {
    this.saveHistory(s, t), m(this.k1, this.k2), m(this.y, this.yNext);
  }
  error(s, t) {
    let i = 0, r = 0;
    for (r = 0; r < this.n; ++r) {
      const o = s + t * Math.max(Math.abs(this.y[r]), Math.abs(this.yNext[r]));
      i += d(this.k4[r] / o);
    }
    return Math.sqrt(i / this.n);
  }
  interpolate(s, t) {
    const i = t.data, r = (s - t.t) / t.h, o = 1 - r, h = this.n, a = new Array(h);
    for (let f = 0; f < h; ++f)
      a[f] = i[f] + r * (i[h + f] + o * (i[2 * h + f] + r * (i[3 * h + f] + o * i[4 * h + f])));
    return a;
  }
  isStiff(s) {
    let t = 0, i = 0;
    for (let r = 0; r < this.n; ++r)
      t += d(this.k2[r] - this.k6[r]), i += d(this.yNext[r] - this.yStiff[r]);
    return i > 0 && Math.abs(s) * Math.sqrt(t / i) > 3.25;
  }
  reset(s, t) {
    for (let i = 0; i < this.n; ++i)
      this.y[i] = t[i];
    this.rhs(s, t, this.k1), this.nEval = 1;
  }
  saveHistory(s, t) {
    const i = this.history, r = this.n;
    for (let o = 0; o < r; ++o) {
      const h = this.yNext[o] - this.y[o], a = t * this.k1[o] - h;
      i.data[o] = this.y[o], i.data[r + o] = h, i.data[2 * r + o] = a, i.data[3 * r + o] = -t * this.k2[o] + h - a;
    }
    i.t = s, i.h = t;
  }
}
function ut(n, s, t) {
  return (i) => yt(i, n, s, t);
}
function yt(n, s, t, i) {
  const r = [], o = s;
  let h = 0;
  for (const a of n) {
    for (; o[h].t + o[h].h < a; )
      h++;
    let f = t.interpolate(a, o[h]);
    i !== null && (f = f.concat(i(a, f))), r.push(f);
  }
  return r;
}
const St = Math.pow(2, -52);
function dt(n, s, t, i, r = {}, o = null) {
  const h = new E(n, s.length, r, o);
  return h.initialise(t, s), h.run(i);
}
function M(n, s) {
  return new Error(`Integration failure: ${n} at ${s}`);
}
class E {
  /**
   * @param rhs The right hand side function to be integrated
   *
   * @param n The number of variables in the system to be integrated
   *
   * @param control Optional control parameters to tune the integration
   *
   * @param output Optional output function, to compute additional
   * quantities related to the integration alongside the solution
   */
  constructor(s, t, i = {}, r = null) {
    c(this, "_stepper");
    c(this, "_history", []);
    c(this, "_control");
    c(this, "_output");
    c(this, "_t", 0);
    c(this, "_h", 0);
    // state
    c(this, "_nSteps", 0);
    c(this, "_nStepsAccepted", 0);
    c(this, "_nStepsRejected", 0);
    c(this, "_stiffNStiff", 0);
    c(this, "_stiffNNonstiff", 0);
    c(this, "_lastError", 0);
    c(this, "_tcrit");
    this._stepper = new _t(s, t), this._control = z(i), this._output = r, this._tcrit = this._control.tcrit;
  }
  /**
   * Initialise the solver
   *
   * @param t The time to start integrating from
   *
   * @param y The initial conditions
   */
  initialise(s, t) {
    const i = this._stepper.n;
    if (t.length !== i)
      throw Error(`Invalid size 'y' - expected a length ${i} array`);
    return this._stepper.reset(s, t), this._reset(), this._h = wt(
      this._stepper,
      s,
      t,
      this._control.atol,
      this._control.rtol,
      this._control.stepSizeMax
    ), this._t = s, this._history = [], this;
  }
  getHistory() {
    return this._history;
  }
  /**
   * Integrate the solution through to some time
   *
   * @param tEnd End time of the integration
   */
  run(s) {
    for (; this._t < s; )
      this._step(), this._history.push(this._stepper.history.clone());
    return ut(this._history.slice(0), this._stepper, this._output);
  }
  /**
   * Return statistics about the integration so far
   */
  statistics() {
    return {
      /** The last estimated error in the solution */
      lastError: this._lastError,
      /** The number of evaluations of the rhs function */
      nEval: this._stepper.nEval,
      /** The number of steps attempted */
      nSteps: this._nSteps,
      /** The number of steps accepted */
      nStepsAccepted: this._nStepsAccepted,
      /** The number of steps rejected */
      nStepsRejected: this._nStepsRejected,
      /** The number of stiff checks that were non-stiff */
      stiffNNonstiff: this._stiffNNonstiff,
      /** The number of stiff checks that were stiff */
      stiffNStiff: this._stiffNStiff
    };
  }
  steps() {
    return this._history.map((s) => s.t);
  }
  _reset() {
    this._nSteps = 0, this._nStepsAccepted = 0, this._nStepsRejected = 0, this._stiffNStiff = 0, this._stiffNNonstiff = 0, this._lastError = 0, this._tcrit = [...this._control.tcrit];
  }
  _nextTcrit() {
    return this._tcrit.length === 0 ? 1 / 0 : (this._tcrit = this._tcrit.filter((s) => s > this._t), this._tcrit.length === 0 ? 1 / 0 : this._tcrit[0]);
  }
  _step() {
    const s = this._t;
    let t = this._h, i = !1, r = !1;
    const o = Math.max(this._lastError, 1e-4), h = this._stepper.stepControl, a = this._control, f = this._nextTcrit();
    for (; !i; ) {
      if (this._nSteps > a.maxSteps)
        throw M("too many steps", s);
      if (t < a.stepSizeMin)
        if (a.stepSizeMinAllow)
          t = a.stepSizeMin;
        else
          throw M("step too small", s);
      if (t <= Math.abs(s) * St)
        throw M("step size vanished", s);
      s + t > f && (t = f - s), this._stepper.step(s, t), this._nSteps++;
      const p = this._stepper.error(a.atol, a.rtol), _ = Math.pow(p, h.constant), l = 1 / h.factorMin, u = 1 / h.factorMax;
      if (p <= 1) {
        if (i = !0, this._nStepsAccepted++, this._isStiff(t))
          throw M("problem became stiff", s);
        this._stepper.stepComplete(s, t);
        let e = _ / Math.pow(o, h.beta);
        e = D(e / h.factorSafe, u, l);
        const y = t / e;
        this._t += t, r ? this._h = Math.min(y, t) : this._h = Math.min(y, a.stepSizeMax), this._lastError = p;
      } else
        r = !0, this._nStepsAccepted >= 1 && this._nStepsRejected++, t /= Math.min(l, _ / h.factorSafe);
    }
    return this._t;
  }
  _isStiff(s) {
    if (this._stiffNStiff > 0 || this._nStepsAccepted % this._control.stiffCheck === 0)
      if (this._stepper.isStiff(s)) {
        if (this._stiffNNonstiff = 0, this._stiffNStiff++ >= 15)
          return !0;
      } else this._stiffNStiff > 0 && this._stiffNNonstiff++ >= 6 && (this._stiffNStiff = 0, this._stiffNNonstiff = 0);
    return !1;
  }
}
function wt(n, s, t, i, r, o) {
  const h = new Array(n.n), a = new Array(n.n), f = new Array(n.n);
  n.rhs(s, t, h), n.nEval++;
  let p = 0, _ = 0, l = 0;
  for (l = 0; l < n.n; ++l) {
    const w = i + r * Math.abs(t[l]);
    p += d(h[l] / w), _ += d(t[l] / w);
  }
  let u = p <= 1e-10 || _ <= 1e-10 ? 1e-6 : Math.sqrt(_ / p) * 0.01;
  for (u = Math.min(u, o), l = 0; l < n.n; ++l)
    f[l] = t[l] + u * h[l];
  n.rhs(s + u, f, a), n.nEval++;
  let e = 0;
  for (l = 0; l < n.n; ++l) {
    const w = i + r * Math.abs(t[l]);
    e += d((a[l] - h[l]) / w);
  }
  e = Math.sqrt(e) / u;
  const y = Math.max(Math.abs(e), Math.sqrt(p)), A = y <= 1e-15 ? Math.max(1e-6, Math.abs(u) * 1e-3) : Math.pow(0.01 / y, 1 / n.order);
  return u = Math.min(Math.min(100 * Math.abs(u), A), o), u;
}
function Mt(n, s, t, i, r = {}, o = null) {
  const h = new At(n, s.length, r, o);
  return h.initialise(t, s), h.run(i);
}
class At extends E {
  constructor(t, i, r = {}, o = null) {
    const h = (p) => this._interpolate(p);
    super((p, _, l) => t(p, _, l, h), i, r, o === null ? null : (p, _) => o(p, _, h));
    c(this, "_y0");
    c(this, "_pastHistory", []);
    this._y0 = new Array(i);
  }
  initialise(t, i, r) {
    return this._y0 = i, this._pastHistory = r || [], super.initialise(t, i), this;
  }
  _interpolate(t) {
    const i = this._pastHistory.concat(this._history), r = this._findHistory(t, i);
    return r < 0 ? this._y0.slice(0) : this._stepper.interpolate(t, i[r]);
  }
  _findHistory(t, i) {
    return b(i, (r) => r.t > t);
  }
}
function kt(n) {
  return n.length === 3;
}
function Nt(n) {
  return n === null || n.length === 2;
}
function mt(n) {
  return n === null || n.length === 3;
}
function xt(n, s, t, i, r = {}, o = null) {
  if (kt(n)) {
    if (!Nt(o))
      throw new Error("Can't used delayed output with non-delayed rhs");
    return dt(n, s, t, i, r, o);
  } else {
    if (!mt(o))
      throw new Error("Can't used non-delayed output with delayed rhs");
    return Mt(n, s, t, i, r, o);
  }
}
export {
  At as DDE,
  E as Dopri,
  xt as integrate,
  Mt as integrateDDE,
  dt as integrateDopri
};
