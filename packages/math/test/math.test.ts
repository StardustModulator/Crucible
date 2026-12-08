import { describe, it, expect } from 'vitest';
import * as m from '../src/index.ts';

const close = (a: unknown, b: unknown, tol = 1e-7) => {
  const fa = [a].flat(3) as number[], fb = [b].flat(3) as number[];
  expect(fa.length).toBe(fb.length);
  fa.forEach((x, i) => expect(Math.abs(x - fb[i]!)).toBeLessThan(tol));
};
const r = m.rng(42);
const unit = (): [number, number, number] => m.normalize([r.normal(), r.normal(), r.normal()]) as [number, number, number];
const randM = (n: number) => Array.from({ length: n }, () => Array.from({ length: n }, () => r.normal()));
/** Matrix exponential by series — an independent check of the closed forms. */
const expSeries = (A: m.Mat) => {
  let term = m.identity(A.length), sum = m.identity(A.length);
  for (let k = 1; k < 40; k++) { term = m.scaleM(m.mul(term, A), 1 / k); sum = m.addM(sum, term); }
  return sum;
};

describe('linear algebra', () => {
  it('inverse, determinant, symmetric eigen, SVD, pseudo-inverse', () => {
    const A = randM(4);
    close(m.mul(A, m.inv(A)!), m.identity(4), 1e-9);
    expect(Math.abs(m.det(m.mul(A, A)) - m.det(A) ** 2)).toBeLessThan(1e-8);
    const S = m.mul(A, m.transpose(A)), { values, vectors } = m.symEig(S);
    close(m.mul(m.mul(vectors, m.diag(values)), m.transpose(vectors)), S, 1e-8);
    const B = [[1, 2, 0.5], [0.3, -1, 2]], { U, S: sv, V } = m.svd(B);
    close(m.mul(m.mul(U, m.diag(sv)), m.transpose(V)), B, 1e-8);
    close(m.mul(m.mul(B, m.pinv(B)), B), B, 1e-8);
    expect(m.rank([[1, 2], [2, 4]])).toBe(1);
    expect(m.rank([[1, 0, 0, 0], [0, 1, 0, 0], [1, 1, 0, 0]])).toBe(2);
    expect(m.rank([[1, 0, 0], [0, 1, 0], [1, 1, 1e-3]])).toBe(3);
  });
});

describe('rotations', () => {
  it('Rodrigues equals the series e^{ŵθ}; log inverts exp', () => {
    for (let k = 0; k < 20; k++) {
      const w = unit(), th = r.uniform(0.01, 3.1);
      const R = m.expSO3(w, th);
      close(R, expSeries(m.scaleM(m.hat(w), th)), 1e-9);
      close(m.mul(R, m.transpose(R)), m.identity(3), 1e-12);
      expect(Math.abs(m.det(R) - 1)).toBeLessThan(1e-12);
      const L = m.logSO3(R);
      close(L.theta, th, 1e-8); close(L.w, w, 1e-6);
    }
  });
  it('quaternions agree with rotation matrices; Euler angles round-trip', () => {
    const w = unit(), th = 1.1, q = m.qFromAxisAngle(w, th);
    close(m.qToR(q), m.expSO3(w, th), 1e-12);
    const p: m.V3 = [0.3, -1, 2];
    close(m.qRotate(q, p), m.mulV(m.expSO3(w, th), p), 1e-12);
    const R = m.eulerZYZ(0.4, 1.0, -0.7);
    close(m.eulerZYZ(...m.eulerZYZFromR(R)), R, 1e-9);
  });
});

describe('rigid motion', () => {
  it('twist exponential equals the series e^{ξ̂θ}; log inverts it', () => {
    for (let k = 0; k < 10; k++) {
      const xi: m.Twist = [...[r.normal(), r.normal(), r.normal()], ...unit()] as unknown as m.Twist;
      const th = r.uniform(0.1, 2.5);
      const g = m.expTwist(xi, th);
      close(g, expSeries(m.scaleM(m.twistHat(xi), th)), 1e-8);
      const L = m.logSE3(g);
      close(m.expTwist(L.xi, L.theta), g, 1e-7);
    }
    const tr = m.expTwist([1, 2, 0, 0, 0, 0], 2);
    close(m.transOf(tr), [2, 4, 0]);
  });
  it('composition, inverse, adjoint transform twists between frames', () => {
    const g = m.homog(m.expSO3(unit(), 0.8), [1, -2, 0.5]);
    close(m.mul(g, m.invSE3(g)), m.identity(4), 1e-12);
    const xi: m.Twist = [0.2, -0.1, 0.4, 0, 0, 1];
    // Ad_g ξ  ≡  g ξ̂ g⁻¹
    const lhs = m.twistHat(m.mulV(m.adjoint(g), xi) as unknown as m.Twist);
    close(lhs, m.mul(m.mul(g, m.twistHat(xi)), m.invSE3(g)), 1e-12);
  });
  it('planar SE(2) composes and inverts', () => {
    const a = m.se2(0.5, 1, 2), b = m.se2(-1.2, 0.3, -0.7);
    close(m.mul(a, m.se2Inv(a)), m.identity(3), 1e-12);
    const p = m.se2Params(m.mul(a, b));
    expect(Math.abs(m.wrap(p.t - (0.5 - 1.2)))).toBeLessThan(1e-12);
  });
});

describe('kinematics', () => {
  const tw: m.Twist[] = [m.revoluteTwist([0, 0, 1], [0, 0, 0]), m.revoluteTwist([0, 1, 0], [0, 0, 0.5]), m.revoluteTwist([0, 1, 0], [1, 0, 0.5]), m.prismaticTwist([0, 0, 1])];
  const g0 = m.homog(m.identity(3), [1.5, 0, 0.5]);
  it('spatial Jacobian columns match finite differences of the PoE map', () => {
    const q = [0.4, -0.3, 0.8, 0.2], h = 1e-6, Js = m.spatialJacobian(tw, q);
    const g = m.poe(tw, g0, q), gi = m.invSE3(g);
    for (let i = 0; i < q.length; i++) {
      const qp = [...q]; qp[i]! += h;
      const Vs = m.mul(m.scaleM(m.subM(m.poe(tw, g0, qp), g), 1 / h), gi);
      close([Vs[0]![3], Vs[1]![3], Vs[2]![3], Vs[2]![1], Vs[0]![2], Vs[1]![0]], m.col(Js, i), 1e-4);
    }
  });
  it('planar Jacobian matches finite differences; two-link IK hits the target both ways', () => {
    const L = [1, 0.8, 0.5], q = [0.3, -0.7, 1.1], h = 1e-6, J = m.planarJacobian(L, q);
    for (let i = 0; i < 3; i++) {
      const qp = [...q]; qp[i]! += h;
      close(m.scale(m.sub(m.planarFK(L, qp).tip, m.planarFK(L, q).tip), 1 / h), m.col(J, i), 1e-5);
    }
    for (const up of [true, false]) close(m.planarFK([1, 1], m.twoLinkIK(1, 1, 1.2, 0.5, up)!).tip, [1.2, 0.5], 1e-9);
    expect(m.twoLinkIK(1, 1, 3, 0)).toBeNull();
  });
  it('Paden–Kahan subproblems recover the angles that built the problem', () => {
    const w = unit(), rpt: m.V3 = [0.3, 0.1, -0.2], p: m.V3 = [1, 0.5, 0.2];
    const th = 1.3, q = m.applySE3(m.expTwist(m.revoluteTwist(w, rpt), th), p);
    expect(Math.abs(m.wrap(m.subproblem1(w, rpt, p, q)! - th))).toBeLessThan(1e-8);
    const delta = m.dist(q, [2, 2, 2]);
    const sols = m.subproblem3(w, rpt, p, [2, 2, 2], delta);
    expect(sols.some((s) => Math.abs(m.wrap(s - th)) < 1e-6)).toBe(true);
    const w1: m.V3 = [0, 0, 1], w2: m.V3 = [0, 1, 0], o: m.V3 = [0, 0, 0], p2: m.V3 = [1, 0.2, 0.3];
    const q2 = m.applySE3(m.mul(m.expTwist(m.revoluteTwist(w1, o), 0.7), m.expTwist(m.revoluteTwist(w2, o), -0.4)), p2);
    const s2 = m.subproblem2(w1, w2, o, p2, q2);
    expect(s2.some(([a, b]) => Math.abs(m.wrap(a - 0.7)) < 1e-5 && Math.abs(m.wrap(b + 0.4)) < 1e-5)).toBe(true);
  });
});

describe('dynamics', () => {
  it('two-link arm conserves energy and Ṁ − 2C is skew-symmetric', () => {
    const p = m.twoLinkDefault;
    let x = [0.3, 0.8, 0, 0];
    const E = (x: number[]) => { const e = m.twoLinkEnergy(p, [x[0]!, x[1]!], [x[2]!, x[3]!]); return e.T + e.V; };
    const E0 = E(x);
    const f = (_t: number, s: number[]) => { const a = m.twoLinkAccel(p, [s[0]!, s[1]!], [s[2]!, s[3]!], [0, 0]); return [s[2]!, s[3]!, a[0]!, a[1]!]; };
    for (let k = 0; k < 2000; k++) x = m.rk4(f, 0, x, 0.001);
    expect(Math.abs(E(x) - E0)).toBeLessThan(1e-6);
    const q = [0.4, 1.1], qd = [0.7, -1.3], h = 1e-7;
    const Md = m.scaleM(m.subM(m.twoLinkM(p, m.add(q, m.scale(qd, h))), m.twoLinkM(p, q)), 1 / h);
    const N = m.subM(Md, m.scaleM(m.twoLinkC(p, q, qd), 2));
    close(m.addM(N, m.transpose(N)), m.zerosM(2), 1e-5);
  });
  it('rng is reproducible', () => {
    const a = m.rng(7), b = m.rng(7);
    expect([a(), a(), a.int(1, 6)]).toEqual([b(), b(), b.int(1, 6)]);
  });
});
