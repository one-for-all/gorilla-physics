//! A dense interior-point solver for the small conic QPs a step's contact
//! solve poses.
//!
//! Every velocity solve in `Hybrid::step` has the same shape: a positive
//! definite mass matrix over a few dozen velocities, and constraint rows that
//! each read a handful of those velocities -- a contact's normal, a joint's
//! dry friction, a slipping contact's tangential velocity -- with at most one
//! scalar of their own beside them (the bound on a joint's speed, or on a
//! contact's slip). Clarabel solves that as a general sparse problem: it
//! orders, factors and refines a KKT system the size of every variable and
//! every row, and it assembles a solver to do so from scratch on every call.
//! On a robot of a dozen velocities and a few dozen rows that was nine tenths
//! of a step, and a step happens 3600 times a simulated second.
//!
//! This is the same primal-dual method -- Nesterov-Todd scaling and Mehrotra's
//! predictor-corrector, as in CVXOPT's `coneqp` -- written for that shape. A
//! block's own scalar appears in no other block, so each Newton step
//! eliminates it within its block, and what is left to factor is a dense
//! system over the velocities alone. It stops on the same test Clarabel does,
//! at the same tolerances, so what comes back is the same solution to the
//! same accuracy.
//!
//! It does not carry Clarabel's homogeneous embedding, so it has no way to
//! certify a problem infeasible, nor Clarabel's equilibration to bring a badly
//! scaled one round. It reports that it did not converge instead, and the
//! caller hands the problem to Clarabel.

use na::{DMatrix, DVector};

use crate::types::Float;

/// Which cone a block of rows' slacks lie in
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BlockCone {
    /// Each row's slack non-negative on its own
    Nonnegative,
    /// The rows' slacks `(s_0, s_1..)` with `s_0 >= |s_1..|`
    SecondOrder,
}

/// Consecutive rows whose slacks share a cone, and the one scalar variable of
/// their own they may read beside the velocities
#[derive(Clone, Copy, Debug)]
pub struct Block {
    pub cone: BlockCone,
    /// The first of its rows
    pub start: usize,
    /// How many rows it has; at most [`MAX_BLOCK`]
    pub len: usize,
    /// Its own variable: an index into `ConeQp::local_cost`, which no other
    /// block reads
    pub local: Option<usize>,
}

/// The most rows a block may have: a contact's friction cone and a slipping
/// contact's slip are three, a joint's friction two
pub const MAX_BLOCK: usize = 3;

/// `min_{v,a} 1/2 v^T M v + q^T v + c^T a  s.t.  G v + E a + s = h,  s in K`
///
/// where `a` holds the blocks' own variables and `E` places each of them in
/// its block's rows -- so `E a`, row by row, is `local_coef` times that row's
/// block's variable.
pub struct ConeQp<'a> {
    pub M: &'a DMatrix<Float>,
    pub q: &'a DVector<Float>,
    pub local_cost: &'a [Float],
    /// One row per constraint row, over the velocities
    pub G: &'a DMatrix<Float>,
    /// Each row's coefficient on its block's own variable; zero for a row
    /// whose block has none, or which does not read it
    pub local_coef: &'a [Float],
    pub h: &'a [Float],
    /// Covering the rows in order, without gaps
    pub blocks: &'a [Block],
}

/// When to call it solved: Clarabel's own test, with the same three
/// tolerances -- see `ConeQp::solve`
#[derive(Clone, Copy, Debug)]
pub struct Tolerances {
    pub gap_abs: Float,
    pub gap_rel: Float,
    pub feas: Float,
}

/// What `ConeQp::solve` hands back: the velocities, and each row's dual --
/// the impulse it carried, in its cone's own coordinates
pub struct ConeQpSolution {
    pub v: DVector<Float>,
    pub z: Vec<Float>,
}

/// More than a well-posed problem of this size ever takes; one that has not
/// converged by then is handed back.
const MAX_ITERATIONS: usize = 50;

/// How close to the edge of the cone a step may go, as a share of the way
const STEP_FRACTION: Float = 0.99;

type Small = [Float; MAX_BLOCK];

fn dot(a: &[Float], b: &[Float]) -> Float {
    a.iter().zip(b).map(|(a, b)| a * b).sum()
}

fn inf_norm(x: &[Float]) -> Float {
    x.iter().fold(0., |max, v| max.max(v.abs()))
}

/// `x += scale * y`
fn add(x: &mut [Float], y: &[Float], scale: Float) {
    for (x, y) in x.iter_mut().zip(y) {
        *x += scale * y;
    }
}

/// At most how many times a step is refined -- see `KktSystem::solve`
const REFINEMENT_STEPS: usize = 5;

/// What a step may leave of its system, relative to the system's size, for
/// it to need no refining; Clarabel's own
const REFINEMENT_TOLERANCE: Float = 1e-13;

/// By how much a round of refining has to cut what is left for another to
/// be worth it; Clarabel's own
const REFINEMENT_STALL: Float = 5.;

/// The scaling of one block at the current iterate: `W z = W^-1 s = lambda`
#[derive(Clone, Copy)]
enum Scaling {
    /// `W = diag(w)`
    Nonnegative { w: Small },
    /// `W = eta (2 wbar wbar^T - J)`, `J = diag(1, -1, ..)`, with
    /// `wbar^T J wbar = 1`
    SecondOrder { eta: Float, wbar: Small },
}

impl Scaling {
    fn identity(cone: BlockCone) -> Self {
        match cone {
            BlockCone::Nonnegative => Scaling::Nonnegative { w: [1.; MAX_BLOCK] },
            BlockCone::SecondOrder => {
                let mut wbar = [0.; MAX_BLOCK];
                wbar[0] = 1.;
                Scaling::SecondOrder { eta: 1., wbar }
            }
        }
    }

    /// The Nesterov-Todd scaling at `s`, `z`, both strictly inside the cone
    fn at(cone: BlockCone, s: &[Float], z: &[Float]) -> Option<Self> {
        let len = s.len();
        match cone {
            BlockCone::Nonnegative => {
                let mut w = [0.; MAX_BLOCK];
                for i in 0..len {
                    w[i] = (s[i] / z[i]).sqrt();
                }
                w[..len]
                    .iter()
                    .all(|w| w.is_finite() && *w > 0.)
                    .then_some(Scaling::Nonnegative { w })
            }
            BlockCone::SecondOrder => {
                let s_norm = jnorm(s)?;
                let z_norm = jnorm(z)?;
                let mut sbar = [0.; MAX_BLOCK];
                let mut zbar = [0.; MAX_BLOCK];
                for i in 0..len {
                    sbar[i] = s[i] / s_norm;
                    zbar[i] = z[i] / z_norm;
                }
                // The scaling point, w = (sbar + J zbar) / 2 gamma, with
                // w^T J w = 1 ...
                let gamma = ((1. + dot(&sbar[..len], &zbar[..len])) / 2.).sqrt();
                let mut w = [0.; MAX_BLOCK];
                w[0] = (sbar[0] + zbar[0]) / (2. * gamma);
                for i in 1..len {
                    w[i] = (sbar[i] - zbar[i]) / (2. * gamma);
                }
                // ... and the reflection through it, (w + e) / sqrt(2 (w_0 + 1)),
                // which is what W is built on: W = eta (2 v v^T - J) is the
                // matrix [w_0, w_1^T; w_1, I + w_1 w_1^T / (1 + w_0)], times eta
                let norm = (2. * (w[0] + 1.)).sqrt();
                let mut wbar = [0.; MAX_BLOCK];
                wbar[0] = (w[0] + 1.) / norm;
                for i in 1..len {
                    wbar[i] = w[i] / norm;
                }
                let eta = (s_norm / z_norm).sqrt();
                (eta.is_finite() && eta > 0. && gamma.is_finite() && gamma > 0.)
                    .then_some(Scaling::SecondOrder { eta, wbar })
            }
        }
    }

    /// `W x`
    fn apply(&self, x: &[Float], out: &mut [Float]) {
        let len = x.len();
        match self {
            Scaling::Nonnegative { w } => {
                for i in 0..len {
                    out[i] = w[i] * x[i];
                }
            }
            Scaling::SecondOrder { eta, wbar } => {
                // eta (2 wbar (wbar^T x) - J x)
                let wx = dot(&wbar[..len], x);
                out[0] = eta * (2. * wbar[0] * wx - x[0]);
                for i in 1..len {
                    out[i] = eta * (2. * wbar[i] * wx + x[i]);
                }
            }
        }
    }

    /// `W^-1 x`
    fn apply_inverse(&self, x: &[Float], out: &mut [Float]) {
        let len = x.len();
        match self {
            Scaling::Nonnegative { w } => {
                for i in 0..len {
                    out[i] = x[i] / w[i];
                }
            }
            Scaling::SecondOrder { eta, wbar } => {
                // (2 J wbar (J wbar)^T x - J x) / eta
                let mut jwx = wbar[0] * x[0];
                for i in 1..len {
                    jwx -= wbar[i] * x[i];
                }
                out[0] = (2. * wbar[0] * jwx - x[0]) / eta;
                for i in 1..len {
                    out[i] = (-2. * wbar[i] * jwx + x[i]) / eta;
                }
            }
        }
    }
}

/// `sqrt(x^T J x)`, for `x` strictly inside the second order cone
fn jnorm(x: &[Float]) -> Option<Float> {
    let tail = x[1..].iter().map(|v| v * v).sum::<Float>().sqrt();
    let det = (x[0] - tail) * (x[0] + tail);
    (x[0] > 0. && det > 0.).then(|| det.sqrt())
}

/// The Jordan product `u o v`
fn jordan(cone: BlockCone, u: &[Float], v: &[Float], out: &mut [Float]) {
    match cone {
        BlockCone::Nonnegative => {
            for i in 0..u.len() {
                out[i] = u[i] * v[i];
            }
        }
        BlockCone::SecondOrder => {
            out[0] = dot(u, v);
            for i in 1..u.len() {
                out[i] = u[0] * v[i] + v[0] * u[i];
            }
        }
    }
}

/// `x` solving `lambda o x = d`
fn jordan_divide(cone: BlockCone, lambda: &[Float], d: &[Float], out: &mut [Float]) {
    match cone {
        BlockCone::Nonnegative => {
            for i in 0..d.len() {
                out[i] = d[i] / lambda[i];
            }
        }
        BlockCone::SecondOrder => {
            let tail: Float = lambda[1..].iter().map(|v| v * v).sum();
            let det = lambda[0] * lambda[0] - tail;
            let l1d1 = dot(&lambda[1..], &d[1..]);
            out[0] = (lambda[0] * d[0] - l1d1) / det;
            for i in 1..d.len() {
                out[i] = (d[i] - out[0] * lambda[i]) / lambda[0];
            }
        }
    }
}

/// How far along `d` from `u`, inside the cone, before `u + alpha d` reaches
/// its edge; infinite if never
fn step_to_edge(cone: BlockCone, u: &[Float], d: &[Float]) -> Float {
    match cone {
        BlockCone::Nonnegative => u
            .iter()
            .zip(d)
            .filter(|(_, d)| **d < 0.)
            .map(|(u, d)| -u / d)
            .fold(Float::INFINITY, Float::min),
        BlockCone::SecondOrder => {
            // (u0 + a d0)^2 - |u1 + a d1|^2 = A a^2 + B a + C, which is positive
            // at a = 0 and first reaches zero where the step leaves the cone
            let a = d[0] * d[0] - d[1..].iter().map(|v| v * v).sum::<Float>();
            let b = 2. * (u[0] * d[0] - dot(&u[1..], &d[1..]));
            let c = u[0] * u[0] - u[1..].iter().map(|v| v * v).sum::<Float>();
            // u0 + a d0 has to stay positive as well
            let mut first = if d[0] < 0. {
                -u[0] / d[0]
            } else {
                Float::INFINITY
            };
            if a.abs() <= Float::EPSILON * (b.abs() + c.abs()) {
                if b < 0. {
                    first = first.min(-c / b);
                }
            } else {
                let disc = b * b - 4. * a * c;
                if disc >= 0. {
                    let root = -0.5 * (b + b.signum() * disc.sqrt());
                    for alpha in [root / a, c / root] {
                        if alpha > 0. {
                            first = first.min(alpha);
                        }
                    }
                }
            }
            first
        }
    }
}

/// Move `x` strictly inside the cone, as CVXOPT does its starting point: by
/// one more than it takes to reach the cone, along the cone's identity
fn push_inside(blocks: &[Block], x: &mut [Float]) {
    let mut outside = Float::NEG_INFINITY;
    for block in blocks.iter() {
        let part = &x[block.start..block.start + block.len];
        let needed = match block.cone {
            BlockCone::Nonnegative => part.iter().fold(Float::NEG_INFINITY, |m, v| m.max(-v)),
            BlockCone::SecondOrder => {
                part[1..].iter().map(|v| v * v).sum::<Float>().sqrt() - part[0]
            }
        };
        outside = outside.max(needed);
    }
    if outside < 0. {
        return;
    }
    for block in blocks.iter() {
        match block.cone {
            BlockCone::Nonnegative => {
                for v in x[block.start..block.start + block.len].iter_mut() {
                    *v += 1. + outside;
                }
            }
            BlockCone::SecondOrder => x[block.start] += 1. + outside,
        }
    }
}

/// `G` row by row, as the velocities each row reads and how much of each
struct SparseRows {
    entries: Vec<(usize, Float)>,
    /// Row `i`'s entries are `entries[starts[i]..starts[i + 1]]`
    starts: Vec<usize>,
}

impl SparseRows {
    fn of(G: &DMatrix<Float>) -> Self {
        let (m, n) = G.shape();
        let mut entries = vec![];
        let mut starts = Vec::with_capacity(m + 1);
        for i in 0..m {
            starts.push(entries.len());
            for j in 0..n {
                let value = G[(i, j)];
                if value != 0. {
                    entries.push((j, value));
                }
            }
        }
        starts.push(entries.len());
        Self { entries, starts }
    }

    fn row(&self, i: usize) -> &[(usize, Float)] {
        &self.entries[self.starts[i]..self.starts[i + 1]]
    }
}

/// One block's rows of `G`, over just the velocities any of them reads
struct BlockRows {
    /// Those velocities
    columns: Vec<usize>,
    /// The rows, `len` by `columns.len()`, row-major
    g: Vec<Float>,
}

/// One block at a given scaling, in the scaled variables the Newton system is
/// solved in -- see `KktSystem`
struct BlockFactor {
    /// `W^-1 G_b`, laid out as `BlockRows::g`
    scaled: Vec<Float>,
    /// `P W^-1 G_b`, with `P` the projection off `W^-1 e`: what the block
    /// leaves once its own variable is eliminated
    projected: Vec<Float>,
    /// `W^-1 e`, and its squared length
    e: Small,
    ee: Float,
}

/// A dense Cholesky factorisation `L L^T`, held row-major in the lower triangle
struct Cholesky {
    n: usize,
    l: Vec<Float>,
}

impl Cholesky {
    /// Factor the symmetric `a`, of which only the lower triangle is read
    fn factor(n: usize, mut a: Vec<Float>) -> Result<Self, Vec<Float>> {
        for j in 0..n {
            let mut diagonal = a[j * n + j];
            for k in 0..j {
                diagonal -= a[j * n + k] * a[j * n + k];
            }
            if !(diagonal > 0. && diagonal.is_finite()) {
                return Err(a);
            }
            let pivot = diagonal.sqrt();
            a[j * n + j] = pivot;
            for i in j + 1..n {
                let mut value = a[i * n + j];
                for k in 0..j {
                    value -= a[i * n + k] * a[j * n + k];
                }
                a[i * n + j] = value / pivot;
            }
        }
        Ok(Self { n, l: a })
    }

    fn solve(&self, b: &mut [Float]) {
        let n = self.n;
        for i in 0..n {
            let mut value = b[i];
            for k in 0..i {
                value -= self.l[i * n + k] * b[k];
            }
            b[i] = value / self.l[i * n + i];
        }
        for i in (0..n).rev() {
            let mut value = b[i];
            for k in i + 1..n {
                value -= self.l[k * n + i] * b[k];
            }
            b[i] = value / self.l[i * n + i];
        }
    }
}

/// A search direction
struct Direction {
    dv: Vec<Float>,
    da: Vec<Float>,
    dz: Vec<Float>,
    ds: Vec<Float>,
}

impl Direction {
    fn zeros(n: usize, n_local: usize, m: usize) -> Self {
        Self {
            dv: vec![0.; n],
            da: vec![0.; n_local],
            dz: vec![0.; m],
            ds: vec![0.; m],
        }
    }
}

/// The Newton system of a `ConeQp`, and the room it works in.
///
/// It is solved in the scaled dual `u = W dz`, as CVXOPT solves it:
///
/// ```text
/// [ M      0     G~^T ] [dv]   [rv      ]
/// [ 0      0     e~^T ] [da] = [ra      ]
/// [ G~     e~    -I   ] [u ]   [W^-1 rz ]
/// ```
///
/// with `G~ = W^-1 G` and `e~ = W^-1 e`, block by block. Near the solution a
/// block's scaling is as lopsided as its slack and its dual are -- one going
/// to zero, the other not -- and `W^2` squares that: the same system written
/// with `-W^2` in the corner, and reduced through `W^-2`, lost every digit of
/// the step on a slipping contact's cone a few iterations from the end. Here
/// the corner is `-I`, and eliminating a block's own variable is a projection
/// off `e~`, `P = I - e~ e~^T / |e~|^2`, which loses nothing either: what is
/// left to factor over the velocities is `M + sum_b (P G~_b)^T (P G~_b)`, a
/// sum of squares.
struct KktSystem<'a, 'q> {
    qp: &'a ConeQp<'q>,
    rows: SparseRows,
    blocks: Vec<BlockRows>,
    /// `M`, row-major, which every factorisation starts from
    mass: Vec<Float>,
    factors: Vec<BlockFactor>,
    /// The scaling the factorisation is for
    scalings: Vec<Scaling>,
    cholesky: Option<Cholesky>,
    /// The matrix the next factorisation is built in
    spare: Vec<Float>,
    /// What a solve leaves of the system, and the step that takes it off
    residual_v: Vec<Float>,
    residual_a: Vec<Float>,
    residual_u: Vec<Float>,
    correction_v: Vec<Float>,
    correction_a: Vec<Float>,
    correction_u: Vec<Float>,
    /// Scratch, a row per constraint row
    scaled_rz: Vec<Float>,
    divided: Vec<Float>,
}

impl<'a, 'q> KktSystem<'a, 'q> {
    fn new(qp: &'a ConeQp<'q>) -> Self {
        let m = qp.G.nrows();
        let n = qp.M.nrows();
        let n_local = qp.local_cost.len();
        let rows = SparseRows::of(qp.G);
        let blocks: Vec<BlockRows> = qp
            .blocks
            .iter()
            .map(|block| {
                let mut columns: Vec<usize> = (block.start..block.start + block.len)
                    .flat_map(|i| rows.row(i).iter().map(|(j, _)| *j))
                    .collect();
                columns.sort_unstable();
                columns.dedup();
                let mut g = vec![0.; block.len * columns.len()];
                for k in 0..block.len {
                    for &(j, value) in rows.row(block.start + k).iter() {
                        let c = columns.binary_search(&j).unwrap();
                        g[k * columns.len() + c] = value;
                    }
                }
                BlockRows { columns, g }
            })
            .collect();
        let factors = blocks
            .iter()
            .map(|rows| BlockFactor {
                scaled: vec![0.; rows.g.len()],
                projected: vec![0.; rows.g.len()],
                e: [0.; MAX_BLOCK],
                ee: 0.,
            })
            .collect();
        let mass = (0..n * n).map(|k| qp.M[(k / n, k % n)]).collect();
        Self {
            qp,
            rows,
            blocks,
            mass,
            factors,
            scalings: Vec::with_capacity(qp.blocks.len()),
            cholesky: None,
            spare: vec![0.; n * n],
            residual_v: vec![0.; n],
            residual_a: vec![0.; n_local],
            residual_u: vec![0.; m],
            correction_v: vec![0.; n],
            correction_a: vec![0.; n_local],
            correction_u: vec![0.; m],
            scaled_rz: vec![0.; m],
            divided: vec![0.; m],
        }
    }

    /// Factor `M + sum_b (P G~_b)^T (P G~_b)` at `scalings`
    fn factor(&mut self, scalings: &[Scaling]) -> bool {
        let qp = self.qp;
        let n = qp.M.nrows();
        let mut system = match self.cholesky.take() {
            Some(old) => old.l,
            None => std::mem::take(&mut self.spare),
        };
        system.resize(n * n, 0.);
        system.copy_from_slice(&self.mass);

        let mut column = [0.; MAX_BLOCK];
        let mut scaled = [0.; MAX_BLOCK];
        for (((block, rows), factor), scaling) in qp
            .blocks
            .iter()
            .zip(self.blocks.iter())
            .zip(self.factors.iter_mut())
            .zip(scalings.iter())
        {
            let len = block.len;
            let width = rows.columns.len();

            // e~ = W^-1 e
            factor.ee = 0.;
            if block.local.is_some() {
                scaling.apply_inverse(
                    &qp.local_coef[block.start..block.start + len],
                    &mut factor.e[..len],
                );
                factor.ee = dot(&factor.e[..len], &factor.e[..len]);
            }

            // G~ = W^-1 G, a column at a time, and P G~
            for c in 0..width {
                for k in 0..len {
                    column[k] = rows.g[k * width + c];
                }
                scaling.apply_inverse(&column[..len], &mut scaled[..len]);
                let along = if factor.ee > 0. {
                    dot(&factor.e[..len], &scaled[..len]) / factor.ee
                } else {
                    0.
                };
                for k in 0..len {
                    factor.scaled[k * width + c] = scaled[k];
                    factor.projected[k * width + c] = scaled[k] - along * factor.e[k];
                }
            }

            // system += (P G~)^T (P G~), into the lower triangle -- all the
            // factorisation reads
            for k in 0..len {
                let row = &factor.projected[k * width..(k + 1) * width];
                for (a, &ca) in rows.columns.iter().enumerate() {
                    if row[a] == 0. {
                        continue;
                    }
                    for (b, &cb) in rows.columns.iter().enumerate().take(a + 1) {
                        system[ca * n + cb] += row[a] * row[b];
                    }
                }
            }
        }

        self.scalings.clear();
        self.scalings.extend_from_slice(scalings);
        match Cholesky::factor(n, system) {
            Ok(cholesky) => {
                self.cholesky = Some(cholesky);
                true
            }
            Err(system) => {
                self.spare = system;
                false
            }
        }
    }

    /// Solve the scaled system for `(dv, da, u)` once, by the reduction to
    /// the velocities
    fn solve_once(
        &self,
        rv: &[Float],
        ra: &[Float],
        ru: &[Float],
        dv: &mut [Float],
        da: &mut [Float],
        u: &mut [Float],
    ) {
        let qp = self.qp;
        let Some(cholesky) = &self.cholesky else {
            return;
        };

        // rhs = rv + sum_b (P G~_b)^T ru_b - G~_b^T e~ ra / |e~|^2
        dv.copy_from_slice(rv);
        for ((block, rows), factor) in qp
            .blocks
            .iter()
            .zip(self.blocks.iter())
            .zip(self.factors.iter())
        {
            let width = rows.columns.len();
            let pull = match block.local {
                Some(index) if factor.ee > 0. => ra[index] / factor.ee,
                _ => 0.,
            };
            for k in 0..block.len {
                let by_projected = ru[block.start + k];
                let by_scaled = pull * factor.e[k];
                for (c, &j) in rows.columns.iter().enumerate() {
                    dv[j] += factor.projected[k * width + c] * by_projected
                        - factor.scaled[k * width + c] * by_scaled;
                }
            }
        }
        cholesky.solve(dv);

        // da = (ra + e~^T ru - e~^T G~ dv) / |e~|^2, and u = G~ dv + e~ da - ru
        for ((block, rows), factor) in qp
            .blocks
            .iter()
            .zip(self.blocks.iter())
            .zip(self.factors.iter())
        {
            let width = rows.columns.len();
            let mut gdv = [0.; MAX_BLOCK];
            for k in 0..block.len {
                gdv[k] = rows
                    .columns
                    .iter()
                    .enumerate()
                    .map(|(c, &j)| factor.scaled[k * width + c] * dv[j])
                    .sum();
            }
            let mut step = 0.;
            if let Some(index) = block.local {
                if factor.ee > 0. {
                    let mut numerator = ra[index];
                    for k in 0..block.len {
                        numerator += factor.e[k] * (ru[block.start + k] - gdv[k]);
                    }
                    step = numerator / factor.ee;
                }
                da[index] = step;
            }
            for k in 0..block.len {
                u[block.start + k] = gdv[k] + factor.e[k] * step - ru[block.start + k];
            }
        }
    }

    /// What `(dv, da, u)` leaves of the scaled system, into `residual_*`, and
    /// the largest of it
    fn residual(
        &mut self,
        rv: &[Float],
        ra: &[Float],
        ru: &[Float],
        dv: &[Float],
        da: &[Float],
        u: &[Float],
    ) -> Float {
        let qp = self.qp;
        let n = rv.len();
        // rv - M dv - G~^T u
        for i in 0..n {
            self.residual_v[i] = rv[i] - dot(&self.mass[i * n..(i + 1) * n], dv);
        }
        // ra - e~^T u
        self.residual_a.copy_from_slice(ra);
        for ((block, rows), factor) in qp
            .blocks
            .iter()
            .zip(self.blocks.iter())
            .zip(self.factors.iter())
        {
            let width = rows.columns.len();
            for k in 0..block.len {
                let i = block.start + k;
                let mut gdv = 0.;
                for (c, &j) in rows.columns.iter().enumerate() {
                    let value = factor.scaled[k * width + c];
                    self.residual_v[j] -= value * u[i];
                    gdv += value * dv[j];
                }
                // ru - G~ dv - e~ da + u
                let mut ru_i = ru[i] - gdv + u[i];
                if let Some(index) = block.local {
                    self.residual_a[index] -= factor.e[k] * u[i];
                    ru_i -= factor.e[k] * da[index];
                }
                self.residual_u[i] = ru_i;
            }
        }
        inf_norm(&self.residual_v)
            .max(inf_norm(&self.residual_a))
            .max(inf_norm(&self.residual_u))
    }

    /// [`KktSystem::solve_once`], refined: what the solve leaves of the
    /// unreduced system is solved for again and taken off, for as long as
    /// that keeps shrinking it -- as Clarabel refines its steps.
    fn solve(
        &mut self,
        rv: &[Float],
        ra: &[Float],
        ru: &[Float],
        dv: &mut [Float],
        da: &mut [Float],
        u: &mut [Float],
        refine: bool,
    ) {
        self.solve_once(rv, ra, ru, dv, da, u);
        if !refine {
            return;
        }
        let scale = 1. + inf_norm(rv).max(inf_norm(ra)).max(inf_norm(ru));
        let mut error = self.residual(rv, ra, ru, dv, da, u);
        for _ in 0..REFINEMENT_STEPS {
            if error <= REFINEMENT_TOLERANCE * scale {
                break;
            }
            let mut cv = std::mem::take(&mut self.correction_v);
            let mut ca = std::mem::take(&mut self.correction_a);
            let mut cu = std::mem::take(&mut self.correction_u);
            self.solve_once(
                &self.residual_v,
                &self.residual_a,
                &self.residual_u,
                &mut cv,
                &mut ca,
                &mut cu,
            );
            add(dv, &cv, 1.);
            add(da, &ca, 1.);
            add(u, &cu, 1.);
            let refined = self.residual(rv, ra, ru, dv, da, u);
            let stalled = refined >= error / REFINEMENT_STALL;
            if refined > error {
                // Made it worse; take it back
                add(dv, &cv, -1.);
                add(da, &ca, -1.);
                add(u, &cu, -1.);
            } else {
                error = refined;
            }
            self.correction_v = cv;
            self.correction_a = ca;
            self.correction_u = cu;
            if stalled {
                break;
            }
        }
    }

    /// Solve the unscaled system `[M 0 G^T; 0 0 E^T; G E -W^2] [dv; da; dz] =
    /// [rv; ra; rz]` through the scaled one, `dz` being `W^-1 u`. What a
    /// direction needs is `rz = -r_z - W (lambda \ ds)`, i.e. a scaled
    /// right-hand side of `-W^-1 r_z - lambda \ ds`, which `direction`
    /// passes as `ru` directly; this is for the starting point, at `W = I`.
    fn solve_unscaled(&mut self, rv: &[Float], ra: &[Float], rz: &[Float], out: &mut Direction) {
        // W = I at the start, so rz is already scaled
        let mut u = std::mem::take(&mut out.ds);
        self.solve(rv, ra, rz, &mut out.dv, &mut out.da, &mut u, true);
        out.dz.copy_from_slice(&u);
        out.ds = u;
    }

    /// The search direction for complementarity target `ds_target`, given
    /// the residuals `rz` of the primal rows and `minus_rx`, `minus_ra` of
    /// the dual ones
    #[allow(clippy::too_many_arguments)]
    fn direction(
        &mut self,
        lambda: &[Float],
        ds_target: &[Float],
        rz: &[Float],
        minus_rx: &[Float],
        minus_ra: &[Float],
        refine: bool,
        out: &mut Direction,
    ) {
        let qp = self.qp;

        // ru = -W^-1 rz - lambda \ ds
        let mut ru = std::mem::take(&mut self.scaled_rz);
        let mut divided = std::mem::take(&mut self.divided);
        for (block, scaling) in qp.blocks.iter().zip(self.scalings.iter()) {
            let range = block.start..block.start + block.len;
            jordan_divide(
                block.cone,
                &lambda[range.clone()],
                &ds_target[range.clone()],
                &mut divided[range.clone()],
            );
            scaling.apply_inverse(&rz[range.clone()], &mut ru[range.clone()]);
            for i in range {
                ru[i] = -ru[i] - divided[i];
            }
        }

        // u lands in ds for now
        let mut u = std::mem::take(&mut out.ds);
        self.solve(
            minus_rx,
            minus_ra,
            &ru,
            &mut out.dv,
            &mut out.da,
            &mut u,
            refine,
        );

        // dz = W^-1 u, ds = W (lambda \ ds - u)
        let mut gap = [0.; MAX_BLOCK];
        for (block, scaling) in qp.blocks.iter().zip(self.scalings.iter()) {
            let range = block.start..block.start + block.len;
            scaling.apply_inverse(&u[range.clone()], &mut out.dz[range.clone()]);
            for (k, i) in range.clone().enumerate() {
                gap[k] = divided[i] - u[i];
            }
            scaling.apply(&gap[..block.len], &mut u[range]);
        }
        out.ds = u;
        self.scaled_rz = ru;
        self.divided = divided;
    }
}

impl ConeQp<'_> {
    /// The solution, once Clarabel's test passes -- the duality gap below
    /// `gap_abs`, or below `gap_rel` relative to the objective, with the primal
    /// and dual residuals below `feas` relative to the size of the problem --
    /// or `None` if it does not within `MAX_ITERATIONS`, or the iterates stop
    /// making numerical sense.
    pub fn solve(&self, tol: &Tolerances) -> Option<ConeQpSolution> {
        let n = self.M.nrows();
        let m = self.G.nrows();
        let n_local = self.local_cost.len();
        if self
            .blocks
            .iter()
            .any(|block| block.len == 0 || block.len > MAX_BLOCK)
        {
            return None;
        }

        let mut system = KktSystem::new(self);
        let degree: usize = self
            .blocks
            .iter()
            .map(|b| match b.cone {
                BlockCone::Nonnegative => b.len,
                BlockCone::SecondOrder => 1,
            })
            .sum();
        let norm_h = inf_norm(self.h);
        let norm_q = inf_norm(self.q.as_slice()).max(inf_norm(self.local_cost));

        // Start where CVXOPT does: the solve with W = I, i.e. the least
        // squares point, pushed into the cone's interior
        let mut scalings: Vec<Scaling> = self
            .blocks
            .iter()
            .map(|b| Scaling::identity(b.cone))
            .collect();
        if !system.factor(&scalings) {
            return None;
        }
        let minus_q: Vec<Float> = self.q.iter().map(|v| -v).collect();
        let minus_c: Vec<Float> = self.local_cost.iter().map(|v| -v).collect();
        let mut start = Direction::zeros(n, n_local, m);
        system.solve_unscaled(&minus_q, &minus_c, self.h, &mut start);
        let mut v = start.dv;
        let mut a = start.da;
        // s = h - G v - E a, which the solve made -z
        let mut s: Vec<Float> = start.dz.iter().map(|z| -z).collect();
        let mut z = start.dz;
        push_inside(self.blocks, &mut s);
        push_inside(self.blocks, &mut z);

        let mut rx = vec![0.; n];
        let mut ra = vec![0.; n_local];
        let mut rz = vec![0.; m];
        let mut mv = vec![0.; n];
        let mut minus_rx = vec![0.; n];
        let mut minus_ra = vec![0.; n_local];
        let mut lambda = vec![0.; m];
        let mut ds = vec![0.; m];
        let mut affine = Direction::zeros(n, n_local, m);
        let mut step = Direction::zeros(n, n_local, m);
        for _ in 0..MAX_ITERATIONS {
            // Residuals: rx = M v + q + G^T z, ra = c + E^T z, rz = G v + E a + s - h
            for i in 0..n {
                mv[i] = dot(&system.mass[i * n..(i + 1) * n], &v);
                rx[i] = mv[i] + self.q[i];
            }
            ra.copy_from_slice(self.local_cost);
            for i in 0..m {
                let mut gv = 0.;
                for &(j, value) in system.rows.row(i).iter() {
                    rx[j] += value * z[i];
                    gv += value * v[j];
                }
                rz[i] = gv + s[i] - self.h[i];
            }
            for block in self.blocks.iter() {
                if let Some(k) = block.local {
                    for i in block.start..block.start + block.len {
                        ra[k] += self.local_coef[i] * z[i];
                        rz[i] += self.local_coef[i] * a[k];
                    }
                }
            }

            // Clarabel's test, on the same quantities
            let xpx = dot(&v, &mv);
            let qx = dot(self.q.as_slice(), &v) + dot(self.local_cost, &a);
            let hz = dot(self.h, &z);
            let cost_primal = 0.5 * xpx + qx;
            let cost_dual = -hz - 0.5 * xpx;
            let gap_abs = (cost_primal - cost_dual).abs();
            let gap_rel = gap_abs / cost_primal.abs().min(cost_dual.abs()).max(1.);
            let norm_x = inf_norm(&v).max(inf_norm(&a));
            let res_primal = inf_norm(&rz) / (norm_h + norm_x + inf_norm(&s)).max(1.);
            let res_dual =
                inf_norm(&rx).max(inf_norm(&ra)) / (norm_q + norm_x + inf_norm(&z)).max(1.);
            if !(gap_abs.is_finite() && res_primal.is_finite() && res_dual.is_finite()) {
                return None;
            }
            if (gap_abs < tol.gap_abs || gap_rel < tol.gap_rel)
                && res_primal < tol.feas
                && res_dual < tol.feas
            {
                return Some(ConeQpSolution {
                    v: DVector::from_vec(v),
                    z,
                });
            }

            // Scale at the current point
            for (block, scaling) in self.blocks.iter().zip(scalings.iter_mut()) {
                let range = block.start..block.start + block.len;
                *scaling = Scaling::at(block.cone, &s[range.clone()], &z[range])?;
            }
            for (block, scaling) in self.blocks.iter().zip(scalings.iter()) {
                let range = block.start..block.start + block.len;
                scaling.apply(&z[range.clone()], &mut lambda[range]);
            }
            let mu = dot(&s, &z) / degree as Float;
            if !system.factor(&scalings) {
                return None;
            }
            for i in 0..n {
                minus_rx[i] = -rx[i];
            }
            for k in 0..n_local {
                minus_ra[k] = -ra[k];
            }

            // Affine: d_s = -lambda o lambda
            for block in self.blocks.iter() {
                let range = block.start..block.start + block.len;
                jordan(
                    block.cone,
                    &lambda[range.clone()],
                    &lambda[range.clone()],
                    &mut ds[range],
                );
            }
            ds.iter_mut().for_each(|v| *v = -*v);
            // Only the step taken is refined: this one sets how hard to
            // centre and the second-order term, neither of which needs it
            system.direction(&lambda, &ds, &rz, &minus_rx, &minus_ra, false, &mut affine);
            let alpha = self.step_length(&s, &z, &affine.ds, &affine.dz).min(1.);
            let shifted_gap: Float = (0..m)
                .map(|i| (s[i] + alpha * affine.ds[i]) * (z[i] + alpha * affine.dz[i]))
                .sum();
            let sigma = (shifted_gap / dot(&s, &z)).clamp(0., 1.).powi(3);

            // Combined: d_s = -lambda o lambda - (W^-1 ds_a) o (W dz_a) + sigma mu e
            let mut scaled_ds = [0.; MAX_BLOCK];
            let mut scaled_dz = [0.; MAX_BLOCK];
            let mut cross = [0.; MAX_BLOCK];
            for (block, scaling) in self.blocks.iter().zip(scalings.iter()) {
                let len = block.len;
                let range = block.start..block.start + len;
                scaling.apply_inverse(&affine.ds[range.clone()], &mut scaled_ds[..len]);
                scaling.apply(&affine.dz[range.clone()], &mut scaled_dz[..len]);
                jordan(
                    block.cone,
                    &scaled_ds[..len],
                    &scaled_dz[..len],
                    &mut cross[..len],
                );
                for (k, i) in range.clone().enumerate() {
                    ds[i] -= cross[k];
                }
                match block.cone {
                    BlockCone::Nonnegative => {
                        for i in range {
                            ds[i] += sigma * mu;
                        }
                    }
                    BlockCone::SecondOrder => ds[block.start] += sigma * mu,
                }
            }
            system.direction(&lambda, &ds, &rz, &minus_rx, &minus_ra, true, &mut step);
            let alpha = (STEP_FRACTION * self.step_length(&s, &z, &step.ds, &step.dz)).min(1.);
            for j in 0..n {
                v[j] += alpha * step.dv[j];
            }
            for k in 0..n_local {
                a[k] += alpha * step.da[k];
            }
            for i in 0..m {
                s[i] += alpha * step.ds[i];
                z[i] += alpha * step.dz[i];
            }
        }

        None
    }

    /// The longest step along `(ds, dz)` keeping both `s` and `z` in the cone
    fn step_length(&self, s: &[Float], z: &[Float], ds: &[Float], dz: &[Float]) -> Float {
        self.blocks
            .iter()
            .map(|block| {
                let range = block.start..block.start + block.len;
                step_to_edge(block.cone, &s[range.clone()], &ds[range.clone()]).min(step_to_edge(
                    block.cone,
                    &z[range.clone()],
                    &dz[range],
                ))
            })
            .fold(Float::INFINITY, Float::min)
    }
}

#[cfg(test)]
mod tests {
    use clarabel::{
        algebra::CscMatrix,
        solver::{
            DefaultSettingsBuilder, DefaultSolver, IPSolver,
            SupportedConeT::{NonnegativeConeT, SecondOrderConeT},
        },
    };
    use na::{DMatrix, DVector};
    use rand::{rngs::StdRng, Rng, SeedableRng};

    use super::*;

    fn inside_soc(rng: &mut StdRng) -> [Float; 3] {
        let x1: Float = rng.random_range(-1.0..1.0);
        let x2: Float = rng.random_range(-1.0..1.0);
        let margin: Float = rng.random_range(1e-3..1.0);
        [(x1 * x1 + x2 * x2).sqrt() + margin, x1, x2]
    }

    /// The scaling takes z and s to the same point, and its inverse is one
    #[test]
    fn nesterov_todd_scaling_meets_in_the_middle() {
        let mut rng = StdRng::seed_from_u64(1);
        for _ in 0..100 {
            let s = inside_soc(&mut rng);
            let z = inside_soc(&mut rng);
            let w = Scaling::at(BlockCone::SecondOrder, &s, &z).unwrap();
            let (mut wz, mut winv_s) = ([0.; 3], [0.; 3]);
            w.apply(&z, &mut wz);
            w.apply_inverse(&s, &mut winv_s);
            for i in 0..3 {
                assert!((wz[i] - winv_s[i]).abs() < 1e-9, "{wz:?} {winv_s:?}");
            }
            let x = inside_soc(&mut rng);
            let (mut once, mut back) = ([0.; 3], [0.; 3]);
            w.apply(&x, &mut once);
            w.apply_inverse(&once, &mut back);
            for i in 0..3 {
                assert!((back[i] - x[i]).abs() < 1e-9);
            }
            // and W^-1 s is the same lambda W z is, from the other side
            let (mut lambda, mut back_to_s) = ([0.; 3], [0.; 3]);
            w.apply(&z, &mut lambda);
            w.apply(&lambda, &mut back_to_s);
            for i in 0..3 {
                assert!((back_to_s[i] - s[i]).abs() < 1e-9);
            }
        }
    }

    /// Dividing by lambda undoes the Jordan product with it
    #[test]
    fn jordan_divide_undoes_jordan() {
        let mut rng = StdRng::seed_from_u64(2);
        for _ in 0..100 {
            let lambda = inside_soc(&mut rng);
            let x = [
                rng.random_range(-1.0..1.0),
                rng.random_range(-1.0..1.0),
                rng.random_range(-1.0..1.0),
            ];
            let (mut product, mut back) = ([0.; 3], [0.; 3]);
            jordan(BlockCone::SecondOrder, &lambda, &x, &mut product);
            jordan_divide(BlockCone::SecondOrder, &lambda, &product, &mut back);
            for i in 0..3 {
                assert!((back[i] - x[i]).abs() < 1e-9);
            }
        }
    }

    /// The step to the edge lands on the edge
    #[test]
    fn step_to_edge_lands_on_the_cone() {
        let mut rng = StdRng::seed_from_u64(3);
        for _ in 0..100 {
            let u = inside_soc(&mut rng);
            let d = [
                rng.random_range(-1.0..1.0),
                rng.random_range(-1.0..1.0),
                rng.random_range(-1.0..1.0),
            ];
            let alpha = step_to_edge(BlockCone::SecondOrder, &u, &d);
            if alpha.is_finite() {
                let at: Vec<Float> = (0..3).map(|i| u[i] + alpha * d[i]).collect();
                let edge = at[0] - (at[1] * at[1] + at[2] * at[2]).sqrt();
                assert!(edge.abs() < 1e-9, "{edge}");
                // and just short of it is still inside
                let before: Vec<Float> = (0..3).map(|i| u[i] + 0.999 * alpha * d[i]).collect();
                assert!(before[0] > (before[1] * before[1] + before[2] * before[2]).sqrt());
            } else {
                let far: Vec<Float> = (0..3).map(|i| u[i] + 1e6 * d[i]).collect();
                assert!(far[0] >= (far[1] * far[1] + far[2] * far[2]).sqrt());
            }
        }
    }

    /// A random problem of the shape the contact solve poses -- contact rows,
    /// joint friction pairs and slip cones -- solved as Clarabel solves it
    #[test]
    fn solves_what_clarabel_solves() {
        let mut rng = StdRng::seed_from_u64(4);
        for trial in 0..200 {
            let n = rng.random_range(2..10);
            let contacts = rng.random_range(0..8);
            let frictions = rng.random_range(0..3);
            let slips = rng.random_range(0..4);

            let a = DMatrix::<Float>::from_fn(n, n, |_, _| rng.random_range(-1.0..1.0));
            let M = &a * a.transpose() + DMatrix::identity(n, n) * 0.1;
            let q = DVector::<Float>::from_fn(n, |_, _| rng.random_range(-1.0..1.0));
            let mut rows: Vec<Vec<Float>> = vec![];
            let mut h = vec![];
            let mut local_coef = vec![];
            let mut local_cost = vec![];
            let mut blocks = vec![];
            let mut push = |cone, len, local, blocks: &mut Vec<Block>| {
                let start = blocks.last().map_or(0, |b: &Block| b.start + b.len);
                blocks.push(Block {
                    cone,
                    start,
                    len,
                    local,
                });
            };
            for _ in 0..contacts {
                rows.push((0..n).map(|_| rng.random_range(-1.0..1.0)).collect());
                h.push(rng.random_range(0.0..1.0));
                local_coef.push(0.);
                push(BlockCone::Nonnegative, 1, None, &mut blocks);
            }
            for _ in 0..frictions {
                let j = rng.random_range(0..n);
                let mut along = vec![0.; n];
                along[j] = 1.;
                rows.push(along.clone());
                rows.push(along.iter().map(|v| -v).collect());
                h.extend([0., 0.]);
                local_coef.extend([-1., -1.]);
                push(
                    BlockCone::Nonnegative,
                    2,
                    Some(local_cost.len()),
                    &mut blocks,
                );
                local_cost.push(rng.random_range(0.01..1.0));
            }
            for _ in 0..slips {
                rows.push(vec![0.; n]);
                for _ in 0..2 {
                    rows.push((0..n).map(|_| rng.random_range(-1.0..1.0)).collect());
                }
                h.extend([0., 0., 0.]);
                local_coef.extend([-1., 0., 0.]);
                push(
                    BlockCone::SecondOrder,
                    3,
                    Some(local_cost.len()),
                    &mut blocks,
                );
                local_cost.push(rng.random_range(0.01..1.0));
            }
            let m = rows.len();
            let G = DMatrix::from_fn(m, n, |i, j| rows[i][j]);
            let qp = ConeQp {
                M: &M,
                q: &q,
                local_cost: &local_cost,
                G: &G,
                local_coef: &local_coef,
                h: &h,
                blocks: &blocks,
            };
            let tol = 1e-10;
            let ours = qp
                .solve(&Tolerances {
                    gap_abs: tol,
                    gap_rel: tol,
                    feas: tol,
                })
                .unwrap_or_else(|| panic!("trial {trial} did not converge"));

            // The same, as Clarabel is given it
            let n_local = local_cost.len();
            let width = n + n_local;
            let mut P = DMatrix::<Float>::zeros(width, width);
            P.view_mut((0, 0), (n, n)).copy_from(&M);
            let mut A = DMatrix::<Float>::zeros(m, width);
            A.view_mut((0, 0), (m, n)).copy_from(&G);
            for block in blocks.iter() {
                if let Some(k) = block.local {
                    for i in block.start..block.start + block.len {
                        A[(i, n + k)] = local_coef[i];
                    }
                }
            }
            let mut cones = vec![];
            for block in blocks.iter() {
                cones.push(match block.cone {
                    BlockCone::Nonnegative => NonnegativeConeT(block.len),
                    BlockCone::SecondOrder => SecondOrderConeT(block.len),
                });
            }
            let mut q_full: Vec<Float> = q.iter().copied().collect();
            q_full.extend(local_cost.iter());
            let settings = DefaultSettingsBuilder::default()
                .verbose(false)
                .tol_gap_abs(tol)
                .tol_gap_rel(tol)
                .tol_feas(tol)
                .build()
                .unwrap();
            let mut solver = DefaultSolver::new(
                &CscMatrix::from(P.row_iter()),
                &q_full,
                &if m == 0 {
                    CscMatrix::zeros((0, width))
                } else {
                    CscMatrix::from(A.row_iter())
                },
                &h,
                &cones,
                settings,
            )
            .unwrap();
            solver.solve();
            let theirs = DVector::from_column_slice(&solver.solution.x[..n]);
            assert!(matches!(
                solver.solution.status,
                clarabel::solver::SolverStatus::Solved
            ));

            // Both stop on a duality gap, which pins the objective to within
            // it but the velocities only to within its square root -- the
            // objective is quadratic about the optimum -- so that is what is
            // compared: the objective as a function of the velocities alone,
            // each block's own variable at the least it may be, and whether
            // the contact rows hold
            let objective = |v: &DVector<Float>| {
                let mut cost = 0.5 * v.dot(&(&M * v)) + q.dot(v);
                for block in blocks.iter() {
                    let Some(k) = block.local else { continue };
                    let gv: Vec<Float> = (block.start..block.start + block.len)
                        .map(|i| (G.row(i) * v)[0])
                        .collect();
                    let least = match block.cone {
                        BlockCone::Nonnegative => gv.iter().fold(0., |m: Float, g| m.max(g.abs())),
                        BlockCone::SecondOrder => (gv[1] * gv[1] + gv[2] * gv[2]).sqrt(),
                    };
                    cost += local_cost[k] * least;
                }
                cost
            };
            let (ours_cost, theirs_cost) = (objective(&ours.v), objective(&theirs));
            assert!(
                (ours_cost - theirs_cost).abs() < 1e-8 * theirs_cost.abs().max(1.),
                "trial {trial}: objective {ours_cost} vs {theirs_cost}"
            );
            for i in 0..contacts {
                let overshoot = (G.row(i) * &ours.v)[0] - h[i];
                assert!(
                    overshoot < 1e-8,
                    "trial {trial}: contact {i} violated by {overshoot}"
                );
            }
            let scale = theirs.amax().max(1.);
            assert!(
                (&ours.v - &theirs).amax() < 1e-4 * scale,
                "trial {trial}: {} vs {}",
                ours.v.transpose(),
                theirs.transpose()
            );
        }
    }
}
