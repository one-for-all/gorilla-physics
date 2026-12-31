//! A direct solve for the conic QPs of [`ContactModel::TwoPass`], tried before
//! the interior point method of [`cone_qp`](super::cone_qp).
//!
//! Most steps of most robots are plain once it is known what each constraint is
//! doing: this contact is closed and that one is parting, this joint is stuck and
//! that one is turning against its friction, this foot sticks. Then the
//! constraints that hold are a handful of linear equations, and the velocity
//! follows from one small factorisation, where an interior point method takes
//! ten or so to feel its way to the same place.
//!
//! So: guess what each constraint is doing, solve, and check the answer against
//! what was guessed -- a closed contact has to push, a stuck joint has to take
//! no more than its friction. Whatever does not agree is switched and the solve
//! run again. An answer that agrees with everything satisfies the optimality
//! conditions of the problem, which is convex, so it is *the* answer, to
//! rounding rather than to a stopping tolerance.
//!
//! A slipping contact is the one thing that is not linear, as its friction turns
//! with the velocity it is being solved for. But if it is known to slip at speed
//! `s`, then friction `p` of size `c` against that is `T v = -(s / c) p`, which
//! is linear: a row held not at rest but by something soft. What is left is to
//! find the `s` that makes `|p|` come out at `c`. That is the equation of a trust
//! region step, and Newton's method on `1 / |p|`, nearly a straight line in `s`,
//! solves it in a few rounds.
//!
//! Where contacts repeat each other, such as the four feet of a table or two
//! wheels on one axle, the velocity is still the only one there is, but the
//! impulses are not. Of all that do the job these are the smallest, so feet
//! share a weight evenly, and friction is shared by what each contact can give.
//!
//! A guess that has not settled in [`MAX_ROUNDS`] is handed back, for the
//! interior point method to solve.
//!
//! [`ContactModel::TwoPass`]: super::ContactModel::TwoPass

use itertools::izip;
use na::{DMatrix, DVector};

use super::cone_qp::{BlockCone, ConeQp, ConeQpSolution};
use crate::types::Float;

/// More rounds of guessing than a guess that settles ever takes
const MAX_ROUNDS: usize = 25;

/// More rows than this are left to the interior point method, whose cost grows
/// with them more slowly
const MAX_ROWS: usize = 48;

/// How small a pivot, against the diagonal it came from, says that a row repeats
/// others, so that the impulse the rows share is not determined: about where
/// what is left of a pivot is rounding
const REPEATED_ROW: Float = 1e-13;

/// What is added to the diagonal, against its largest entry, to solve rows that
/// do repeat each other. Refining takes its effect out again, and leaves of all
/// the impulses that do the job the smallest.
const RIDGE: Float = 1e-9;

/// The most rounds of taking the ridge's effect out again
const MAX_REFINING: usize = 10;

/// How far the answer may be from a guess and still agree with it, against the
/// size of the velocities or impulses in the problem
const ROUNDING: Float = 1e-12;

/// How far a row that is held may be from where it is held, on the same scale
const HELD: Float = 1e-10;

/// How far a slipping contact's friction may be from its cap, against the cap
const AT_CAP: Float = 1e-11;

/// The slip a contact that takes more than its cap is tried at first, against
/// the size of the velocities in the problem
const FIRST_SLIP: Float = 1e-9;

/// The most that friction from one contact costs over friction from another
const DEAREST: Float = 1e4;

/// What a constraint is doing
#[derive(Clone, Copy, PartialEq)]
enum Doing {
    /// Its rows are held at their targets by whatever impulse that takes
    Holding,
    /// Nothing: a contact that is parting
    Nothing,
    /// A joint turning against its friction, which pushes this way
    Rubbing(Float),
    /// A contact slipping at this speed
    Slipping(Float),
}

/// A constraint, over rows `start..start + len` of `Rows`
struct Constraint {
    start: usize,
    len: usize,
    /// The most impulse it can give; infinite for one that only pushes
    most: Float,
    doing: Doing,
}

impl ConeQp<'_> {
    /// The solution by guessing what each constraint does, or `None` if this
    /// problem is not one of those it can solve -- see the module's notes.
    pub fn solve_by_guess(&self) -> Option<ConeQpSolution> {
        let n = self.M.nrows();
        if self.G.nrows() > MAX_ROWS {
            return None;
        }

        // Each constraint as `row v` held at `target` by an impulse along `row`
        let mut constraints: Vec<Constraint> = Vec::with_capacity(self.blocks.len());
        // Which row of `G` each comes from, and the sign it is taken with
        let mut sources: Vec<(usize, Float)> = Vec::with_capacity(self.G.nrows());
        let mut targets: Vec<Float> = Vec::with_capacity(self.G.nrows());
        for block in self.blocks.iter() {
            let start = sources.len();
            let most = match (block.cone, block.len, block.local) {
                // A contact or a limit: s = h - G v >= 0, pushing along -G
                (BlockCone::Nonnegative, 1, None) => {
                    sources.push((block.start, -1.));
                    targets.push(-self.h[block.start]);
                    Float::INFINITY
                }
                // A joint's friction: |v_j| <= t, as the rows v_j and -v_j
                (BlockCone::Nonnegative, 2, Some(local)) => {
                    sources.push((block.start, 1.));
                    targets.push(0.);
                    self.local_cost[local]
                }
                // A slipping contact's: |T v| <= s, as an empty row and -T
                (BlockCone::SecondOrder, 3, Some(local)) => {
                    for k in 1..3 {
                        sources.push((block.start + k, -1.));
                        targets.push(0.);
                    }
                    self.local_cost[local]
                }
                _ => return None,
            };
            constraints.push(Constraint {
                start,
                len: sources.len() - start,
                most,
                doing: Doing::Holding,
            });
        }
        let m = sources.len();

        // With M = L L^T: `reach` is L^-1 rows^T, so that `coupling`, its square,
        // is what a unit impulse on one row does to the velocity along another
        let cholesky = self.M.clone().cholesky()?;
        let v_free = -cholesky.solve(self.q);
        let mut reach = DMatrix::zeros(n, m);
        for (j, &(i, sign)) in sources.iter().enumerate() {
            for k in 0..n {
                reach[(k, j)] = sign * self.G[(i, k)];
            }
        }
        let along_free = reach.tr_mul(&v_free);
        if !cholesky.l_dirty().solve_lower_triangular_mut(&mut reach) {
            return None;
        }
        let coupling = reach.tr_mul(&reach);

        let speed = 1. + v_free.amax();
        // A contact that would part anyway starts out parting
        for constraint in constraints.iter_mut() {
            let i = constraint.start;
            if constraint.most.is_infinite() && along_free[i] >= targets[i] {
                constraint.doing = Doing::Nothing;
            }
        }

        let mut pushes = vec![false; m];
        for constraint in constraints.iter().filter(|c| c.most.is_infinite()) {
            pushes[constraint.start] = true;
        }
        let mut impulse = DVector::zeros(m);
        let mut held: Vec<usize> = Vec::with_capacity(m);
        // How far each held row gives way to a unit of impulse
        let mut softness = vec![0.; m];
        // What each row's impulse costs where there is a choice: friction is
        // shared by what each contact can give
        let strongest = self.local_cost.iter().fold(0., |max: Float, &c| max.max(c));
        let mut cost = vec![1.; m];
        for constraint in constraints.iter().filter(|c| c.most.is_finite()) {
            for cost in &mut cost[constraint.start..constraint.start + constraint.len] {
                *cost = (strongest / constraint.most).powi(2).min(DEAREST);
            }
        }
        for _ in 0..MAX_ROUNDS {
            held.clear();
            for constraint in constraints.iter() {
                let rows = constraint.start..constraint.start + constraint.len;
                match constraint.doing {
                    Doing::Holding => {
                        softness[rows.clone()].fill(0.);
                        held.extend(rows);
                    }
                    Doing::Slipping(speed) => {
                        softness[rows.clone()].fill(speed / constraint.most);
                        held.extend(rows);
                    }
                    Doing::Nothing => impulse[constraint.start] = 0.,
                    Doing::Rubbing(way) => impulse[constraint.start] = way * constraint.most,
                }
            }
            for &i in held.iter() {
                impulse[i] = 0.;
            }
            let given = &along_free + &coupling * &impulse;
            let wanted: Vec<Float> = held.iter().map(|&i| targets[i] - given[i]).collect();
            let factor = Factor::new(&coupling, &held, &softness, &cost)?;
            for (&i, x) in held.iter().zip(factor.solve(&wanted, ROUNDING * speed)) {
                impulse[i] = x;
            }
            let along = &along_free + &coupling * &impulse;
            let off = |&i: &usize| along[i] + softness[i] * impulse[i] - targets[i];
            if !held.iter().all(|i| off(i).abs() <= HELD * speed) {
                // More is held than can be at once, such as a fourth foot a hair
                // shorter than the rest. What springs in the place of the rows
                // would pull on the most is what has to give.
                let strain = factor.substitute(&wanted);
                let (&i, _) = izip!(held.iter(), strain)
                    .filter(|&(&i, strain)| strain < 0. && pushes[i])
                    .min_by(|a, b| a.1.total_cmp(&b.1))?;
                let parting = constraints.iter_mut().find(|c| c.start == i)?;
                parting.doing = Doing::Nothing;
                continue;
            }
            let slips = slip_speeds(&constraints, &held, &impulse, &factor)?;
            let mut slips = slips.into_iter();

            // Does what each was guessed to do agree with the answer?
            let push = impulse.amax();
            let mut agreed = true;
            let overloaded = constraints.iter().any(|c| {
                c.doing == Doing::Holding
                    && c.len == 2
                    && impulse.rows(c.start, c.len).norm() > c.most
            });
            for constraint in constraints.iter_mut() {
                let i = constraint.start;
                let doing = match constraint.doing {
                    Doing::Holding if constraint.most.is_infinite() => {
                        if impulse[i] >= -ROUNDING * push {
                            Doing::Holding
                        } else {
                            Doing::Nothing
                        }
                    }
                    Doing::Holding => {
                        let size = impulse.rows(i, constraint.len).norm();
                        if size <= constraint.most {
                            Doing::Holding
                        } else if constraint.len == 1 {
                            Doing::Rubbing(impulse[i].signum())
                        } else {
                            Doing::Slipping(FIRST_SLIP * speed)
                        }
                    }
                    // Goes on until its friction is at the cap, or it sticks
                    Doing::Slipping(at) => {
                        let size = impulse.rows(i, constraint.len).norm();
                        let next = slips.next()?;
                        if (size - constraint.most).abs() <= AT_CAP * constraint.most {
                            Doing::Slipping(at)
                        } else if next > 0. {
                            Doing::Slipping(next)
                        } else if at > FIRST_SLIP * speed {
                            // Too far, or another contact's doing: closer first
                            Doing::Slipping(0.1 * at)
                        } else if overloaded {
                            // Another starts to slip, which this may be down to
                            Doing::Slipping(at)
                        } else {
                            Doing::Holding
                        }
                    }
                    Doing::Nothing if along[i] >= targets[i] - ROUNDING * speed => Doing::Nothing,
                    Doing::Rubbing(way) if way * along[i] <= ROUNDING * speed => {
                        Doing::Rubbing(way)
                    }
                    Doing::Nothing | Doing::Rubbing(_) => Doing::Holding,
                };
                agreed &= doing == constraint.doing;
                constraint.doing = doing;
            }
            if !agreed {
                continue;
            }

            let mut push = &reach * &impulse;
            if !cholesky.l_dirty().tr_solve_lower_triangular_mut(&mut push) {
                return None;
            }
            return Some(ConeQpSolution {
                v: v_free + push,
                z: self.duals(&constraints, &impulse),
            });
        }
        None
    }

    /// The impulses as [`ConeQp`] has them, one for each row of `G`
    fn duals(&self, constraints: &[Constraint], impulse: &DVector<Float>) -> Vec<Float> {
        let mut z = vec![0.; self.G.nrows()];
        for (block, constraint) in self.blocks.iter().zip(constraints) {
            let z = &mut z[block.start..block.start + block.len];
            let x = impulse.rows(constraint.start, constraint.len);
            match block.len {
                1 => z[0] = x[0].max(0.),
                2 => {
                    z[0] = (constraint.most - x[0]) / 2.;
                    z[1] = (constraint.most + x[0]) / 2.;
                }
                _ => {
                    z[0] = constraint.most;
                    z[1..].copy_from_slice(x.as_slice());
                }
            }
        }
        z
    }
}

/// The speeds at which the slipping contacts among `constraints` would take
/// just their caps, by a step of Newton's method from the speeds they were
/// solved for with `factor`, giving `impulse`
fn slip_speeds(
    constraints: &[Constraint],
    held: &[usize],
    impulse: &DVector<Float>,
    factor: &Factor,
) -> Option<Vec<Float>> {
    // Each slipping contact: its speed, its cap and where its rows are in `held`
    let slipping: Vec<(Float, Float, usize)> = constraints
        .iter()
        .filter_map(|constraint| match constraint.doing {
            Doing::Slipping(speed) => {
                let at = held.iter().position(|&i| i == constraint.start)?;
                Some((speed, constraint.most, at))
            }
            _ => None,
        })
        .collect();
    if slipping.is_empty() {
        return Some(vec![]);
    }

    let friction = |at: usize| [impulse[held[at]], impulse[held[at + 1]]];
    let count = slipping.len();
    // 1 / |p_k| - 1 / c_k, and what each speed does to it
    let mut slope = DMatrix::zeros(count, count);
    let mut left = DVector::zeros(count);
    for (k, &(_, cap, at)) in slipping.iter().enumerate() {
        let p = friction(at);
        left[k] = 1. / cap - 1. / p[0].hypot(p[1]);
    }
    for (j, &(_, cap, at)) in slipping.iter().enumerate() {
        let p = friction(at);
        let mut softer = vec![0.; held.len()];
        softer[at] = p[0] / cap;
        softer[at + 1] = p[1] / cap;
        let less = factor.solve(&softer, 0.);
        for (k, &(_, _, at)) in slipping.iter().enumerate() {
            let p = friction(at);
            slope[(k, j)] = (p[0] * less[at] + p[1] * less[at + 1]) / p[0].hypot(p[1]).powi(3);
        }
    }
    let step = slope.lu().solve(&left)?;
    Some(
        slipping
            .iter()
            .zip(step.iter())
            .map(|(slip, step)| slip.0 + step)
            .collect(),
    )
}

/// The equations for the impulses on the rows that are held, factored
struct Factor {
    /// The equations, row-major
    a: Vec<Float>,
    /// Their Cholesky factor, row-major in the lower triangle
    l: Vec<Float>,
    k: usize,
    /// Whether `l` is of `a` and a ridge on top
    ridged: bool,
}

impl Factor {
    /// Of the rows and columns `held` of `coupling`, with `softness` on the
    /// diagonal. If rows repeat each other there is more than one solution,
    /// and the cheapest by `cost` is the one that will be found.
    fn new(
        coupling: &DMatrix<Float>,
        held: &[usize],
        softness: &[Float],
        cost: &[Float],
    ) -> Option<Factor> {
        let k = held.len();
        let mut a = vec![0.; k * k];
        for (row, &i) in held.iter().enumerate() {
            for (column, &j) in held.iter().enumerate() {
                a[row * k + column] = coupling[(i, j)];
            }
            a[row * k + row] += softness[i];
        }
        let mut factor = Factor {
            l: vec![0.; k * k],
            a,
            k,
            ridged: false,
        };
        if factor.factor(REPEATED_ROW, |_| 0.) {
            return Some(factor);
        }
        let largest = (0..k).fold(0., |max: Float, i| max.max(coupling[(held[i], held[i])]));
        factor.ridged = true;
        factor
            .factor(0., |row| RIDGE * largest * cost[held[row]])
            .then_some(factor)
    }

    /// False if a row repeats others, or nearly, and no `ridge` helps it
    fn factor(&mut self, least: Float, ridge: impl Fn(usize) -> Float) -> bool {
        let (k, l) = (self.k, &mut self.l);
        for row in 0..k {
            for column in 0..=row {
                let mut value = self.a[row * k + column];
                for c in 0..column {
                    value -= l[row * k + c] * l[column * k + c];
                }
                if row > column {
                    l[row * k + column] = value / l[column * k + column];
                    continue;
                }
                value += ridge(row);
                if !(value > least * self.a[row * k + row]) {
                    return false;
                }
                l[row * k + row] = value.sqrt();
            }
        }
        true
    }

    fn solve(&self, wanted: &[Float], tolerance: Float) -> Vec<Float> {
        let k = self.k;
        let mut x = self.substitute(wanted);
        if self.ridged {
            // Each round leaves the ridge's share of the error, which is next to
            // nothing except along rows that nearly repeat others
            for _ in 0..MAX_REFINING {
                let mut left = wanted.to_vec();
                for row in 0..k {
                    for column in 0..k {
                        left[row] -= self.a[row * k + column] * x[column];
                    }
                }
                if left.iter().all(|left| left.abs() <= tolerance) {
                    break;
                }
                for (x, more) in x.iter_mut().zip(self.substitute(&left)) {
                    *x += more;
                }
            }
        }
        x
    }

    /// `x` becomes the solution of `l l^T x = x`
    fn substitute(&self, x: &[Float]) -> Vec<Float> {
        let mut x = x.to_vec();
        let (k, l) = (self.k, &self.l);
        for a in 0..k {
            for c in 0..a {
                x[a] -= l[a * k + c] * x[c];
            }
            x[a] /= l[a * k + a];
        }
        for a in (0..k).rev() {
            for c in a + 1..k {
                x[a] -= l[c * k + a] * x[c];
            }
            x[a] /= l[a * k + a];
        }
        x
    }
}

#[cfg(test)]
mod tests {
    use na::{DMatrix, DVector};
    use rand::{rngs::StdRng, Rng, SeedableRng};

    use super::super::cone_qp::Block;
    use super::*;

    /// What a random problem is made of. Contacts come first, then joints with
    /// dry friction, then slipping contacts.
    struct Problem {
        M: DMatrix<Float>,
        q: DVector<Float>,
        rows: Vec<DVector<Float>>,
        h: Vec<Float>,
        local_coef: Vec<Float>,
        local_cost: Vec<Float>,
        blocks: Vec<Block>,
    }

    impl Problem {
        fn new(rng: &mut StdRng) -> Problem {
            let n = rng.random_range(9..14);
            let a = DMatrix::<Float>::from_fn(n, n, |_, _| rng.random_range(-1.0..1.0));
            Problem {
                M: &a * a.transpose() + DMatrix::identity(n, n) * 0.1,
                q: random_row(rng, n),
                rows: vec![],
                h: vec![],
                local_coef: vec![],
                local_cost: vec![],
                blocks: vec![],
            }
        }

        fn push(
            &mut self,
            cone: BlockCone,
            rows: Vec<DVector<Float>>,
            coef: &[Float],
            cost: Option<Float>,
        ) {
            self.blocks.push(Block {
                cone,
                start: self.rows.len(),
                len: rows.len(),
                local: cost.map(|_| self.local_cost.len()),
            });
            self.local_cost.extend(cost);
            self.h.resize(self.h.len() + rows.len(), 0.);
            self.rows.extend(rows);
            self.local_coef.extend(coef);
        }

        fn contact(&mut self, row: DVector<Float>, h: Float) {
            self.push(BlockCone::Nonnegative, vec![row], &[0.], None);
            *self.h.last_mut().unwrap() = h;
        }

        fn joint_friction(&mut self, j: usize, most: Float) {
            let mut row = DVector::zeros(self.q.len());
            row[j] = 1.;
            let rows = vec![row.clone(), -row];
            self.push(BlockCone::Nonnegative, rows, &[-1., -1.], Some(most));
        }

        fn friction(&mut self, t1: DVector<Float>, t2: DVector<Float>, cap: Float) {
            let rows = vec![DVector::zeros(self.q.len()), t1, t2];
            self.push(BlockCone::SecondOrder, rows, &[-1., 0., 0.], Some(cap));
        }

        /// The solution, if it can be guessed, checked to be one: with the
        /// velocity `v` and the impulses `z` of a convex problem, that takes
        /// the momentum to balance, both to be in their cones, and no impulse
        /// where there is slack. Returns the caps it slips at, too.
        fn solve(&self) -> Option<(ConeQpSolution, usize)> {
            let G = DMatrix::from_fn(self.rows.len(), self.q.len(), |i, j| self.rows[i][j]);
            let solution = ConeQp {
                M: &self.M,
                q: &self.q,
                local_cost: &self.local_cost,
                G: &G,
                local_coef: &self.local_coef,
                h: &self.h,
                blocks: &self.blocks,
            }
            .solve_by_guess()?;

            let (v, z) = (&solution.v, &solution.z);
            let tol = 1e-8 * (1. + v.amax());
            let z_all = DVector::from_column_slice(z);
            let balance = &self.M * v + &self.q + G.tr_mul(&z_all);
            assert!(balance.amax() < tol, "momentum off by {}", balance.amax());
            let Gv = &G * v;
            let mut slipping = 0;
            for block in self.blocks.iter() {
                let i = block.start;
                let Some(local) = block.local else {
                    let slack = self.h[i] - Gv[i];
                    assert!(slack > -tol && z[i] >= 0., "slack {slack} impulse {}", z[i]);
                    assert!(slack * z[i] < tol, "slack {slack} impulse {}", z[i]);
                    continue;
                };
                // Friction does the most work it can against the motion
                let most = self.local_cost[local];
                let (took, speed, work) = if block.len == 2 {
                    let took = z[i + 1] - z[i];
                    (took.abs(), Gv[i].abs(), -took * Gv[i])
                } else {
                    let speed = Gv[i + 1].hypot(Gv[i + 2]);
                    slipping += (speed > 1e-6) as usize;
                    let work = z[i + 1] * Gv[i + 1] + z[i + 2] * Gv[i + 2];
                    (z[i + 1].hypot(z[i + 2]), speed, work)
                };
                assert!(took <= most * (1. + 1e-8), "took {took} of {most}");
                assert!(
                    (work - most * speed).abs() < tol,
                    "work {work} of {}",
                    most * speed
                );
            }
            Some((solution, slipping))
        }
    }

    fn random_row(rng: &mut StdRng, n: usize) -> DVector<Float> {
        DVector::from_fn(n, |_, _| rng.random_range(-1.0..1.0))
    }

    /// Whatever it returns is the solution, and it nearly always returns one,
    /// contacts slipping or not
    #[test]
    fn what_it_solves_is_solved() {
        let mut rng = StdRng::seed_from_u64(7);
        let (mut solved, mut slipping) = (0, 0);
        for _ in 0..500 {
            let mut problem = Problem::new(&mut rng);
            let n = problem.q.len();
            for _ in 0..rng.random_range(0..4) {
                let row = random_row(&mut rng, n);
                problem.contact(row, rng.random_range(0.0..1.0));
            }
            for _ in 0..rng.random_range(0..3) {
                problem.joint_friction(rng.random_range(0..n), rng.random_range(0.01..1.0));
            }
            for _ in 0..rng.random_range(0..4) {
                let (t1, t2) = (random_row(&mut rng, n), random_row(&mut rng, n));
                problem.friction(t1, t2, rng.random_range(0.001..1.0));
            }
            if let Some((_, slips)) = problem.solve() {
                solved += 1;
                slipping += slips;
            }
        }
        assert!(solved > 490, "solved {solved} of 500");
        assert!(slipping > 100, "only {slipping} contacts slipped");
    }

    /// Two wheels on one axle hold it sideways twice over. Which of them does
    /// it is open, but not that it is held, nor by more than both can give.
    #[test]
    fn contacts_that_repeat_each_other_share_the_load() {
        let mut rng = StdRng::seed_from_u64(8);
        for _ in 0..100 {
            let mut problem = Problem::new(&mut rng);
            let n = problem.q.len();
            let (ahead1, ahead2) = (random_row(&mut rng, n), random_row(&mut rng, n));
            let sideways = random_row(&mut rng, n);
            // The second can hardly give anything
            problem.friction(ahead1, sideways.clone(), 100.);
            problem.friction(ahead2, sideways, 0.01);
            assert!(problem.solve().is_some());
        }
    }

    /// Two feet in the same place share a weight evenly, and one a hair off the
    /// ground leaves it to the other
    #[test]
    fn feet_share_the_weight() {
        let mut rng = StdRng::seed_from_u64(9);
        for _ in 0..100 {
            let mut problem = Problem::new(&mut rng);
            // Falling along the row, so the contacts have to push
            let row = -&problem.q;
            problem.contact(row.clone(), 0.);
            let alone = problem.solve().unwrap().0.z[0];
            assert!(alone > 0.);
            problem.contact(row, 0.);
            let z = problem.solve().unwrap().0.z;
            assert!((z[0] - alone / 2.).abs() < 1e-6 * alone);
            assert!((z[1] - alone / 2.).abs() < 1e-6 * alone);
            problem.h[1] = 1e-6;
            let z = problem.solve().unwrap().0.z;
            assert!((z[0] - alone).abs() < 1e-8 * alone);
            assert_eq!(z[1], 0.);
        }
    }
}
