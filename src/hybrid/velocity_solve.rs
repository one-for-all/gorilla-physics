//! The velocity solve that ends a step: contacts, joint limits, loop closures
//! and dry friction, posed as one convex problem over the stacked velocity.

use clarabel::{
    algebra::CscMatrix,
    solver::{
        DefaultSettings, DefaultSolver, IPSolver,
        SupportedConeT::{self, NonnegativeConeT, SecondOrderConeT, ZeroConeT},
    },
};
use itertools::izip;
use na::{DMatrix, DVector, Matrix1xX, Matrix3xX};

use super::{
    cone_qp::{Block, BlockCone, ConeQp, Tolerances},
    contacts::ContactRow,
    profile::{Phase, StepProfile},
};
use crate::types::Float;

/// How `Hybrid::step` turns a contact's coefficient of friction into what
/// the velocity solve is allowed to do.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ContactModel {
    /// Each contact's velocity is held inside the dual friction cone,
    /// `v_n >= mu * |v_t|`, in one solve.
    ///
    /// That one constraint is both "do not penetrate" and "friction", and the
    /// only thing it can ask of a sliding contact is that it separate: a
    /// contact slipping at `v_t` leaves the surface at `mu * |v_t|`, however
    /// light the load on it. A skid-steer robot turning on the spot scrubs
    /// every tyre sideways and so hops on all four of them, and two contacts
    /// whose normals are further apart than the cone's opening weld the bodies
    /// together. The default, because every scene and test was tuned on it.
    Cone,

    /// Non-penetration and friction solved apart, in two solves a step.
    ///
    /// The first holds each contact to `v_n >= 0` and nothing else, and reads
    /// the normal impulse `lambda_n` each one needed out of the solver's dual.
    /// The second keeps those rows and charges every contact
    /// `mu * lambda_n * |v_t|` for slipping, through a slack in a second order
    /// cone -- the max-dissipation form of Coulomb friction, the same way
    /// joint dry friction is charged. So a contact sticks while what holding
    /// it takes is under `mu * lambda_n`, and slides against that much
    /// friction once it is not, with no lift at all.
    ///
    /// This is one round of Kaufman et al. (2008)'s staggered projections: the
    /// cap comes from a solve without friction, so it misses what friction
    /// itself does to the normal load -- the front wheels loaded up under
    /// braking. At a substep of a few hundred microseconds that is small. Costs
    /// a second contact solve whenever something is touching with friction.
    TwoPass,
}

/// How much of its gap the velocity before any contact acts has to close in
/// a step for a contact to be solved with from the start; one that closes less
/// is left out until the answer says otherwise -- see
/// `VelocitySolve::solve_screened`. Half is a guess, and only a guess: what
/// makes the answer right is checking it against every row left out, and a
/// guess that leaves out too much costs a second solve, nothing more.
const SCREEN: Float = 0.5;

/// How small an eigenvalue of `A^T A`, against its largest, marks a direction
/// the equality rows `A` leave free -- see `VelocitySolve::solve_dense`. The
/// rows a weld repeats are the same rows exactly, so what they leave is zero
/// to rounding, a dozen orders of magnitude down.
pub(super) const NULL_SPACE_EIGENVALUE: Float = 1e-12;

/// What every velocity solve in a step shares, whichever contact rows it is
/// given: the mass matrix and free velocity, the joints' equality and range
/// constraints, and their dry friction.
///
/// The optimization on the primal for the final velocity:
///
/// ```text
/// min_v,t,s 1/2 * (||v - v_free||_M)^2 + dt * γ^T * t + c^T * s
///      s.t. Jv + b ∈ K
///           |Sv| <= t, elementwise
///           ||T_k v|| <= s_k, for each slipping contact k
///  where
///      v is the final velocity, t is the auxiliary variable for modeling dry friction
///      γ is the non-zero dry friction on each joint
///      v_free is free velocity under no constraints
///      M is the mass matrix
///      J is the Jacobian that maps system velocity to constraint space velocity
///      K is the velocity constraint cone
///      b is zero but for each contact's normal row, which holds the gap that
///        contact may close this step over dt -- see `Contact::gap`
///      S is the selection matrix for non-zero dry friction joints
///      T_k maps system velocity to contact k's tangential velocity, and c_k
///      is the most impulse its friction may resist slipping with
/// ```
///
/// The friction term is the max-dissipation form of Coulomb friction: at the
/// optimum t = |Sv|, so it contributes dt * Σ γ_j*|v_j|, whose subgradient puts
///      M(v - v_free) = -dt * γ*sign(v) + J^T*λ
/// into the stationarity condition -- a torque of magnitude γ_j opposing motion
/// once the joint slides, and anything within [-γ_j, γ_j] holding it still while
/// it sticks. The dt turns that torque into an impulse, so both terms of the
/// objective are energies; without it friction would grow as the step shrinks.
///
/// Each joint gets its own t_j. One shared ||Sv|| <= t would couple them, letting
/// a fast joint inflate t and pay for a second joint's motion. Per joint, |v_j| <=
/// t_j is a pair of half-spaces, which is cheaper than a second order cone.
///
/// A slipping contact's s_k is the same thing in two dimensions: its slip is a
/// vector in the tangent plane, so the bound is a second order cone, and c_k is
/// already an impulse -- `mu * lambda_n` -- so it takes no dt.
pub(super) struct VelocitySolve<'a> {
    pub M: &'a DMatrix<Float>,
    pub v_free: &'a DVector<Float>,
    pub constraint_Js: &'a [DMatrix<Float>],
    pub vel_constraint_Js: &'a [Matrix1xX<Float>],
    pub friction_joints: &'a [(usize, Float)],
    pub dt: Float,
    pub settings: DefaultSettings<Float>,
    /// Whether to solve by [`cone_qp`] first -- see [`VelocitySolve::solve`]
    pub dense: bool,
    /// Whether to guess what each constraint does before that -- see
    /// [`ConeQp::solve_by_guess`]
    pub direct: bool,
    /// What [`equality_null_space`] makes of `constraint_Js`, when `dense` is
    /// going to want it. Held rather than taken in `solve_dense`, which runs
    /// several times a step over the same rows.
    pub free: Option<DMatrix<Float>>,
}

/// The velocities the equality rows `constraint_Js` leave free, as the columns
/// of a matrix; none at all if there are no rows. A weld may well state the same
/// thing twice, which is a direction missing from the null space rather than a
/// singular system to factor.
pub(super) fn equality_null_space(
    constraint_Js: &[DMatrix<Float>],
    total_dof: usize,
) -> Option<DMatrix<Float>> {
    let equalities: Vec<Matrix1xX<Float>> = constraint_Js
        .iter()
        .flat_map(|J| J.row_iter().map(|row| row.into_owned()).collect::<Vec<_>>())
        .collect();
    if equalities.is_empty() {
        return None;
    }
    let A = DMatrix::from_rows(&equalities);
    let eigen = (A.transpose() * &A).symmetric_eigen();
    let largest = eigen.eigenvalues.amax();
    let columns: Vec<DVector<Float>> = (0..total_dof)
        .filter(|&i| eigen.eigenvalues[i] <= NULL_SPACE_EIGENVALUE * largest)
        .map(|i| eigen.eigenvectors.column(i).into_owned())
        .collect();
    Some(if columns.is_empty() {
        DMatrix::zeros(total_dof, 0)
    } else {
        DMatrix::from_columns(&columns)
    })
}

impl VelocitySolve<'_> {
    /// Solve for the next velocity with the contacts as `contact_rows` -- each
    /// a row of `-J`, so that `Jv + contact_offsets` lands in the cone
    /// `contact_cones` gives it -- and with each of `slips` charged its cap for
    /// every unit of tangential velocity, `slips` being a contact's jacobian in
    /// its own frame
    /// (normal, tangent, bitangent) and that cap.
    ///
    /// Returns the velocity, and the dual of the contact rows: the impulse each
    /// one carried, in the cone's own coordinates.
    ///
    /// Solved by the dense interior point method in [`cone_qp`] when
    /// `dense` says to -- the same method as Clarabel's, stopped on the same
    /// test at the same tolerances, written for problems of this size -- and
    /// by Clarabel itself otherwise, or when that does not converge: a
    /// problem with no solution, say, which only Clarabel can tell apart from
    /// a hard one.
    pub(super) fn solve(
        &self,
        contact_rows: &[Matrix1xX<Float>],
        contact_offsets: &[Float],
        contact_cones: Vec<SupportedConeT<Float>>,
        slips: &[(&Matrix3xX<Float>, Float)],
        profile: &mut StepProfile,
    ) -> (DVector<Float>, Vec<Float>) {
        if self.dense {
            if let Some(solution) = self.solve_dense(
                contact_rows,
                contact_offsets,
                &contact_cones,
                slips,
                profile,
            ) {
                return solution;
            }
        }
        self.solve_clarabel(contact_rows, contact_offsets, contact_cones, slips, profile)
    }

    /// [`VelocitySolve::solve`] with non-negative contact rows `rows`, over
    /// just the ones `held` marks -- and then over those it left out that the
    /// answer turns out to break, as many times as it takes.
    ///
    /// Most of the contacts two meshes in mesh report at speed are reported
    /// ahead of time: features within reach of each other, nowhere near to
    /// closing the gap between them this step. A row like that is slack at
    /// the optimum and carries nothing, so the optimum is the same without
    /// it -- and the solve, whose every iteration is a pass over its rows,
    /// is that much cheaper. Whether a row can be left out is a guess, made by
    /// the caller from the velocity before any contact acts; it is checked
    /// against the answer, and a row the answer breaks is put back and the
    /// solve run again. A solution that keeps every row it was not asked to
    /// keep is the solution of the whole problem, since it is optimal over a
    /// larger set than the whole problem allows. The impulse a row left out
    /// carries is zero, which is what the whole problem would have given it.
    fn solve_screened(
        &self,
        rows: &[Matrix1xX<Float>],
        offsets: &[Float],
        held: &mut [bool],
        slips: &[(&Matrix3xX<Float>, Float)],
        profile: &mut StepProfile,
    ) -> (DVector<Float>, Vec<Float>) {
        loop {
            let index: Vec<usize> = (0..rows.len()).filter(|&i| held[i]).collect();
            let kept_rows: Vec<Matrix1xX<Float>> = index.iter().map(|&i| rows[i].clone()).collect();
            let kept_offsets: Vec<Float> = index.iter().map(|&i| offsets[i]).collect();
            let cones = match index.len() {
                0 => vec![],
                n => vec![NonnegativeConeT(n)],
            };
            let (v, kept_lambda) = self.solve(&kept_rows, &kept_offsets, cones, slips, profile);

            // Put back every row left out that the answer closes faster than
            // its gap allows, to within what the solve holds the rest to
            let mut broken = false;
            for i in 0..rows.len() {
                let slack = self.settings.tol_feas * (1. + offsets[i].abs());
                if !held[i] && (&rows[i] * &v)[0] > offsets[i] + slack {
                    held[i] = true;
                    broken = true;
                }
            }
            if !broken {
                let mut lambda = vec![0.; rows.len()];
                for (k, &i) in index.iter().enumerate() {
                    lambda[i] = kept_lambda[k];
                }
                return (v, lambda);
            }
        }
    }

    /// [`VelocitySolve::solve`] by [`cone_qp`], or `None` if it does not
    /// converge.
    ///
    /// The equality rows -- loop closures and welds -- are taken out first, by
    /// solving over the velocities they leave free: `v = N w`, with the columns
    /// of `N` spanning their null space. They all hold at zero, so that is all
    /// of them, and it leaves a problem with nothing but cones in it.
    fn solve_dense(
        &self,
        contact_rows: &[Matrix1xX<Float>],
        contact_offsets: &[Float],
        contact_cones: &[SupportedConeT<Float>],
        slips: &[(&Matrix3xX<Float>, Float)],
        profile: &mut StepProfile,
    ) -> Option<(DVector<Float>, Vec<Float>)> {
        let total_dof = self.M.nrows();
        if total_dof == 0 {
            return None;
        }

        // The free directions, if anything is held
        let free = &self.free;
        if free.as_ref().is_some_and(|N| N.ncols() == 0) {
            // Held still outright; no velocity to solve for
            return None;
        }
        let width = free.as_ref().map_or(total_dof, |N| N.ncols());
        // A row over the velocities, as a row over what is solved for
        let over_free = |row: &Matrix1xX<Float>| -> Matrix1xX<Float> {
            match free {
                Some(N) => row * N,
                None => row.clone(),
            }
        };

        let mut rows: Vec<Matrix1xX<Float>> = vec![];
        let mut h: Vec<Float> = vec![];
        let mut local_coef: Vec<Float> = vec![];
        let mut local_cost: Vec<Float> = vec![];
        let mut blocks: Vec<Block> = vec![];
        let mut push_block = |cone, len, local| {
            let start = blocks.last().map_or(0, |b: &Block| b.start + b.len);
            blocks.push(Block {
                cone,
                start,
                len,
                local,
            });
        };

        // The contact rows, in whichever cones they came in
        for (row, offset) in contact_rows.iter().zip(contact_offsets.iter()) {
            rows.push(over_free(row));
            h.push(*offset);
            local_coef.push(0.);
        }
        for cone in contact_cones.iter() {
            match cone {
                NonnegativeConeT(len) => {
                    for _ in 0..*len {
                        push_block(BlockCone::Nonnegative, 1, None);
                    }
                }
                SecondOrderConeT(len) => push_block(BlockCone::SecondOrder, *len, None),
                _ => return None,
            }
        }

        // Range limits reached, each held to not close any further
        for row in self.vel_constraint_Js.iter() {
            rows.push(over_free(row));
            h.push(0.);
            local_coef.push(0.);
            push_block(BlockCone::Nonnegative, 1, None);
        }

        // |v_j| <= t_j for each joint with dry friction, at dt * friction per
        // unit of t_j
        for (icol_v, friction) in self.friction_joints.iter() {
            let mut along = Matrix1xX::zeros(total_dof);
            along[*icol_v] = 1.;
            let along = over_free(&along);
            rows.push(along.clone());
            rows.push(-along);
            h.extend([0., 0.]);
            local_coef.extend([-1., -1.]);
            push_block(BlockCone::Nonnegative, 2, Some(local_cost.len()));
            local_cost.push(friction * self.dt);
        }

        // (s_k, T_k v) in the second order cone for each slipping contact, at
        // its cap per unit of s_k
        for (contact_J, cap) in slips.iter() {
            rows.push(Matrix1xX::zeros(width));
            for k in 1..3 {
                rows.push(over_free(&-contact_J.row(k).into_owned()));
            }
            h.extend([0., 0., 0.]);
            local_coef.extend([-1., 0., 0.]);
            push_block(BlockCone::SecondOrder, 3, Some(local_cost.len()));
            local_cost.push(*cap);
        }

        let G = if rows.is_empty() {
            DMatrix::zeros(0, width)
        } else {
            DMatrix::from_rows(&rows)
        };
        let q_full = -(self.M * self.v_free);
        let (M, q) = match free {
            Some(N) => (N.transpose() * self.M * N, N.transpose() * q_full),
            None => (self.M.clone(), q_full),
        };
        let qp = ConeQp {
            M: &M,
            q: &q,
            local_cost: &local_cost,
            G: &G,
            local_coef: &local_coef,
            h: &h,
            blocks: &blocks,
        };
        let tolerances = Tolerances {
            gap_abs: self.settings.tol_gap_abs,
            gap_rel: self.settings.tol_gap_rel,
            feas: self.settings.tol_feas,
        };
        profile.mark(Phase::Assemble);

        let guessed = if self.direct {
            qp.solve_by_guess()
        } else {
            None
        };
        let solution = guessed.or_else(|| qp.solve(&tolerances));
        profile.mark(Phase::Solve);
        let solution = solution?;
        let v = match free {
            Some(N) => N * solution.v,
            None => solution.v,
        };
        let contact_dof = contact_rows.len();
        Some((v, solution.z[..contact_dof].to_vec()))
    }

    /// [`VelocitySolve::solve`] by Clarabel
    fn solve_clarabel(
        &self,
        contact_rows: &[Matrix1xX<Float>],
        contact_offsets: &[Float],
        contact_cones: Vec<SupportedConeT<Float>>,
        slips: &[(&Matrix3xX<Float>, Float)],
        profile: &mut StepProfile,
    ) -> (DVector<Float>, Vec<Float>) {
        let total_dof = self.M.nrows();
        let num_friction = self.friction_joints.len();
        // v, then one t per friction joint, then one s per slipping contact
        let num_var = total_dof + num_friction + slips.len();

        let P = if num_var > total_dof {
            // t and s only ever enter the objective linearly, so their block of P is zero
            let mut P_full: DMatrix<Float> = DMatrix::zeros(num_var, num_var);
            P_full
                .view_mut((0, 0), (total_dof, total_dof))
                .copy_from(self.M);
            CscMatrix::from(P_full.row_iter())
        } else {
            CscMatrix::from(self.M.row_iter())
        };
        let g = -self.v_free.transpose() * self.M;
        let mut q: Vec<Float> = Vec::from(g.as_slice());
        q.extend(
            self.friction_joints
                .iter()
                .map(|(_, friction)| friction * self.dt),
        );
        q.extend(slips.iter().map(|(_, cap)| *cap));

        let contact_dof: usize = contact_rows.len();
        let constraint_dof: usize = self.constraint_Js.iter().map(|j| j.shape().0).sum();
        let vel_constraint_dof: usize = self.vel_constraint_Js.len();
        let friction_dof: usize = num_friction * 2; // two half-spaces per joint
        let slip_dof: usize = slips.len() * 3; // (s_k, T_k v) per contact

        let mut rows: Vec<Matrix1xX<Float>> = contact_rows.to_vec();
        for constraint_J in self.constraint_Js.iter() {
            rows.extend(constraint_J.row_iter().map(|r| r.into_owned()));
        }
        rows.extend(self.vel_constraint_Js.iter().cloned());

        let A = if rows.len() + friction_dof + slip_dof > 0 {
            let mut J: DMatrix<Float> =
                DMatrix::zeros(rows.len() + friction_dof + slip_dof, num_var);
            for (irow, row) in rows.iter().enumerate() {
                J.view_mut((irow, 0), (1, total_dof)).copy_from(row);
            }
            // |v_j| <= t_j, as the half-space pair v_j - t_j <= 0 and -v_j - t_j <= 0
            for (i_friction, (icol_v, _)) in self.friction_joints.iter().enumerate() {
                let irow = rows.len() + i_friction * 2;
                let icol_t = total_dof + i_friction;
                J[(irow, *icol_v)] = 1.;
                J[(irow, icol_t)] = -1.;
                J[(irow + 1, *icol_v)] = -1.;
                J[(irow + 1, icol_t)] = -1.;
            }
            // (s_k, T_k v) in the second order cone, negated as the contacts are
            for (i_slip, (contact_J, _)) in slips.iter().enumerate() {
                let irow = rows.len() + friction_dof + i_slip * 3;
                let icol_s = total_dof + num_friction + i_slip;
                J[(irow, icol_s)] = -1.;
                J.view_mut((irow + 1, 0), (2, total_dof))
                    .copy_from(&-contact_J.rows(1, 2));
            }
            CscMatrix::from(J.row_iter())
        } else {
            CscMatrix::zeros((0, num_var))
        };
        // A contact's offset is how fast its normal row may close: the gap
        // it has left, over the step. Everything else holds at zero.
        assert_eq!(contact_offsets.len(), contact_dof);
        let mut b = contact_offsets.to_vec();
        b.resize(A.m, 0.);
        let mut cones = contact_cones;
        assert_eq!(
            contact_dof + constraint_dof + vel_constraint_dof + friction_dof + slip_dof,
            A.m
        );
        if constraint_dof > 0 {
            cones.push(ZeroConeT(constraint_dof));
        }
        if vel_constraint_dof > 0 {
            cones.push(NonnegativeConeT(vel_constraint_dof));
        }
        if friction_dof > 0 {
            cones.push(NonnegativeConeT(friction_dof));
        }
        cones.extend(std::iter::repeat_n(SecondOrderConeT(3), slips.len()));

        let mut solver = DefaultSolver::new(&P, &q, &A, &b, &cones, self.settings.clone()).unwrap();
        profile.mark(Phase::Assemble);

        let solution = if total_dof > 0 {
            solver.solve();
            // drop the trailing slacks t and s, keeping the velocity
            (
                DVector::from(solver.solution.x[..total_dof].to_vec()),
                solver.solution.z[..contact_dof].to_vec(),
            )
        } else {
            (DVector::zeros(0), vec![])
        };
        profile.mark(Phase::Solve);
        solution
    }

    /// The step's velocity by [`ContactModel::Cone`]: one solve, each contact
    /// a second order cone.
    pub(super) fn solve_cone(
        &self,
        contacts: &[ContactRow],
        profile: &mut StepProfile,
    ) -> DVector<Float> {
        // Note: multiply by -1 to fit the second order cone formulation
        let rows: Vec<Matrix1xX<Float>> = contacts
            .iter()
            .flat_map(|ContactRow { J, mu, .. }| [-J.row(0), -*mu * J.row(1), -*mu * J.row(2)])
            .collect();
        let offsets: Vec<Float> = contacts
            .iter()
            .flat_map(|contact| [contact.gap / self.dt, 0., 0.])
            .collect();
        let cones = vec![SecondOrderConeT(3); contacts.len()];
        self.solve(&rows, &offsets, cones, &[], profile).0
    }

    /// The step's velocity by [`ContactModel::TwoPass`]: non-penetration, then
    /// the same with friction.
    pub(super) fn solve_two_pass(
        &self,
        contacts: &[ContactRow],
        profile: &mut StepProfile,
    ) -> DVector<Float> {
        let rows: Vec<Matrix1xX<Float>> =
            contacts.iter().map(|contact| -contact.J.row(0)).collect();
        let offsets: Vec<Float> = contacts
            .iter()
            .map(|contact| contact.gap / self.dt)
            .collect();
        // The contacts worth solving with: see `solve_screened`
        let mut held: Vec<bool> = izip!(rows.iter(), offsets.iter())
            .map(|(row, offset)| *offset <= 0. || (row * self.v_free)[0] > SCREEN * offset)
            .collect();

        // Pass 1: no penetration and nothing else, for the normal
        // impulse each contact carries when friction has no say
        let (v, lambda_n) = self.solve_screened(&rows, &offsets, &mut held, &[], profile);

        // Pass 2: the same, with each contact charged for slipping
        // at the most friction that impulse allows.
        //
        // A contact that carried nothing has nothing to charge, and
        // nothing is what an impulse below the solve's own tolerance
        // is: an interior point method never sets a dual to zero, so
        // every contact merely within reach -- a gear tooth that has
        // yet to touch -- comes back carrying a few times 1e-14.
        // Charging it that for slipping is a cone a dozen orders of
        // magnitude smaller than the rest, which is no friction at
        // all and a hard problem to solve.
        let negligible = self.settings.tol_feas;
        let slips: Vec<(&Matrix3xX<Float>, Float)> = izip!(contacts.iter(), lambda_n)
            .filter(|(_, lambda_n)| *lambda_n > negligible)
            .map(|(contact, lambda_n)| (&contact.J, contact.mu * lambda_n))
            .filter(|(_, cap)| *cap > 0.)
            .collect();
        if slips.is_empty() {
            v
        } else {
            self.solve_screened(&rows, &offsets, &mut held, &slips, profile)
                .0
        }
    }
}
