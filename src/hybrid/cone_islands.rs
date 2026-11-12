//! The [`ContactModel::Cone`](super::ContactModel::Cone) velocity solve, one
//! island at a time -- what [`Hybrid::set_dense_cone_solve`] turns on.
//!
//! A scene's bodies only interact through the rows of the solve: the mass
//! matrix is block diagonal, one block per articulated, deformable or cloth,
//! and a row couples two of them only if it reads the velocities of both -- a
//! contact between them, say. So the solve falls apart into independent
//! problems, one per group of bodies the rows tie together, and solving each
//! on its own is solving the whole: the same objective, the same constraints,
//! summed. A robot and a can it is not touching are two problems, and each is
//! a fraction the size of the two together.
//!
//! Each island is solved by [`VelocitySolve`] with `dense` set, i.e. by
//! [`cone_qp`](super::cone_qp) -- the method Clarabel uses, stopped on its test
//! at its tolerances -- with Clarabel behind it for an island that does not
//! converge.
//!
//! Before that, a contact that repeats another in its island is dropped.
//! Two colliders on one body touching the ground at the same point -- the
//! can's prism of six crossed boxes does so at each of its twelve corners --
//! report the same contact twice, and a constraint stated twice is the same
//! constraint: the answer is unchanged, and the solve has half the rows.
//!
//! [`Hybrid::set_dense_cone_solve`]: super::Hybrid::set_dense_cone_solve

use clarabel::solver::{DefaultSettings, SupportedConeT::SecondOrderConeT};
use na::{DMatrix, DVector, Matrix1xX, Matrix3xX};

use super::{profile::StepProfile, VelocitySolve, NULL_SPACE_EIGENVALUE};
use crate::types::Float;

/// How far each island is solved: the duality gap, absolute and relative, and
/// the residuals, at most this. See [`converged`].
const ISLAND_TOLERANCE: Float = 1e-9;

/// `settings`, stopping no looser than [`ISLAND_TOLERANCE`].
///
/// Clarabel's default stop is a relative gap of 1e-7, but on the whole scene
/// it lands far past that: its last iteration converges fast enough that the
/// same steps come out to the last digit at 1e-7, 1e-8 and 1e-9. Stopped at
/// 1e-7 for real -- which is what `cone_qp` does, and what Clarabel does on an
/// island -- the friction of a sliding foot is a little off every step, in the
/// same direction, and a walking Bittle X ended 4.7 cm from where it did on
/// Clarabel after 4 s. At 1e-9 it ends within a millimetre of Clarabel, and
/// of the same solve at 1e-10, so that is converged; it costs a few percent
/// over 1e-7.
fn converged(settings: &DefaultSettings<Float>) -> DefaultSettings<Float> {
    let mut settings = settings.clone();
    settings.tol_gap_abs = settings.tol_gap_abs.min(ISLAND_TOLERANCE);
    settings.tol_gap_rel = settings.tol_gap_rel.min(ISLAND_TOLERANCE);
    settings.tol_feas = settings.tol_feas.min(ISLAND_TOLERANCE);
    settings
}

/// How close two contacts' rows and offsets have to be, relative to their
/// size, to be one contact reported twice. The two copies are the same point
/// worked out through two colliders' transforms, which differ by rounding --
/// parts in 1e16 -- and nothing physical is within orders of magnitude of
/// this.
const SAME_CONTACT: Float = 1e-12;

/// The columns of the stacked velocity one body owns: an articulated, a
/// deformable or a cloth.
pub(super) struct Block {
    pub start: usize,
    pub len: usize,
}

/// What [`solve`] needs of the step, over the whole stacked velocity.
pub(super) struct WholeProblem<'a> {
    pub M: &'a DMatrix<Float>,
    pub v_free: &'a DVector<Float>,
    /// Each contact's jacobian in its own frame, its friction coefficient and
    /// the gap it may close this step
    pub contact_Js: &'a [(Matrix3xX<Float>, Float, Float)],
    pub constraint_Js: &'a [DMatrix<Float>],
    pub vel_constraint_Js: &'a [Matrix1xX<Float>],
    pub friction_joints: &'a [(usize, Float)],
    pub dt: Float,
    pub settings: &'a DefaultSettings<Float>,
}

/// The velocity of everything after the step's contacts and constraints, as
/// `ContactModel::Cone` solves it, solved island by island.
pub(super) fn solve(
    whole: &WholeProblem,
    blocks: &[Block],
    profile: &mut StepProfile,
) -> DVector<Float> {
    let total_dof = whole.M.nrows();
    let mut v = DVector::zeros(total_dof);
    if blocks.is_empty() || total_dof == 0 {
        return v;
    }
    let settings = converged(whole.settings);

    let mut block_of = vec![0; total_dof];
    for (b, block) in blocks.iter().enumerate() {
        block_of[block.start..block.start + block.len].fill(b);
    }
    // The bodies a row reads, by whether a column is non-zero in it
    let touched = |nonzero: &dyn Fn(usize) -> bool| -> Vec<usize> {
        blocks
            .iter()
            .enumerate()
            .filter(|(_, block)| (block.start..block.start + block.len).any(nonzero))
            .map(|(b, _)| b)
            .collect()
    };
    let contact_blocks: Vec<Vec<usize>> = whole
        .contact_Js
        .iter()
        .map(|(J, _, _)| touched(&|c| J.column(c).iter().any(|&x| x != 0.)))
        .collect();
    let constraint_blocks: Vec<Vec<usize>> = whole
        .constraint_Js
        .iter()
        .map(|J| touched(&|c| J.column(c).iter().any(|&x| x != 0.)))
        .collect();
    let vel_blocks: Vec<Vec<usize>> = whole
        .vel_constraint_Js
        .iter()
        .map(|row| touched(&|c| row[c] != 0.))
        .collect();

    // Bodies tied together by a row are one island
    let mut parent: Vec<usize> = (0..blocks.len()).collect();
    fn root(parent: &mut [usize], mut b: usize) -> usize {
        while parent[b] != b {
            parent[b] = parent[parent[b]];
            b = parent[b];
        }
        b
    }
    for group in contact_blocks
        .iter()
        .chain(constraint_blocks.iter())
        .chain(vel_blocks.iter())
    {
        for pair in group.windows(2) {
            let (a, b) = (root(&mut parent, pair[0]), root(&mut parent, pair[1]));
            if a != b {
                parent[a.max(b)] = a.min(b);
            }
        }
    }
    // Islands numbered by their first body, so the order never depends on
    // anything but the scene. A row that reads nothing is kept with the first
    // island: it says the same thing whatever it is solved beside.
    let mut island_of_root = vec![usize::MAX; blocks.len()];
    let mut island_of_block = vec![0; blocks.len()];
    let mut islands = 0;
    for b in 0..blocks.len() {
        let r = root(&mut parent, b);
        if island_of_root[r] == usize::MAX {
            island_of_root[r] = islands;
            islands += 1;
        }
        island_of_block[b] = island_of_root[r];
    }
    let island_of = |group: &[usize]| group.first().map_or(0, |&b| island_of_block[b]);

    for island in 0..islands {
        // The island's columns, in order, and where each lands in it
        let cols: Vec<usize> = blocks
            .iter()
            .enumerate()
            .filter(|(b, _)| island_of_block[*b] == island)
            .flat_map(|(_, block)| block.start..block.start + block.len)
            .collect();
        let n = cols.len();
        let mut local = vec![usize::MAX; total_dof];
        for (i, &c) in cols.iter().enumerate() {
            local[c] = i;
        }
        let row_over = |row: &dyn Fn(usize) -> Float| Matrix1xX::from_fn(n, |_, i| row(cols[i]));

        let M = DMatrix::from_fn(n, n, |r, c| whole.M[(cols[r], cols[c])]);
        let v_free = DVector::from_fn(n, |r, _| whole.v_free[cols[r]]);

        // Contact rows as the Cone model poses them: (normal, mu * tangents)
        // in the second order cone, with the gap the normal may close
        let mut rows: Vec<Matrix1xX<Float>> = vec![];
        let mut offsets: Vec<Float> = vec![];
        for ((J, mu, gap), group) in whole.contact_Js.iter().zip(contact_blocks.iter()) {
            if island_of(group) != island {
                continue;
            }
            let contact = [
                row_over(&|c| -J[(0, c)]),
                row_over(&|c| -mu * J[(1, c)]),
                row_over(&|c| -mu * J[(2, c)]),
            ];
            let offset = [gap / whole.dt, 0., 0.];
            let repeated = (0..rows.len() / 3).any(|k| {
                (0..3).all(|r| {
                    same(offsets[3 * k + r], offset[r])
                        && rows[3 * k + r]
                            .iter()
                            .zip(contact[r].iter())
                            .all(|(&a, &b)| same(a, b))
                })
            });
            if repeated {
                continue;
            }
            rows.extend(contact);
            offsets.extend(offset);
        }
        let constraint_Js: Vec<DMatrix<Float>> = whole
            .constraint_Js
            .iter()
            .zip(constraint_blocks.iter())
            .filter(|(_, group)| island_of(group) == island)
            .map(|(J, _)| DMatrix::from_fn(J.nrows(), n, |r, i| J[(r, cols[i])]))
            .collect();
        let vel_constraint_Js: Vec<Matrix1xX<Float>> = whole
            .vel_constraint_Js
            .iter()
            .zip(vel_blocks.iter())
            .filter(|(_, group)| island_of(group) == island)
            .map(|(row, _)| row_over(&|c| row[c]))
            .collect();
        let friction_joints: Vec<(usize, Float)> = whole
            .friction_joints
            .iter()
            .filter(|(c, _)| local[*c] != usize::MAX)
            .map(|&(c, friction)| (local[c], friction))
            .collect();

        let problem = VelocitySolve {
            M: &M,
            v_free: &v_free,
            constraint_Js: &constraint_Js,
            vel_constraint_Js: &vel_constraint_Js,
            friction_joints: &friction_joints,
            dt: whole.dt,
            settings: settings.clone(),
            dense: true,
            free: null_space(&constraint_Js, n),
        };
        let cones = vec![SecondOrderConeT(3); rows.len() / 3];
        let v_island = problem.solve(&rows, &offsets, cones, &[], profile).0;
        for (i, &c) in cols.iter().enumerate() {
            v[c] = v_island[i];
        }
    }
    v
}

/// Whether `a` and `b` are one number worked out two ways -- see
/// [`SAME_CONTACT`].
fn same(a: Float, b: Float) -> bool {
    (a - b).abs() <= SAME_CONTACT * a.abs().max(b.abs()).max(1.)
}

/// The velocities the equality rows `constraint_Js` leave free, as orthonormal
/// columns -- the subspace `equality_null_space` finds, found more cheaply.
///
/// That takes the eigenvectors of `A^T A`, a matrix over every velocity, and
/// keeps those whose eigenvalue is negligible. Here it is `A A^T` instead, over
/// the rows: a robot's loop closures are a handful of rows over a few dozen
/// velocities, so it is a fraction of the size. Its eigenvalues are the same
/// non-zero ones, so the same test against the same threshold tells the rows
/// that say something from the ones that repeat another, and `A^T` times its
/// kept eigenvectors spans what the rows hold still. What is left free is
/// everything orthogonal to that, which a QR of it hands over as the rest of
/// its orthogonal factor.
fn null_space(constraint_Js: &[DMatrix<Float>], n: usize) -> Option<DMatrix<Float>> {
    let rows: usize = constraint_Js.iter().map(|J| J.nrows()).sum();
    if rows == 0 {
        return None;
    }
    let mut A = DMatrix::zeros(rows, n);
    let mut r = 0;
    for J in constraint_Js {
        A.rows_mut(r, J.nrows()).copy_from(J);
        r += J.nrows();
    }
    let eigen = (&A * A.transpose()).symmetric_eigen();
    let largest = eigen.eigenvalues.amax();
    let held: Vec<DVector<Float>> = (0..rows)
        .filter(|&i| eigen.eigenvalues[i] > NULL_SPACE_EIGENVALUE * largest)
        .map(|i| A.tr_mul(&eigen.eigenvectors.column(i)) / eigen.eigenvalues[i].sqrt())
        .collect();
    let rank = held.len();
    if rank == 0 {
        return Some(DMatrix::identity(n, n));
    }
    if rank >= n {
        return Some(DMatrix::zeros(n, 0));
    }
    let qr = DMatrix::from_columns(&held).qr();
    let mut q_tr = DMatrix::identity(n, n);
    qr.q_tr_mul(&mut q_tr);
    Some(q_tr.rows(rank, n - rank).transpose())
}

#[cfg(test)]
mod tests {
    use na::DMatrix;

    use super::null_space;
    use crate::hybrid::equality_null_space;

    /// The projector onto a null space, which is the same whatever basis it
    /// was handed over in.
    fn projector(N: &DMatrix<f64>) -> DMatrix<f64> {
        N * N.transpose()
    }

    #[test]
    fn spans_what_the_eigen_route_spans() {
        // Two blocks of rows over 12 velocities, the second repeating a row of
        // the first -- as a weld stating the same thing twice does.
        let a = DMatrix::from_fn(3, 12, |r, c| ((r * 7 + c * 3) % 5) as f64 - 2.);
        let b = DMatrix::from_rows(&[a.row(1).into_owned(), a.row(0).into_owned() * 2.]);
        let rows = vec![a, b];
        let ours = null_space(&rows, 12).unwrap();
        let theirs = equality_null_space(&rows, 12).unwrap();
        assert_eq!(ours.ncols(), theirs.ncols());
        assert!((projector(&ours) - projector(&theirs)).amax() < 1e-10);
        // Orthonormal, and holding every row at zero
        assert!((ours.transpose() * &ours - DMatrix::identity(ours.ncols(), ours.ncols())).amax() < 1e-12);
        for J in rows.iter() {
            assert!((J * &ours).amax() < 1e-12);
        }
    }

    #[test]
    fn nothing_held_leaves_everything_free() {
        let rows = vec![DMatrix::zeros(2, 5)];
        let ours = null_space(&rows, 5).unwrap();
        assert_eq!(ours.ncols(), 5);
        assert!((projector(&ours) - DMatrix::identity(5, 5)).amax() < 1e-12);
    }
}
