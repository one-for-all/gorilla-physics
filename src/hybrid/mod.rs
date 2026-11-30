use std::collections::HashMap;

use clarabel::{
    algebra::{CscMatrix, MatrixMathMut},
    solver::{
        DefaultSettings, DefaultSettingsBuilder, DefaultSolver, IPSolver,
        SupportedConeT::{self, NonnegativeConeT, SecondOrderConeT, ZeroConeT},
    },
};
use itertools::izip;
use na::{vector, DMatrix, DVector, Matrix1xX, Matrix3xX, Vector3};

use crate::{
    collision::halfspace::HalfSpace,
    hybrid::{
        articulated::Articulated,
        cloth::Cloth,
        collision::{
            cuboid_cuboid_collide, cuboid_point_collide, lens, mesh_cuboid_collide,
            mesh_halfspace_collide, mesh_mesh_collide_cached, mesh_point_collide,
            mesh_sphere_collide,
            sphere_cuboid_collide, Aabb, Contact, MeshPairCache, CONTACT_TOLERANCE,
            MESH_CONTACT_SLOP,
        },
        cone_qp::{Block, BlockCone, ConeQp, Tolerances},
        control::{ArticulatedController, NullArticulatedController},
        deformable::deformable_deformable_ccd,
        profile::{Phase, StepProfile},
        rigid::{rigid_cloth_ccd, rigid_deformable_cd},
        static_body::{StaticBody, StaticCuboid},
        visual::{sphere_collide, Visual},
    },
    types::Float,
    spatial::spatial_vector::SpatialVector,
    util::{
        contact_frame_multiplier, spatial_to_linear_velocity, spatial_to_linear_velocity_multiplier,
    },
};

pub use deformable::Deformable;
pub use rigid::Rigid;

pub mod articulated;
pub mod builders;
pub mod cloth;
pub mod collision;
mod cone_islands;
pub mod cone_qp;
pub mod control;
pub mod deformable;
pub mod experimental;
pub mod mesh;
pub mod profile;
pub mod rigid;
pub mod static_body;
pub mod visual;

/// The coefficient of friction between two surfaces, from what each of them
/// slides at on its own.
///
/// Friction belongs to a *pair* of surfaces rather than to one of them, and a
/// visual carries only its own coefficient -- what that material slides at
/// against a plain surface, which is what the halfspace pass reads it as. The
/// geometric mean is the usual way to make a pair out of two such numbers: two
/// bodies of the same material meet at exactly the coefficient they each carry,
/// and a slippery one on a grippy one lands between the two rather than taking
/// whichever body was listed first.
///
/// A visual that names no coefficient falls back to the scene's own, exactly as
/// it does against the halfspace. Zero on either side is honoured rather than
/// averaged away: a frictionless surface is frictionless against anything.
fn pair_friction(mu1: Option<Float>, mu2: Option<Float>, scene: Float) -> Float {
    (mu1.unwrap_or(scene) * mu2.unwrap_or(scene)).sqrt()
}

/// Whether two bodies' boxes -- see `Articulated::world_collision_box` -- rule
/// out any contact between them. A body with no box to go by rules nothing out.
///
/// Grown by twice the contact tolerance, the furthest apart any pair of
/// colliders counts as touching, so that rounding in placing the boxes cannot
/// rule out a contact the colliders themselves would have reported.
fn boxes_apart(box1: &Option<Aabb>, box2: &Option<Aabb>) -> bool {
    match (box1, box2) {
        (Some(box1), Some(box2)) => !box1.inflated(2. * CONTACT_TOLERANCE).overlaps(box2),
        _ => false,
    }
}

/// The narrowest band two meshes are ever searched across for contact: four
/// times the depth a contact between them comes to rest at,
/// `MESH_CONTACT_SLOP`. Wide enough that a contact closed in one step is
/// still found, as touching, in the next -- it has sunk to the slop, give or
/// take what the solve rounds it to and what the push-out has yet to take
/// back -- and no wider, since everything the two can close in a step is
/// covered by the band's other half, the one sized from their speeds.
///
/// It was a tenth of a millimetre, which on two gears at rest was nearly
/// every feature across the backlash between their teeth -- there to be
/// tested sixty times a frame, and never a contact.
const MESH_CONTACT_FLOOR: Float = 4. * MESH_CONTACT_SLOP;

/// How many steps' worth of the two bodies' movement the band covers. The
/// speeds it is sized from are the ones before the contact solve, which can
/// speed a body up; two steps' worth leaves room for that.
const MESH_CONTACT_STEPS: Float = 2.;

/// How a body is moving, as far as sizing a band against another body goes: its
/// twist now and once this step's forces have acted, and a sphere around its
/// colliders (see `Articulated::world_collision_sphere`) if it has one to go by.
struct BodyMotion {
    now: SpatialVector,
    free: SpatialVector,
    sphere: Option<(Vector3<Float>, Float)>,
}

/// The fastest a point of one body can be closing on a point of the other, at
/// either of the two twists each carries. Unbounded if either has no sphere to
/// go by.
///
/// Only the motion *between* the two can close a gap, so whatever they share is
/// no part of it: two gears in a hand are not closing on each other any faster
/// for the arm swinging the hand, or the chassis driving the arm. Taking each
/// body's own speed instead searched every pair on a moving robot as if it were
/// crossing at the robot's whole speed.
///
/// Two points that could touch lie within both spheres, grown by the widest band
/// there is, so the bound is taken over the lens the two overlap in: the relative
/// speed at the lens's centre, and the relative spin times its radius. For two
/// gears the lens sits around the pitch point, where the one rolls on the other
/// and hardly slides. Two spheres too far apart to overlap have nothing to close
/// within any band.
fn closing_speed(body1: &BodyMotion, body2: &BodyMotion) -> Float {
    let (Some((c1, r1)), Some((c2, r2))) = (&body1.sphere, &body2.sphere) else {
        return Float::INFINITY;
    };
    let Some((center, radius)) = lens(c1, r1 + CONTACT_TOLERANCE, c2, r2 + CONTACT_TOLERANCE)
    else {
        return 0.;
    };
    let between = |twist1: &SpatialVector, twist2: &SpatialVector| {
        let relative = SpatialVector::new(
            twist1.angular - twist2.angular,
            twist1.linear - twist2.linear,
        );
        spatial_to_linear_velocity(&relative, &center).norm() + relative.angular.norm() * radius
    };
    between(&body1.now, &body2.now).max(between(&body1.free, &body2.free))
}

/// How far apart two bodies' meshes are searched for contact, from how fast
/// the two can be closing -- see [`closing_speed`].
///
/// A contact carries the gap it was found across, and the solve closes that
/// gap and no more, so the band no longer decides where two meshes come to
/// rest -- they come to rest touching, whatever it is. All it has to do is
/// catch what the two can close in a step, before they are through each
/// other. Searching the whole of `CONTACT_TOLERANCE` regardless was most of
/// the cost of two gears in mesh: their teeth turning at a couple of radians a
/// second close a few hundredths of a millimetre a step, and a millimetre
/// band put six hundred features of the two in contact, with a hundred of
/// them left after reduction as rows of the solve.
///
/// Never wider than `CONTACT_TOLERANCE`, so nothing is caught later than it
/// was before.
fn mesh_contact_band(closing_speed: Float, dt: Float) -> Float {
    (MESH_CONTACT_STEPS * closing_speed * dt + MESH_CONTACT_FLOOR).min(CONTACT_TOLERANCE)
}

/// Every contact between the colliders of two bodies, each with the
/// coefficient of friction the pair slides at.
///
/// The normals run from `rigid2` to `rigid`: a contact pushes `rigid` along its
/// normal and `rigid2` back against it. Shared by the pass between two
/// articulated and the pass between two bodies of one, which differ only in
/// where the two bodies' velocities sit.
///
/// Two meshes look for contact within `mesh_tol` of each other -- see
/// [`mesh_contact_band`] for how wide that is.
///
/// `caches` keeps what each pair of meshes found for the next step, under
/// `bodies` -- the two bodies' places, as articulated and body index each --
/// followed by the two visuals'. Only the visuals that can reach each other
/// are looked at -- see [`Articulated::collider_pairs`].
fn body_body_contacts(
    articulated: &Articulated,
    articulated2: &Articulated,
    scene_mu: Float,
    mesh_tol: Float,
    caches: &mut HashMap<[usize; 6], MeshPairCache>,
    bodies: [usize; 4],
) -> Vec<(Contact, Float)> {
    let [a, i, b, j] = bodies;
    let mut contact_mu_list = vec![];
    let pairs = articulated.collider_pairs(i, articulated2, j);
    if pairs.is_empty() {
        return contact_mu_list;
    }
    let (rigid, rigid2) = (&articulated.bodies[i], &articulated2.bodies[j]);
    let (pose, pose2) = (rigid.pose.to_isometry(), rigid2.pose.to_isometry());
    for (k, l) in pairs {
        let (collider, iso_collider_to_body, _color, mu1, collidable) = &rigid.visual[k];
        let (collider2, iso_collider_to_body2, _color2, mu2, collidable2) = &rigid2.visual[l];
        if !collidable || !collidable2 {
            continue;
        }
        let iso = pose * iso_collider_to_body;
        let collider_pos = iso.translation.vector;
        let iso2 = pose2 * iso_collider_to_body2;
        let collider_pos2 = iso2.translation.vector;

        // Each of these reports normals running from the first collider
        // named to the second; what goes into the solve runs from body 2
        // to body 1
        let found: Vec<Contact> = match (collider, collider2) {
            (Visual::Sphere(sphere), Visual::Sphere(sphere2)) => {
                // swap 2 and 1, so that normal goes from 2 to 1
                sphere_collide(&collider_pos2, sphere2.r, &collider_pos, sphere.r)
                    .map(|(cp, n)| Contact::new(cp, n))
                    .into_iter()
                    .collect()
            }
            // TODO: Cuboid - Sphere as well
            (Visual::Sphere(sphere), Visual::Cuboid(cuboid)) => {
                sphere_cuboid_collide(&collider_pos, sphere, &iso2, cuboid)
                    .into_iter()
                    .map(Contact::flipped)
                    .collect()
            }
            (Visual::Cuboid(cuboid), Visual::Cuboid(cuboid2)) => {
                cuboid_cuboid_collide(&iso, cuboid, &iso2, cuboid2)
                    .into_iter()
                    .map(Contact::flipped)
                    .collect()
            }
            (Visual::RigidMesh(mesh), Visual::RigidMesh(mesh2)) => {
                let cache = caches.entry([a, i, b, j, k, l]).or_default();
                mesh_mesh_collide_cached(mesh, &iso, mesh2, &iso2, mesh_tol, Some(cache))
                    .into_iter()
                    .map(Contact::flipped)
                    .collect()
            }
            // Found once the point is inside, and pushed out through the
            // nearest face, as against a static cuboid; the normal already
            // runs out of the cuboid
            (Visual::Point(_point), Visual::Cuboid(cuboid)) => {
                cuboid_point_collide(&iso2, cuboid, &collider_pos)
            }
            _ => {
                // only handle the pairs above for now
                vec![]
            }
        };

        let pair_mu = pair_friction(*mu1, *mu2, scene_mu);
        contact_mu_list.extend(found.into_iter().map(|c| (c, pair_mu)));
    }
    contact_mu_list
}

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
const NULL_SPACE_EIGENVALUE: Float = 1e-12;

struct VelocitySolve<'a> {
    M: &'a DMatrix<Float>,
    v_free: &'a DVector<Float>,
    constraint_Js: &'a [DMatrix<Float>],
    vel_constraint_Js: &'a [Matrix1xX<Float>],
    friction_joints: &'a [(usize, Float)],
    dt: Float,
    settings: DefaultSettings<Float>,
    /// Whether to solve by [`cone_qp`] first -- see [`VelocitySolve::solve`]
    dense: bool,
    /// What [`equality_null_space`] makes of `constraint_Js`, when `dense` is
    /// going to want it. Held rather than taken in `solve_dense`, which runs
    /// several times a step over the same rows.
    free: Option<DMatrix<Float>>,
}

/// The velocities the equality rows `constraint_Js` leave free, as the columns
/// of a matrix; none at all if there are no rows. A weld may well state the same
/// thing twice, which is a direction missing from the null space rather than a
/// singular system to factor.
fn equality_null_space(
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
    fn solve(
        &self,
        contact_rows: &[Matrix1xX<Float>],
        contact_offsets: &[Float],
        contact_cones: Vec<SupportedConeT<Float>>,
        slips: &[(&Matrix3xX<Float>, Float)],
        profile: &mut StepProfile,
    ) -> (DVector<Float>, Vec<Float>) {
        if self.dense {
            if let Some(solution) =
                self.solve_dense(contact_rows, contact_offsets, &contact_cones, slips, profile)
            {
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

        let solution = qp.solve(&tolerances);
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
}

pub struct Hybrid {
    pub articulated: Vec<Articulated>,
    pub deformables: Vec<Deformable>,
    pub cloths: Vec<Cloth>,

    pub halfspaces: Vec<HalfSpace>,
    pub static_bodies: Vec<StaticBody>,
    pub static_cuboids: Vec<StaticCuboid>,

    pub controllers: Vec<Box<dyn ArticulatedController>>,

    gravity_enabled: bool,
    friction_mu: Float,
    contact_model: ContactModel,
    /// Whether `ContactModel::Cone` is solved densely, island by island --
    /// see `set_dense_cone_solve`.
    dense_cone_solve: bool,

    /// What each pair of meshes found near each other on the last step, for
    /// the next to start from -- see `mesh_mesh_collide_cached`. Keyed by the
    /// two bodies, as articulated and body index each, and the two visuals on
    /// them; an entry left over from a robot that has since gone holds the
    /// features it was found for, and is walked afresh rather than believed.
    mesh_pair_caches: HashMap<[usize; 6], MeshPairCache>,

    solver: DefaultSolver,

    /// What each phase of `step` is costing. Always accumulating; read and
    /// reset through `InterfaceHybrid::profile_take`.
    pub profile: StepProfile,

    pub time: Float, // total time since reset
}

impl Hybrid {
    pub fn empty() -> Self {
        let P = CscMatrix::identity(0);
        let q = vec![];
        let A = CscMatrix::identity(0);
        let b = vec![];
        let cones = vec![];
        let settings = DefaultSettingsBuilder::default()
            .verbose(false)
            .tol_gap_rel(1e-7)
            .build()
            .unwrap();
        let solver = DefaultSolver::new(&P, &q, &A, &b, &cones, settings).unwrap();

        Hybrid {
            articulated: vec![],
            deformables: vec![],
            cloths: vec![],
            halfspaces: vec![],
            static_bodies: vec![],
            static_cuboids: vec![],
            controllers: vec![],
            gravity_enabled: true,
            friction_mu: 1.0,
            contact_model: ContactModel::Cone,
            dense_cone_solve: false,
            mesh_pair_caches: HashMap::new(),
            solver,
            profile: StepProfile::new(),
            time: 0.,
        }
    }

    pub fn set_friction_mu(&mut self, mu: Float) {
        self.friction_mu = mu;
    }

    /// Choose how contacts resist sliding. See `ContactModel`.
    pub fn set_contact_model(&mut self, model: ContactModel) {
        self.contact_model = model;
    }

    /// Solve [`ContactModel::Cone`]'s contacts by the dense interior point
    /// method of [`cone_qp`] -- as `TwoPass` already is -- one island of
    /// bodies at a time, instead of by Clarabel over the whole scene at once.
    ///
    /// It is the same problem by the same method, and on a robot of a few
    /// dozen velocities it costs a quarter of what Clarabel does: Clarabel
    /// builds, orders and factors a sparse system the size of every variable
    /// and every row on every call, and refines each solve of it, where
    /// `cone_qp` factors a dense system over the velocities alone. Splitting
    /// the scene into islands -- bodies no row ties together, such as a robot
    /// and a can it is not touching -- and dropping contacts stated twice
    /// shrink it further. Each island is solved to a tighter stop than
    /// Clarabel's default, since that is where Clarabel's whole-scene solve
    /// lands in practice -- see `cone_islands::ISLAND_TOLERANCE`.
    ///
    /// The answer agrees with Clarabel's to within that, not to the last bit,
    /// and a walking robot's path drifts by millimetres over seconds. So it is
    /// opt-in: a scene tuned on Clarabel keeps it until it is checked on this.
    pub fn set_dense_cone_solve(&mut self, dense: bool) {
        self.dense_cone_solve = dense;
    }

    /// Tighten the contact solver's convergence tolerance.
    ///
    /// The default is fine at a coarse timestep, but the smaller the substep the
    /// less the per-step gravity impulse stands out against the solver's own
    /// tolerance, and what is left over is a residual velocity that a resting
    /// body integrates into a slow creep across the ground. A body whose centre
    /// of mass sits far from its link origin feels it first, since the resulting
    /// off-diagonal mass terms make the solve harder to begin with.
    ///
    /// At dt = 1/3600 s, taking this from the default 1e-7 to 1e-10 cut the creep
    /// of a 16 g part from 6 cm/hour to 0.06 mm/hour, and cost roughly 2x in the
    /// contact solve -- hence opt-in rather than the default.
    pub fn set_solver_tolerance(&mut self, tolerance: Float) {
        let settings = DefaultSettingsBuilder::default()
            .verbose(false)
            .tol_gap_rel(tolerance)
            .tol_gap_abs(tolerance)
            .tol_feas(tolerance)
            .build()
            .unwrap();

        // `step` rebuilds the solver from these settings on every call
        let P = CscMatrix::identity(0);
        let q = vec![];
        let A = CscMatrix::identity(0);
        let b = vec![];
        let cones = vec![];
        self.solver = DefaultSolver::new(&P, &q, &A, &b, &cones, settings).unwrap();
    }

    pub fn disable_gravity(&mut self) {
        self.gravity_enabled = false;
    }

    pub fn add_articulated(&mut self, articulated: Articulated) {
        self.articulated.push(articulated);
        self.controllers
            .push(Box::new(NullArticulatedController {}));
    }

    pub fn pop_articulated(&mut self) {
        self.articulated.pop();
        self.controllers.pop();
    }

    pub fn add_deformable(&mut self, deformable: Deformable) {
        self.deformables.push(deformable);
    }

    pub fn add_cloth(&mut self, cloth: Cloth) {
        self.cloths.push(cloth);
    }

    pub fn add_halfspace(&mut self, halfspace: HalfSpace) {
        self.halfspaces.push(halfspace);
    }

    pub fn add_static_body(&mut self, static_body: StaticBody) {
        self.static_bodies.push(static_body);
    }

    pub fn add_static_cuboid(&mut self, static_cuboid: StaticCuboid) {
        self.static_cuboids.push(static_cuboid);
    }

    pub fn reset(&mut self) {
        self.time = 0.;
        for articulated in self.articulated.iter_mut() {
            articulated.reset();
        }
    }

    pub fn step(&mut self, dt: Float, input: &Vec<Float>) {
        self.time += dt;
        // Each `mark` below closes one phase and opens the next, so the phases
        // cover the whole of this function. See `hybrid::profile`.
        self.profile.begin();

        // update jacobians and mass_matrix before-hand as cached result
        for articulated in self.articulated.iter_mut() {
            articulated.update_jacobians();
            articulated.update_mass_matrix();
        }
        self.profile.mark(Phase::Kinematics);

        // Let each controller simulate the step it is about to be asked for a
        // torque over, from the state the step starts in.
        for (controller, articulated) in izip!(self.controllers.iter_mut(), self.articulated.iter())
        {
            controller.advance(dt, articulated);
        }
        self.profile.mark(Phase::Board);

        // Compute controller torques
        let taus: Vec<DVector<Float>> = izip!(self.controllers.iter_mut(), self.articulated.iter())
            .map(|(c, a)| c.control(a, input))
            .collect();
        self.profile.mark(Phase::Control);

        // Step the controllers for time effect
        for (controller, articulated) in izip!(self.controllers.iter_mut(), self.articulated.iter())
        {
            controller.step(dt, articulated);
        }
        self.profile.mark(Phase::Board);

        // Solve for the free velocity of the system under no constraints
        let v_articulated: Vec<DVector<Float>> =
            izip!(self.articulated.iter_mut(), taus.into_iter())
                .map(|(a, t)| a.free_velocity(dt, t, self.gravity_enabled))
                .collect();
        let v_deformables: Vec<DVector<Float>> = self
            .deformables
            .iter()
            .map(|b| b.free_velocity(dt, self.gravity_enabled))
            .collect();
        let v_cloths: Vec<DVector<Float>> =
            self.cloths.iter().map(|c| c.free_velocity(dt)).collect();
        let total_len = v_articulated.iter().map(|v| v.len()).sum::<usize>()
            + v_deformables.iter().map(|v| v.len()).sum::<usize>()
            + v_cloths.iter().map(|v| v.len()).sum::<usize>();
        let v_free: DVector<Float> = DVector::from_iterator(
            total_len,
            v_articulated
                .iter()
                .chain(v_deformables.iter())
                .chain(v_cloths.iter())
                .flat_map(|v| v.data.as_vec().clone()),
        );

        let offset_articulated = 0; // starting offset for articulated velocity within stacked total velocity vector
        let dof_articulated: usize = self.articulated.iter().map(|a| a.dof()).sum();
        let offset_deformable = offset_articulated + dof_articulated;

        let deformable_dof: usize = self.deformables.iter().map(|d| d.dof()).sum();
        let offset_cloth = offset_deformable + deformable_dof;

        let cloth_dof: usize = self.cloths.iter().map(|c| c.q.len()).sum();
        let total_dof = offset_cloth + cloth_dof;
        self.profile.mark(Phase::FreeVelocity);

        // contact handling
        // reference: Contact Models in Robotics, 2024
        //            equation (21) - Optimization on the primal
        //
        // Each contact is collected as the jacobian to its velocity in its own
        // frame -- normal, then the two tangentials -- with its coefficient of
        // friction beside it. What the coefficient does is the solve's to
        // decide, and depends on `self.contact_model`.
        // Each also carries the gap it may close this step -- see `Contact::gap`.
        let mut contact_Js: Vec<(Matrix3xX<Float>, Float, Float)> = vec![];
        let mu = self.friction_mu; // friction coefficient

        // halfspace - deformable collision detection
        for halfspace in self.halfspaces.iter() {
            let n = &halfspace.normal;
            let mut i_deformable_offset = 0;
            for (_i_deform, deformable) in self.deformables.iter().enumerate() {
                for (i_node, node) in deformable.get_positions().iter().enumerate() {
                    if halfspace.has_inside(node) {
                        let C = contact_frame_multiplier(n);

                        // set jacobian for deformable part
                        let icol = offset_deformable + i_deformable_offset + i_node * 3;
                        let mut J = Matrix3xX::zeros(total_dof);
                        J.fixed_view_mut::<3, 3>(0, icol).copy_from(&C);

                        contact_Js.push((J, mu, 0.));
                    }
                }
                i_deformable_offset += deformable.dof();
            }
        }

        // halfspace - articulated collision detection
        for halfspace in self.halfspaces.iter() {
            let n = &halfspace.normal;
            let mut icol_arti = offset_articulated;
            for (_i_articulated, articulated) in self.articulated.iter().enumerate() {
                let dof = articulated.dof();
                for (i_joint, (rigid, _joint)) in
                    izip!(articulated.bodies.iter(), articulated.joints.iter()).enumerate()
                {
                    // Most of a robot is nowhere near the ground, and one box
                    // around a body's colliders says so for all of them.
                    if articulated.clears_halfspace(i_joint, halfspace) {
                        continue;
                    }
                    let mut contact_mu_list = vec![];
                    for (collider, iso_collider_to_body, _color, mu, collidable) in
                        rigid.visual.iter()
                    {
                        if !collidable {
                            continue;
                        }
                        let iso = rigid.pose.to_isometry() * iso_collider_to_body;
                        let collider_pos = iso.translation.vector;

                        let contacts = match collider {
                            Visual::Point(_point) => halfspace
                                .has_inside(&collider_pos)
                                .then(|| Contact::new(collider_pos, *n))
                                .into_iter()
                                .collect(),
                            Visual::Sphere(sphere) => halfspace
                                .intersect_sphere(&collider_pos, sphere.r)
                                .map(|cp| Contact::new(cp, *n))
                                .into_iter()
                                .collect(),
                            Visual::Cuboid(cuboid) => cuboid
                                .points(&iso)
                                .into_iter()
                                .filter(|point| halfspace.has_inside(point))
                                .map(|point| Contact::new(point, *n))
                                .collect(),
                            Visual::RigidMesh(mesh) => {
                                mesh_halfspace_collide(mesh, &iso, halfspace)
                            }
                        };

                        contact_mu_list.extend(contacts.into_iter().map(|c| (c, *mu)));
                    }

                    // Assemble all the contact constraint joint jacobians for this body
                    for (contact, custom_mu) in contact_mu_list.iter() {
                        let mu = custom_mu.unwrap_or(mu);
                        let C = contact_frame_multiplier(&contact.normal);
                        let mut J = Matrix3xX::zeros(total_dof);
                        let H = articulated.total_jacobian_to_body(i_joint);
                        let X = spatial_to_linear_velocity_multiplier(&contact.point);
                        J.view_mut((0, icol_arti), (3, dof)).copy_from(&(C * X * H));

                        contact_Js.push((J, mu, contact.gap));
                    }
                }
                icol_arti += dof;
            }
        }

        // Each body's box, once, for the two passes below to rule pairs out by
        let body_boxes: Vec<Vec<Option<Aabb>>> = self
            .articulated
            .iter()
            .map(|a| (0..a.bodies.len()).map(|b| a.world_collision_box(b)).collect())
            .collect();
        // And how it is moving, now or once this step's forces have acted, for
        // how wide a band to search its meshes across against another's
        let body_motions: Vec<Vec<BodyMotion>> =
            izip!(self.articulated.iter(), v_articulated.iter())
                .map(|(a, v)| {
                    izip!(a.body_twists(), a.body_twists_at(v))
                        .enumerate()
                        .map(|(body, (now, free))| BodyMotion {
                            now,
                            free,
                            sphere: a.world_collision_sphere(body),
                        })
                        .collect()
                })
                .collect();

        // articulated - articulated collision detection
        let mut icol_arti = offset_articulated;
        for (i_articulated, articulated) in self.articulated.iter().enumerate() {
            let dof = articulated.dof();
            for i_joint in 0..articulated.bodies.len() {
                let mut icol_arti2 = icol_arti + dof;
                for (i_articulated2, articulated2) in
                    self.articulated.iter().enumerate().skip(i_articulated + 1)
                {
                    let dof2 = articulated2.dof();
                    for i_joint2 in 0..articulated2.bodies.len() {
                        if boxes_apart(
                            &body_boxes[i_articulated][i_joint],
                            &body_boxes[i_articulated2][i_joint2],
                        ) {
                            continue;
                        }
                        let band = mesh_contact_band(
                            closing_speed(
                                &body_motions[i_articulated][i_joint],
                                &body_motions[i_articulated2][i_joint2],
                            ),
                            dt,
                        );
                        let contact_mu_list = body_body_contacts(
                            articulated,
                            articulated2,
                            mu,
                            band,
                            &mut self.mesh_pair_caches,
                            [i_articulated, i_joint, i_articulated2, i_joint2],
                        );
                        if contact_mu_list.is_empty() {
                            continue;
                        }
                        let H = articulated.total_jacobian_to_body(i_joint);
                        let H2 = articulated2.total_jacobian_to_body(i_joint2);
                        for (contact, pair_mu) in contact_mu_list.iter() {
                            let C = contact_frame_multiplier(&contact.normal);

                            let mut J = Matrix3xX::zeros(total_dof);
                            let X = spatial_to_linear_velocity_multiplier(&contact.point);

                            J.view_mut((0, icol_arti), (3, dof)).copy_from(&(C * X * &H));
                            J.view_mut((0, icol_arti2), (3, dof2))
                                .copy_from(&(-C * X * &H2));
                            contact_Js.push((J, *pair_mu, contact.gap));
                        }
                    }
                    icol_arti2 += dof2;
                }
            }
            icol_arti += dof;
        }

        // articulated self-collision detection
        //
        // The same contacts as between two articulated, between two bodies of
        // one -- see `Articulated::self_collision_pairs` for which two. Both
        // bodies' velocities come out of the one articulated's, so the two
        // jacobians land in the same columns, and the contact is held by
        // their difference: what body i does along the normal relative to
        // what body j does.
        let mut icol_arti = offset_articulated;
        for (i_articulated, articulated) in self.articulated.iter().enumerate() {
            let dof = articulated.dof();
            let boxes = &body_boxes[i_articulated];
            for (i, j) in articulated.self_collision_pairs() {
                if boxes_apart(&boxes[i], &boxes[j]) {
                    continue;
                }
                let motions = &body_motions[i_articulated];
                let band = mesh_contact_band(closing_speed(&motions[i], &motions[j]), dt);
                let contact_mu_list = body_body_contacts(
                    articulated,
                    articulated,
                    mu,
                    band,
                    &mut self.mesh_pair_caches,
                    [i_articulated, i, i_articulated, j],
                );
                if contact_mu_list.is_empty() {
                    continue;
                }
                let H_relative =
                    articulated.total_jacobian_to_body(i) - articulated.total_jacobian_to_body(j);
                for (contact, pair_mu) in contact_mu_list.iter() {
                    let C = contact_frame_multiplier(&contact.normal);
                    let X = spatial_to_linear_velocity_multiplier(&contact.point);

                    let mut J = Matrix3xX::zeros(total_dof);
                    J.view_mut((0, icol_arti), (3, dof))
                        .copy_from(&(C * X * &H_relative));
                    contact_Js.push((J, *pair_mu, contact.gap));
                }
            }
            icol_arti += dof;
        }

        // static - articulated collision detection
        for static_body in self.static_bodies.iter() {
            let mut icol_arti = offset_articulated;
            for articulated in self.articulated.iter() {
                let dof = articulated.dof();
                for (i_joint, rigid) in articulated.bodies.iter().enumerate() {
                    let mut contacts = vec![];
                    for (collider, iso_collider_to_body, _color, _mu, collidable) in
                        rigid.visual.iter()
                    {
                        if !collidable {
                            continue;
                        }
                        let iso = rigid.pose.to_isometry() * iso_collider_to_body;
                        let collider_pos = iso.translation.vector;

                        // The normals all run from the static mesh to the body
                        let found = match collider {
                            Visual::Sphere(sphere) => {
                                mesh_sphere_collide(&static_body.mesh, &collider_pos, sphere.r)
                            }
                            Visual::Point(_point) => {
                                mesh_point_collide(&static_body.mesh, &collider_pos)
                            }
                            Visual::Cuboid(cuboid) => {
                                mesh_cuboid_collide(&static_body.mesh, &iso, cuboid)
                            }
                            _ => {
                                // panic!("not implemented yet");
                                vec![]
                            }
                        };

                        contacts.extend(found);
                    }

                    // Add contact constraint jacobians
                    for contact in contacts.iter() {
                        let C = contact_frame_multiplier(&contact.normal);
                        let mut J = Matrix3xX::zeros(total_dof);
                        let H = articulated.total_jacobian_to_body(i_joint);
                        let X = spatial_to_linear_velocity_multiplier(&contact.point);
                        J.view_mut((0, icol_arti), (3, dof)).copy_from(&(C * X * H));

                        contact_Js.push((J, mu, contact.gap));
                    }
                }
                icol_arti += dof;
            }
        }

        for static_cuboid in self.static_cuboids.iter() {
            let mut icol_arti = offset_articulated;
            for articulated in self.articulated.iter() {
                let dof = articulated.dof();
                for (i_joint, rigid) in articulated.bodies.iter().enumerate() {
                    let mut contacts = vec![];
                    for (collider, iso_collider_to_body, _color, _mu, collidable) in
                        rigid.visual.iter()
                    {
                        if !collidable {
                            continue;
                        }
                        let iso = rigid.pose.to_isometry() * iso_collider_to_body;
                        let collider_pos = iso.translation.vector;

                        // The normals all run from the static cuboid to the body
                        let found = match collider {
                            Visual::Sphere(sphere) => sphere_cuboid_collide(
                                &collider_pos,
                                sphere,
                                &static_cuboid.iso,
                                &static_cuboid.geom,
                            )
                            .into_iter()
                            .map(Contact::flipped)
                            .collect(),
                            Visual::Point(_point) => cuboid_point_collide(
                                &static_cuboid.iso,
                                &static_cuboid.geom,
                                &collider_pos,
                            ),
                            _ => {
                                // panic!("not implemented yet");
                                vec![]
                            }
                        };

                        contacts.extend(found);
                    }
                    // console_log(&format!("number of contacts: {}", contacts.len()));
                    // Add contact constraint jacobians
                    for contact in contacts.iter() {
                        let C = contact_frame_multiplier(&contact.normal);
                        let mut J = Matrix3xX::zeros(total_dof);
                        let H = articulated.total_jacobian_to_body(i_joint);
                        let X = spatial_to_linear_velocity_multiplier(&contact.point);
                        J.view_mut((0, icol_arti), (3, dof)).copy_from(&(C * X * H));

                        contact_Js.push((J, mu, contact.gap));
                    }
                }
                icol_arti += dof;
            }
        }

        // articulated-deformable collision detection
        let mut icol_arti = offset_articulated;
        for (i_articulated, articulated) in self.articulated.iter().enumerate() {
            let v_art = &v_articulated[i_articulated];

            let body_twists = articulated.body_twists_at(v_art);

            let dof = articulated.dof();
            for (i_joint, (body, _joint)) in
                izip!(articulated.bodies.iter(), articulated.joints.iter()).enumerate()
            {
                let mut i_deformable_offset = 0;
                for (i_deform, deformable) in self.deformables.iter().enumerate() {
                    let v_deform = &v_deformables[i_deform];
                    let contacts =
                        rigid_deformable_cd(body, deformable, &body_twists[i_joint], v_deform, dt);
                    for (cp, n, node_weights) in contacts.iter() {
                        let C = contact_frame_multiplier(&n);

                        let mut J = Matrix3xX::zeros(total_dof);
                        // set jacobian for deformable part
                        for (i_node, weight) in node_weights.iter() {
                            let icol = offset_deformable + i_deformable_offset + i_node * 3;
                            J.fixed_view_mut::<3, 3>(0, icol).copy_from(&(-weight * C));
                        }

                        // jacobian for articulated body
                        let H = articulated.total_jacobian_to_body(i_joint);

                        let X = spatial_to_linear_velocity_multiplier(&cp);

                        J.view_mut((0, icol_arti), (3, dof)).copy_from(&(C * X * H));
                        contact_Js.push((J, mu, 0.));
                    }
                    i_deformable_offset += deformable.dof();
                }
            }
            icol_arti += dof;
        }

        // articulated-cloth collision detection
        let mut icol_arti = offset_articulated;
        for (i_art, articulated) in self.articulated.iter().enumerate() {
            let v_art = &v_articulated[i_art];

            let body_twists = articulated.body_twists_at(v_art);

            let dof = articulated.dof();
            for (i_joint, (body, _joint)) in
                izip!(articulated.bodies.iter(), articulated.joints.iter()).enumerate()
            {
                let mut i_cloth_offset = 0;
                for (i_cloth, cloth) in self.cloths.iter().enumerate() {
                    let v_cloth = &v_cloths[i_cloth];
                    let contacts = rigid_cloth_ccd(body, cloth, &body_twists[i_joint], v_cloth, dt);
                    for (cp, n, node_weights) in contacts.iter() {
                        let mut J = Matrix3xX::zeros(total_dof);

                        let C = contact_frame_multiplier(n);

                        // set jacobian for cloth part
                        for (i_node, weight) in node_weights.iter() {
                            let icol = offset_cloth + i_cloth_offset + i_node * 3;
                            J.fixed_view_mut::<3, 3>(0, icol).copy_from(&(-weight * C));
                        }

                        // jacobian for articulated body
                        let H = articulated.total_jacobian_to_body(i_joint);

                        let X = spatial_to_linear_velocity_multiplier(&cp);

                        J.view_mut((0, icol_arti), (3, dof)).copy_from(&(C * X * H));
                        contact_Js.push((J, mu, 0.));
                    }
                    i_cloth_offset += cloth.dof();
                }
            }

            icol_arti += dof;
        }

        // deformable-deformable collision detection
        let mut d1_offset = 0;
        for (i1, d1) in self.deformables.iter().enumerate() {
            let v1 = &v_deformables[i1];
            let mut d2_offset = d1_offset + d1.dof();
            for (i2, d2) in self.deformables.iter().enumerate().skip(i1 + 1) {
                let v2 = &v_deformables[i2];
                let contacts = deformable_deformable_ccd(d1, d2, v1, v2, dt);
                for (_cp, n, n1_ws, n2_ws) in contacts.iter() {
                    let mut J = Matrix3xX::zeros(total_dof);

                    let C = contact_frame_multiplier(n);

                    // set jacobian for deformable1
                    for (i_node, weight) in n1_ws.iter() {
                        let icol = offset_deformable + d1_offset + i_node * 3;
                        J.fixed_view_mut::<3, 3>(0, icol).copy_from(&(-weight * C));
                    }

                    // set jacobian for deformable2
                    for (i_node, weight) in n2_ws.iter() {
                        let icol = offset_deformable + d2_offset + i_node * 3;
                        J.fixed_view_mut::<3, 3>(0, icol).copy_from(&(*weight * C));
                    }

                    contact_Js.push((J, mu, 0.));
                }
                d2_offset += d2.dof();
            }
            d1_offset += d1.dof();
        }
        self.profile.mark(Phase::Collision);

        // Constraint handling
        let mut constraint_Js: Vec<DMatrix<Float>> = vec![]; // Jacobian from total v to constraint velocities (that need to be constrained to zero) in each constraint frame
        let mut icol_arti = offset_articulated;
        for articulated in self.articulated.iter() {
            let dof = articulated.dof();
            for constraint in articulated.constraints.iter() {
                let (rows, _) = articulated.closure_rows(constraint);
                if rows.nrows() == 0 {
                    continue;
                }
                let mut J = DMatrix::zeros(rows.nrows(), total_dof);
                J.view_mut((0, icol_arti), (rows.nrows(), dof))
                    .copy_from(&rows);
                constraint_Js.push(J);
            }

            // Bodies welded to the world. Holding the body's own spatial
            // velocity at zero is the whole of the weld: it cannot move, so it
            // stays in the pose it was fixed in, and there is no position error
            // to stabilise and nothing to drift.
            for &body in articulated.fixed_to_world.iter() {
                let H = articulated.total_jacobian_to_body(body);
                // A row of H that is identically zero says 0 = 0 -- a direction
                // the body could not move in anyway, its path to the world being
                // fixed joints. Keeping it would only leave A rank deficient for
                // no statement. What is left may still be redundant -- six rows
                // on a two-joint path, or a second body of the same robot welded
                // as well -- and that is fine: the rows agree, and the solve
                // answers with the zero they all ask for.
                let moving: Vec<usize> = (0..6)
                    .filter(|&row| H.row(row).iter().any(|&entry| entry != 0.))
                    .collect();
                if moving.is_empty() {
                    continue;
                }
                let mut J = DMatrix::zeros(moving.len(), total_dof);
                for (i, &row) in moving.iter().enumerate() {
                    J.view_mut((i, icol_arti), (1, dof)).copy_from(&H.row(row));
                }
                constraint_Js.push(J);
            }
            icol_arti += dof;
        }

        // Handle joint value range constraints,
        // which gets transformed into conditional relative velocity constraint
        let mut vel_constraint_Js: Vec<Matrix1xX<Float>> = vec![];
        let mut icol_arti = offset_articulated;
        for articulated in self.articulated.iter() {
            let dof = articulated.dof();
            let dof_offsets = articulated.offsets();

            // First, handle relative range constraints
            for range_constaint in articulated.relative_range_constraints.iter() {
                let i_body1 = articulated
                    .bodies
                    .iter()
                    .position(|b| b.inertia.frame == range_constaint.body1_frame)
                    .unwrap();
                let i_body2 = articulated
                    .bodies
                    .iter()
                    .position(|b| b.inertia.frame == range_constaint.body2_frame)
                    .unwrap();
                let q1 = {
                    let q = articulated.joint_q(i_body1);
                    assert_eq!(q.len(), 1);
                    q[0]
                };
                let q2 = {
                    let q = articulated.joint_q(i_body2);
                    assert_eq!(q.len(), 1);
                    q[0]
                };
                let i_dof_body1: usize = dof_offsets[i_body1];
                let i_dof_body2: usize = dof_offsets[i_body2];
                if q1 <= q2 + range_constaint.min {
                    let mut v_c = Matrix1xX::zeros(total_dof);
                    v_c[icol_arti + i_dof_body1] = 1.;
                    v_c[icol_arti + i_dof_body2] = -1.;
                    vel_constraint_Js.push(-v_c);
                }
                if q1 >= q2 + range_constaint.max {
                    let mut v_c = Matrix1xX::zeros(total_dof);
                    v_c[icol_arti + i_dof_body1] = -1.;
                    v_c[icol_arti + i_dof_body2] = 1.;
                    vel_constraint_Js.push(-v_c);
                }
            }

            // Second, handle self range constraints
            for range_constaint in articulated.range_constraints.iter() {
                let i_body = articulated
                    .bodies
                    .iter()
                    .position(|b| b.inertia.frame == range_constaint.body_frame)
                    .unwrap();
                let q = {
                    let q = articulated.joint_q(i_body);
                    assert_eq!(q.len(), 1);
                    q[0]
                };
                let i_dof_body: usize = dof_offsets[i_body];
                if q <= range_constaint.min {
                    let mut v_c = Matrix1xX::zeros(total_dof);
                    v_c[icol_arti + i_dof_body] = 1.;
                    vel_constraint_Js.push(-v_c);
                }
                if q >= range_constaint.max {
                    let mut v_c = Matrix1xX::zeros(total_dof);
                    v_c[icol_arti + i_dof_body] = -1.;
                    vel_constraint_Js.push(-v_c);
                }
            }

            icol_arti += dof;
        }

        // Collect the joints that resist motion with dry friction, as the column
        // of the joint's velocity within the stacked velocity, and its friction torque.
        let mut friction_joints: Vec<(usize, Float)> = vec![];
        let mut icol_arti = offset_articulated;
        for articulated in self.articulated.iter() {
            let offsets = articulated.offsets();
            for (i_joint, joint) in articulated.joints.iter().enumerate() {
                let friction = joint.dry_friction();
                if friction > 0. {
                    // only single-dof joints carry friction, so one column each
                    friction_joints.push((icol_arti + offsets[i_joint], friction));
                }
            }
            icol_arti += articulated.dof();
        }
        self.profile.mark(Phase::Constraints);

        // Mass matrix needs to be computed per step because it depends on the current joint q
        let mut M: DMatrix<Float> = DMatrix::zeros(total_dof, total_dof);

        // Assemble M for articulated bodies
        let mut i = offset_articulated;
        for articulated in self.articulated.iter() {
            let dof = articulated.dof();
            M.view_mut((i, i), (dof, dof))
                .copy_from(&articulated.mass_matrix);
            i += dof;
        }

        // Assemble M for deformables
        let mut i = offset_deformable;
        for deformable in self.deformables.iter() {
            let dof = deformable.dof();
            M.view_mut((i, i), (dof, dof))
                .copy_from(&deformable.mass_matrix());
            i += dof;
        }

        // Assemble M for cloths
        let mut i = offset_cloth;
        for cloth in self.cloths.iter() {
            let dof = cloth.dof();
            M.view_mut((i, i), (dof, dof))
                .copy_from(&cloth.mass_matrix());
            i += dof;
        }

        // The Cone model island by island, when asked for -- see
        // `set_dense_cone_solve`
        let by_island = (self.contact_model == ContactModel::Cone && self.dense_cone_solve)
            .then(|| {
                let mut blocks: Vec<cone_islands::Block> = vec![];
                let mut start = offset_articulated;
                for len in self.articulated.iter().map(|a| a.dof()) {
                    blocks.push(cone_islands::Block { start, len });
                    start += len;
                }
                let mut start = offset_deformable;
                for len in self.deformables.iter().map(|d| d.dof()) {
                    blocks.push(cone_islands::Block { start, len });
                    start += len;
                }
                let mut start = offset_cloth;
                for len in self.cloths.iter().map(|c| c.dof()) {
                    blocks.push(cone_islands::Block { start, len });
                    start += len;
                }
                blocks.retain(|block| block.len > 0);
                let whole = cone_islands::WholeProblem {
                    M: &M,
                    v_free: &v_free,
                    contact_Js: &contact_Js,
                    constraint_Js: &constraint_Js,
                    vel_constraint_Js: &vel_constraint_Js,
                    friction_joints: &friction_joints,
                    dt,
                    settings: self.solver.settings(),
                };
                cone_islands::solve(&whole, &blocks, &mut self.profile)
            });

        // Solve convex optimization to resolve contact
        let dense = self.contact_model == ContactModel::TwoPass;
        let problem = VelocitySolve {
            M: &M,
            v_free: &v_free,
            constraint_Js: &constraint_Js,
            vel_constraint_Js: &vel_constraint_Js,
            friction_joints: &friction_joints,
            dt,
            settings: self.solver.settings().clone(),
            // What the dense solve has been held to Clarabel on is the two
            // passes, which pose only non-negative rows and slipping
            // contacts' cones. The single friction cone is left to Clarabel,
            // as every scene posing it was tuned on: its contacts sit on the
            // edge of their cones whenever they slide, which is where two
            // interior point methods stopped at the same loose tolerance
            // part furthest -- a sphere struck square on by a cube's corner
            // drifted off its spin in one and not the other.
            dense,
            free: if dense {
                equality_null_space(&constraint_Js, total_dof)
            } else {
                None
            },
        };
        let v_sol = match self.contact_model {
            ContactModel::Cone if by_island.is_some() => by_island.unwrap(),
            ContactModel::Cone => {
                // Note: multiply by -1 to fit the second order cone formulation
                let rows: Vec<Matrix1xX<Float>> = contact_Js
                    .iter()
                    .flat_map(|(J, mu, _)| [-J.row(0), -*mu * J.row(1), -*mu * J.row(2)])
                    .collect();
                let offsets: Vec<Float> = contact_Js
                    .iter()
                    .flat_map(|(_, _, gap)| [gap / dt, 0., 0.])
                    .collect();
                let cones = vec![SecondOrderConeT(3); contact_Js.len()];
                problem.solve(&rows, &offsets, cones, &[], &mut self.profile).0
            }
            ContactModel::TwoPass => {
                let rows: Vec<Matrix1xX<Float>> =
                    contact_Js.iter().map(|(J, _, _)| -J.row(0)).collect();
                let offsets: Vec<Float> = contact_Js.iter().map(|(_, _, gap)| gap / dt).collect();
                // The contacts worth solving with: see `solve_screened`
                let mut held: Vec<bool> = izip!(rows.iter(), offsets.iter())
                    .map(|(row, offset)| *offset <= 0. || (row * &v_free)[0] > SCREEN * offset)
                    .collect();

                // Pass 1: no penetration and nothing else, for the normal
                // impulse each contact carries when friction has no say
                let (v, lambda_n) =
                    problem.solve_screened(&rows, &offsets, &mut held, &[], &mut self.profile);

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
                let negligible = problem.settings.tol_feas;
                let slips: Vec<(&Matrix3xX<Float>, Float)> = izip!(contact_Js.iter(), lambda_n)
                    .filter(|(_, lambda_n)| *lambda_n > negligible)
                    .map(|((J, mu, _), lambda_n)| (J, mu * lambda_n))
                    .filter(|(_, cap)| *cap > 0.)
                    .collect();
                if slips.is_empty() {
                    v
                } else {
                    problem
                        .solve_screened(&rows, &offsets, &mut held, &slips, &mut self.profile)
                        .0
                }
            }
        };

        // Update articulated velocities and poses
        let mut i = offset_articulated;
        for articulated in self.articulated.iter_mut() {
            let dof = articulated.dof();
            let v = v_sol.rows(i, dof).into_owned();
            articulated.integrate(v, dt);
            articulated.correct_closure_drift();
            i += dof;
        }

        // Update deformable qdot and q
        let mut i = offset_deformable;
        for deformable in self.deformables.iter_mut() {
            let dof = deformable.dof();
            let v = v_sol.rows(i, dof).into_owned();
            deformable.q += &v * dt;
            deformable.qdot = v;
            i += dof;
        }

        // Update cloth qdot and q
        let mut i = offset_cloth;
        for cloth in self.cloths.iter_mut() {
            let dof = cloth.dof();
            let v = v_sol.rows(i, dof).into_owned();
            cloth.q += &v * dt;
            cloth.qdot = v;
            i += dof;
        }
        self.profile.mark(Phase::Integrate);
        self.profile.finish();
    }

    pub fn set_deformable_velocities(&mut self, vel: Vec<Vec<Vector3<Float>>>) {
        for (v, deformable) in izip!(vel.iter(), self.deformables.iter_mut()) {
            deformable.set_velocity(v.clone());
        }
    }

    pub fn set_controller(&mut self, i: usize, controller: impl ArticulatedController + 'static) {
        assert!(i < self.controllers.len());
        self.controllers[i] = Box::new(controller);
    }

    /// Computes total linear momentum
    /// TODO: include other entities besides articulated and deformables
    pub fn linear_momentum(&self) -> Vector3<Float> {
        self.articulated
            .iter()
            .map(|art| {
                art.bodies
                    .iter()
                    .map(|b| b.linear_momentum())
                    .sum::<Vector3<Float>>()
            })
            .sum::<Vector3<Float>>()
            + self
                .deformables
                .iter()
                .map(|b| b.linear_momentum())
                .sum::<Vector3<Float>>()
    }
}

#[cfg(test)]
mod hybrid_tests {
    use na::{vector, DVector, Vector3};

    use crate::{
        assert_close, assert_vec_close,
        collision::halfspace::HalfSpace,
        hybrid::{
            articulated::Articulated,
            builders::{
                build_cube_cloth, build_cube_frenzy, build_gripper_cube, build_parallel_bar,
                build_range_constrained_joint, build_teddy,
            },
            control::ArticulatedController,
            ContactModel, Deformable, Hybrid, Rigid,
        },
        joint::{Joint, JointPosition, JointVelocity},
        spatial::{pose::Pose, spatial_vector::SpatialVector, transform::Transform3D},
        types::Float,
        util::{read_file, spatial_to_linear_velocity},
        GRAVITY, PI, WORLD_FRAME,
    };

    #[test]
    fn no_collision() {
        // Arrange
        let mut state = Hybrid::empty();

        let mut sphere = Articulated::new_sphere("sphere", 1., 1.);
        sphere.set_joint_q(
            0,
            JointPosition::Pose(Pose::translation(vector![2.1, 0., 0.])),
        );
        let v_sphere = vector![1., 0., 0.];
        sphere.set_joint_v(0, JointVelocity::Spatial(SpatialVector::linear(v_sphere)));

        state.add_articulated(sphere);
        state.add_deformable(Deformable::new_tetrahedron());

        let v = vector![-1., 0., 0.];
        let v = vec![v, v, v, v];
        let qdot0 = DVector::from_iterator(
            state.deformables[0].q.len(),
            v.iter().flat_map(|x| x.iter().copied()),
        ); // TODO: add a util fn that flattens a Vec<Vector3>
        state.set_deformable_velocities(vec![v]);

        state.disable_gravity();

        // Act
        let final_time = 1.0;
        let dt = 1e-3;
        let num_steps = (final_time / dt) as usize;
        for _s in 0..num_steps {
            state.step(dt, &vec![]);
        }

        // Assert
        let sphere = &state.articulated[0].bodies[0];
        assert_vec_close!(sphere.twist.linear, v_sphere, 1e-3);
        assert_vec_close!(sphere.twist.angular, vector![0., 0., 0.], 1e-3);

        let deformable = &state.deformables[0];
        assert_vec_close!(&deformable.qdot, qdot0, 1e-3);
    }

    #[test]
    fn collision() {
        // Arrange
        let mut state = Hybrid::empty();

        // add rigid sphere
        let mut sphere = Articulated::new_sphere("sphere", 1., 1.);
        sphere.set_joint_q(
            0,
            JointPosition::Pose(Pose::translation(vector![2.5, 0., 0.])),
        );
        let v_sphere = vector![-1., 0., 0.];
        sphere.set_joint_v(0, JointVelocity::Spatial(SpatialVector::linear(v_sphere)));
        state.add_articulated(sphere);

        state.add_deformable(Deformable::new_octahedron());
        let v_deformable = vector![1. / 7., 0., 0.];
        let v = vec![v_deformable; 7];
        state.set_deformable_velocities(vec![v]);

        state.disable_gravity();

        let linear_momentum = state.linear_momentum();

        // Act
        let final_time = 1.0;
        let dt = 1e-3;
        let num_steps = (final_time / dt) as usize;
        for _s in 0..num_steps {
            state.step(dt, &vec![]);
        }

        // Assert
        let sphere = &state.articulated[0].bodies[0];
        assert!((sphere.twist.linear - v_sphere).x > 0.);

        let deformable = &state.deformables[0];
        for vel in deformable.get_velocities() {
            assert!((vel - v_deformable).x < 0.);
        }

        assert_vec_close!(state.linear_momentum(), linear_momentum, 1e-3);
    }

    #[test]
    fn two_carts_squashing_cube() {
        // Arrange
        let mut state = Hybrid::empty();

        let l_cube = 1.0;
        let cart_offset = 0.0; // Note: this is useful for making sure contact point is not on mesh edge. Collision-handling is not exactly penetration free because satisfying the contact constraint for contact point and normal at current step, does not ensure no penetration after velocity integration, because nearest point and normal could change.
                               // TODO(contact): make the test work without offset

        let m = 1.0;
        let w = 1.0;
        let d = 0.1;
        let cart_frame = "cart";
        let cart = Rigid::new_cuboid_at(&vector![0., 0., 0.], m, w, d, d, cart_frame);
        let cart_to_world = Transform3D::move_xyz(
            cart_frame,
            WORLD_FRAME,
            l_cube + 0.5 + w / 2.,
            cart_offset,
            0.,
        );

        let bodies = vec![cart];
        let joints = vec![Joint::new_prismatic(cart_to_world, Vector3::x_axis())];
        let mut articulated = Articulated::new(bodies, joints);
        articulated.set_joint_v(0, JointVelocity::Float(-1.0));
        state.add_articulated(articulated);

        let cart2_frame = "cart2";
        let cart2 = Rigid::new_cuboid_at(&vector![0., 0., 0.], m, w, d, d, cart2_frame);
        let cart2_to_world =
            Transform3D::move_xyz(cart2_frame, WORLD_FRAME, -0.5 - w / 2., cart_offset, 0.);
        let bodies = vec![cart2];
        let joints = vec![Joint::new_prismatic(cart2_to_world, Vector3::x_axis())];
        let mut articulated = Articulated::new(bodies, joints);
        articulated.set_joint_v(0, JointVelocity::Float(1.0));
        state.add_articulated(articulated);

        state.add_deformable(Deformable::new_cube(1e2)); // k = 1e2
        state.disable_gravity();

        // Act
        let final_time = 2.0;
        let dt = 1e-3;
        let num_steps = (final_time / dt) as usize;
        for _s in 0..num_steps {
            state.step(dt, &vec![]);
        }

        // Assert
        let v_cart = state.articulated[0].v()[0];
        let v_cart2 = state.articulated[1].v()[0];
        // assert_close!(v_cart, -v_cart2, 1e-2); // TODO: test under no friction
        assert!(v_cart > 0.);
        assert!(v_cart2 < 0.);
        let vs = state.deformables[0].get_velocities();
        for v in vs.iter() {
            assert_vec_close!(v, [0.; 3], 2e-2); // set tol to 1e-2, under no friction
        }
    }

    #[test]
    fn cube_cloth() {
        // Arrange
        let mut state = build_cube_cloth();

        // Act
        let final_time = 0.11;
        let dt = 1e-3;
        let num_steps = (final_time / dt) as usize;
        for _s in 0..num_steps {
            state.step(dt, &vec![0., 0., 0.]);
        }
    }

    #[ignore] // brittle, depends on dt
    #[test]
    fn gripper() {
        // Arrange
        let mut state = build_gripper_cube();

        // Act
        let final_time = 0.5;
        let dt = 1e-3;
        let num_steps = (final_time / dt) as usize;
        for _s in 0..num_steps {
            state.step(dt, &vec![0., 0., 0.]);
        }
    }

    #[test]
    fn teddy() {
        // Arrange
        let buf = read_file("data/teddy.vtk");
        let mut state = build_teddy(&buf);

        // Act - a smoke test that the mesh loads and steps. It starts 0.66 m up
        // and would not reach the ground for 0.37 s anyway, so more steps of
        // free fall only cost time.
        let final_time = 0.01;
        let dt = 1e-3;
        let num_steps = (final_time / dt) as usize;
        for _s in 0..num_steps {
            state.step(dt, &vec![0., 0., 0.]);
        }
    }

    #[test]
    fn cube_frenzy() {
        // Arrange
        let mut state = build_cube_frenzy();

        // Act
        let final_time = 1.0;
        let dt = 1. / 120.;
        let num_steps = (final_time / dt) as usize;
        for _s in 0..num_steps {
            state.step(dt, &vec![0., 0., 0.]);
        }
    }

    #[ignore] // TODO: complete this test
    #[test]
    fn double_pendulum_and_cube() {
        // Arrange
        let mut state = Hybrid::empty();
        let l = 1.0;
        let r = 0.1;
        let pendulum_frame = "pendulum";
        let pendulum2_frame = "pendulum2";
        let bodies = vec![
            Rigid::new_sphere_at(&vector![-l, 0., 0.], 1., r, pendulum_frame),
            Rigid::new_sphere_at(&vector![0., 0., l], 1., r, pendulum2_frame),
        ];
        let pendulum_to_world = Transform3D::move_x(pendulum_frame, WORLD_FRAME, -l);
        let pendulum2_to_pendulum = Transform3D::move_x(pendulum2_frame, pendulum_frame, -l);

        let joints = vec![
            Joint::new_revolute(pendulum_to_world, Vector3::y_axis()),
            Joint::new_revolute(pendulum2_to_pendulum, Vector3::y_axis()),
        ];
        state.add_articulated(Articulated::new(bodies, joints));

        state.add_deformable(Deformable::new_cube(1e2));

        // Act
        let final_time = 1.4;
        let dt = 1e-3;
        let num_steps = (final_time / dt) as usize;
        for _s in 0..num_steps {
            state.step(dt, &vec![]);
        }

        // Assert
    }

    #[test]
    fn parallel_bar() {
        // Arrange
        let mut state = build_parallel_bar();

        // Act
        let final_time = 1.0;
        let dt = 1e-3;
        let num_steps = (final_time / dt) as usize;
        for _s in 0..num_steps {
            state.step(dt, &vec![]);
        }

        // Assert
        let bar4 = &state.articulated[0].bodies[3];
        let v = bar4.twist;
        let origin = vector![0., 0., 0.];
        assert_vec_close!(spatial_to_linear_velocity(&v, &origin), [0., 0., 0.], 1e-4);
    }

    /// A gap can only be closed by the motion between two bodies, so what they
    /// share -- a chassis driving, an arm swinging the hand they are both on --
    /// does not widen the search between them.
    #[test]
    fn closing_speed_is_the_motion_between_two_bodies() {
        use super::{closing_speed, BodyMotion};

        let motion = |angular: Vector3<Float>, linear: Vector3<Float>, x: Float| BodyMotion {
            now: SpatialVector::new(angular, linear),
            free: SpatialVector::new(angular, linear),
            sphere: Some((vector![x, 0., 0.], 1.)),
        };
        let at_rest = vector![0., 0., 0.];
        let carried = vector![0., 3., 0.];
        let spin = vector![0., 0., 5.];

        // Carried along together, or spun about one axis together, they close
        // on nothing
        assert_close!(
            closing_speed(&motion(at_rest, carried, 0.), &motion(at_rest, carried, 1.)),
            0.,
            1e-12
        );
        assert_close!(
            closing_speed(&motion(spin, carried, 0.), &motion(spin, carried, 1.)),
            0.,
            1e-12
        );

        // Moving apart in a straight line is the difference between the two
        assert_close!(
            closing_speed(&motion(at_rest, carried, 0.), &motion(at_rest, at_rest, 1.)),
            3.,
            1e-12
        );

        // Too far apart for their spheres to overlap, there is nothing to close
        assert_close!(
            closing_speed(&motion(at_rest, carried, 0.), &motion(at_rest, at_rest, 5.)),
            0.,
            1e-12
        );

        // Either twist can be the faster of the two: the free one here
        let mut pushed = motion(at_rest, at_rest, 0.);
        pushed.free = SpatialVector::new(at_rest, vector![2., 0., 0.]);
        assert_close!(
            closing_speed(&pushed, &motion(at_rest, at_rest, 1.)),
            2.,
            1e-12
        );

        // With no sphere to go by, nothing rules a contact out
        let mut unbounded = motion(at_rest, at_rest, 0.);
        unbounded.sphere = None;
        assert!(closing_speed(&unbounded, &motion(at_rest, at_rest, 1.)).is_infinite());
    }

    /// Held at zero relative velocity alone, a pin carried round an arc by
    /// straight steps walks off it, and at this large a step it would have come
    /// visibly apart within the two seconds.
    #[test]
    fn parallel_bar_stays_closed() {
        // Arrange
        let mut state = build_parallel_bar();

        // Act
        let dt = 1e-2;
        for _s in 0..200 {
            state.step(dt, &vec![]);

            // Assert - bar 4's end is pinned to bar 1's, a bar's length from
            // bar 4's frame
            let bars = &state.articulated[0].bodies;
            let pin = bars[3].pose.to_isometry() * na::Point3::new(0., 0., 1.);
            let gap = (pin.coords - bars[0].pose.translation).norm();
            assert!(gap < 0.02, "the pin has come {gap} apart");
        }
    }

    /// An axis a CAD export wrote to a few decimals leaves the rows that forbid
    /// tilting a few times 1e-6 rather than zero. Those have nothing to forbid
    /// on a planar loop, and counted as held they lock it solid.
    #[test]
    fn a_closure_tilted_by_rounding_does_not_lock() {
        // Arrange
        let mut state = build_parallel_bar();
        state.set_contact_model(ContactModel::TwoPass);
        match &mut state.articulated[0].constraints[0] {
            crate::joint::constraint::Constraint::Revolute(closure) => {
                closure.axis = na::UnitVector3::new_normalize(vector![3e-6, 1., 0.]);
            }
            _ => unreachable!(),
        }

        // Act
        let dt = 1e-3;
        for _s in 0..500 {
            state.step(dt, &vec![]);
        }

        // Assert - it fell, as the planar loop it is
        assert!(state.articulated[0].q().norm() > 0.1);
    }

    /// Dry friction should slow a joint down at exactly γ/I, then hold it at rest
    /// instead of letting it run backwards.
    #[test]
    fn joint_friction_decelerates_and_stops() {
        // Arrange
        let mut state = Hybrid::empty();

        let m = 1.0;
        let r = 0.5;
        let inertia = 2. / 5. * m * r * r; // sphere spinning about its own center
        let friction = 0.2;
        let v0 = 2.0;

        let frame = "flywheel";
        let body = Rigid::new_sphere(m, r, frame);
        let joint =
            Joint::new_revolute(Transform3D::identity(frame, WORLD_FRAME), Vector3::z_axis())
                .with_dry_friction(friction);
        let mut articulated = Articulated::new(vec![body], vec![joint]);
        articulated.set_joint_v(0, JointVelocity::Float(v0));
        state.add_articulated(articulated);
        state.disable_gravity();

        let decel = friction / inertia;
        let t_stop = v0 / decel;

        // Act
        let dt = 1e-3;
        let num_steps = (2. * t_stop / dt) as usize;
        for s in 0..num_steps {
            state.step(dt, &vec![]);

            // Assert - friction is a torque, so the impulse it removes each step
            // scales with dt, making the deceleration independent of the timestep.
            // The tolerance is for the one step that lands on the kink of |v|, where
            // both half-spaces go active at once and the interior point solver is at
            // its least accurate; every other step is exact to ~1e-9.
            let t = (s + 1) as Float * dt;
            let v_expected = (v0 - decel * t).max(0.);
            assert_close!(state.articulated[0].v()[0], v_expected, 2e-4);
        }

        // Assert - it settles to a true stop rather than creeping or reversing
        assert_close!(state.articulated[0].v()[0], 0., 1e-9);
        // Assert - it swept the angle it takes to stop
        assert_close!(
            state.articulated[0].q()[0],
            v0 * v0 / (2. * decel),
            v0 * dt // discretization drift of the ramp down to zero
        );
    }

    /// A joint stays put while the torque driving it stays under the friction limit,
    /// and moves once it does not.
    #[test]
    fn joint_friction_holds_against_gravity() {
        // Arrange
        let m = 1.0;
        let r = 0.05;
        let l = 0.5;
        let frame = "arm";
        let gravity_torque = m * GRAVITY * l; // arm sticking straight out from the joint

        let build = |friction: Float| {
            let mut state = Hybrid::empty();
            let body = Rigid::new_sphere_at(&vector![l, 0., 0.], m, r, frame);
            let joint =
                Joint::new_revolute(Transform3D::identity(frame, WORLD_FRAME), Vector3::y_axis())
                    .with_dry_friction(friction);
            state.add_articulated(Articulated::new(vec![body], vec![joint]));
            state
        };
        let mut stuck = build(1.5 * gravity_torque);
        let mut slipping = build(0.5 * gravity_torque);

        // Act
        let final_time = 0.2;
        let dt = 1e-3;
        let num_steps = (final_time / dt) as usize;
        for _s in 0..num_steps {
            stuck.step(dt, &vec![]);
            slipping.step(dt, &vec![]);
        }

        // Assert
        assert_close!(stuck.articulated[0].v()[0], 0., 1e-6);
        assert_close!(stuck.articulated[0].q()[0], 0., 1e-6);
        assert!(slipping.articulated[0].q()[0].abs() > 0.1);
    }

    /// A prismatic joint's armature is mass along its axis with no weight: a
    /// slider falling on one accelerates at g m / (m + armature), and its dry
    /// friction, in newtons, holds it once it is more than the weight.
    #[test]
    fn prismatic_armature_slows_a_fall_and_friction_stops_it() {
        // Arrange
        let m = 0.5;
        let armature = 1.5;
        let frame = "slider";
        let build = |friction: Float| {
            let mut state = Hybrid::empty();
            let body = Rigid::new_sphere(m, 0.02, frame);
            let joint =
                Joint::new_prismatic(Transform3D::identity(frame, WORLD_FRAME), Vector3::z_axis())
                    .with_armature(armature)
                    .with_dry_friction(friction);
            state.add_articulated(Articulated::new(vec![body], vec![joint]));
            state
        };
        let mut falling = build(0.);
        let mut held = build(1.5 * m * GRAVITY);

        // Act
        let final_time = 0.2;
        let dt = 1e-3;
        for _s in 0..(final_time / dt) as usize {
            falling.step(dt, &vec![]);
            held.step(dt, &vec![]);
        }

        // Assert
        let a = GRAVITY * m / (m + armature);
        assert_close!(falling.articulated[0].v()[0], -a * final_time, 1e-6);
        assert_close!(held.articulated[0].q()[0], 0., 1e-6);
    }

    /// A body whose visual asks for no friction at all slides along the ground
    /// instead of being pinned to the spot.
    ///
    /// Zero is what the simulator's placement panel writes for an object the user
    /// wants frictionless (roadmap#13). The dual cone's normal row used to be
    /// `n / mu`, so such a contact reached the solve as a row of infinities and it
    /// answered with a velocity of exactly zero -- a body glued down, which is the
    /// opposite of what was asked for, and with nothing anywhere to say so.
    ///
    /// Run under both contact models, since each reads the coefficient its own way.
    #[test]
    fn a_frictionless_body_slides_along_the_ground() {
        for model in [ContactModel::Cone, ContactModel::TwoPass] {
            a_frictionless_body_slides_along_the_ground_under(model);
        }
    }

    fn a_frictionless_body_slides_along_the_ground_under(model: ContactModel) {
        // Arrange
        const T: Float = 0.25;
        const DT: Float = 1. / 3600.;
        let v0 = 0.2;
        let w = 0.05;
        let slide = |mu: Float| {
            let mut state = Hybrid::empty();
            state.set_contact_model(model);
            state.add_halfspace(HalfSpace::new(Vector3::z_axis(), 0.));
            let mut cube = Articulated::new_cube_at("block", 0.02, w, &vector![0., 0., w / 2.]);
            cube.bodies[0].visual[0].3 = Some(mu);
            cube.set_joint_v(
                0,
                JointVelocity::Spatial(SpatialVector::linear(vector![v0, 0., 0.])),
            );
            state.add_articulated(cube);

            // Act - a quarter of a second, at the rate the page steps the scene
            // at: long enough for the gripped block to have stopped (~0.06 s)
            for _s in 0..(T / DT).round() as usize {
                state.step(DT, &vec![]);
            }
            state.articulated[0].bodies[0].pose.to_isometry().translation
        };

        // Assert - it has gone the run's travel at the speed it was pushed off
        // at, having neither slowed down nor sunk into the floor
        let free = slide(0.);
        assert_close!(free.x, v0 * T, 1e-3);
        assert_close!(free.z, w / 2., 1e-3);
        // Assert - and it is the coefficient doing that, not the contact having
        // stopped working: the same block on ABS's own 0.35 stops within a
        // centimetre of where it started.
        assert!(slide(0.35).x < 0.01);
    }

    /// Two bodies slide on each other at the coefficient the pair of them makes,
    /// rather than at the scene's own.
    ///
    /// A visual has always carried its own coefficient and the halfspace pass has
    /// always read it; the articulated-articulated pass took `friction_mu`
    /// instead, so *whatever* two bodies were made of they met at the scene-wide
    /// 1.0 -- rubber on rubber. That is not merely too grippy. The dual cone
    /// constrains a contact's relative velocity into a cone of half-angle
    /// `atan(1/mu)` about its normal, so two contacts whose normals are further
    /// apart than twice that leave only zero: at 1.0 that is 90 degrees, which
    /// any two faces meeting at a sharper edge than a right angle exceed. A
    /// dropped part landing on the corner of another was welded to it in mid-air,
    /// with nothing in the scene to say why.
    ///
    /// Run under both contact models, since each reads the coefficient its own way.
    #[test]
    fn two_bodies_slide_on_each_other_at_their_own_friction() {
        for model in [ContactModel::Cone, ContactModel::TwoPass] {
            two_bodies_slide_on_each_other_at_their_own_friction_under(model);
        }
    }

    fn two_bodies_slide_on_each_other_at_their_own_friction_under(model: ContactModel) {
        // Arrange
        const T: Float = 0.25;
        const DT: Float = 1. / 3600.;
        let v0 = 0.2;
        let w = 0.05;
        let slide = |mu: Float| {
            let mut state = Hybrid::empty();
            state.set_contact_model(model);
            state.add_halfspace(HalfSpace::new(Vector3::z_axis(), 0.));

            // A heavy slab resting on the ground, and the block on top of it, so
            // that the only contact under the moving body is body-on-body -- and
            // far wider than a second's travel, so the block stays on it
            let slab = 1.0;
            let mut below = Articulated::new_cube_at("slab", 100., slab, &vector![0., 0., slab / 2.]);
            below.bodies[0].visual[0].3 = Some(mu);
            state.add_articulated(below);

            let mut block =
                Articulated::new_cube_at("block", 0.02, w, &vector![0., 0., slab + w / 2.]);
            block.bodies[0].visual[0].3 = Some(mu);
            block.set_joint_v(
                0,
                JointVelocity::Spatial(SpatialVector::linear(vector![v0, 0., 0.])),
            );
            state.add_articulated(block);

            // Act - a quarter of a second, at the rate the page steps the scene
            // at: long enough for the gripped block to have stopped (~0.06 s)
            for _s in 0..(T / DT).round() as usize {
                state.step(DT, &vec![]);
            }
            state.articulated[1].bodies[0].pose.to_isometry().translation
        };

        // Assert - frictionless, it keeps the speed it was pushed off at rather
        // than being held by a coefficient belonging to the scene and not to it
        let free = slide(0.);
        assert_close!(free.x, v0 * T, 1e-2);
        // Assert - and the contact is still working: on ABS's own 0.35 the same
        // block stops within a centimetre, and stays up on the one below it
        let gripped = slide(0.35);
        assert!(gripped.x < 0.01);
        assert_close!(gripped.z, 1. + w / 2., 1e-3);
    }

    /// A block pushed along the ground under `TwoPass` stays on the ground and
    /// stops where Coulomb friction says it should, `v0^2 / (2 mu g)` along.
    ///
    /// Under the cone a sliding contact has to leave the surface at `mu` times
    /// its slip, so the same block skips along the floor in a run of little
    /// hops instead -- which is the contrast asserted at the end, so this test
    /// fails if the two models ever stop being different.
    #[test]
    fn a_sliding_block_stays_down_and_stops_at_the_coulomb_distance() {
        // Arrange
        let v0 = 0.2;
        let w = 0.05;
        let mu = 0.35;
        let dt = 1. / 3600.;
        let slide = |model: ContactModel| {
            let mut state = Hybrid::empty();
            state.set_contact_model(model);
            // The page's own tolerance. At the default, the solver's residual
            // is enough to set a block on four corners rocking by microradians
            // under either model, and the impacts as each corner lands back
            // add a few percent to the friction.
            state.set_solver_tolerance(1e-10);
            state.add_halfspace(HalfSpace::new(Vector3::z_axis(), 0.));
            let mut cube = Articulated::new_cube_at("block", 0.02, w, &vector![0., 0., w / 2.]);
            cube.bodies[0].visual[0].3 = Some(mu);
            cube.set_joint_v(
                0,
                JointVelocity::Spatial(SpatialVector::linear(vector![v0, 0., 0.])),
            );
            state.add_articulated(cube);

            // Act - a quarter second, at the rate the page steps the scene at:
            // longer than the slide takes to stop
            let mut lifted: Float = 0.;
            for _s in 0..900 {
                state.step(dt, &vec![]);
                let z = state.articulated[0].bodies[0].pose.to_isometry().translation.z;
                lifted = lifted.max(z - w / 2.);
            }
            let x = state.articulated[0].bodies[0].pose.to_isometry().translation.x;
            (x, lifted)
        };

        // Assert - it slid as far as kinetic friction lets it, to within the
        // half a step's travel that integrating the slow-down in steps costs,
        // and never left the ground on the way
        let (x, lifted) = slide(ContactModel::TwoPass);
        assert_close!(x, v0 * v0 / (2. * mu * GRAVITY), v0 * dt);
        assert!(lifted < 1e-6, "lifted {lifted} m");
        // Assert - while the cone, with the same block, hops a fifth of a
        // millimetre off the floor: `(mu * v0)^2 / 2g`, near enough
        let (_, lifted) = slide(ContactModel::Cone);
        assert!(lifted > 1e-4, "lifted {lifted} m");
    }

    /// Holds each wheel of a four-wheeled robot at a speed, left side forward
    /// and right side back, with a torque proportional to how far off it is --
    /// a robot told to turn right on the spot.
    struct TurnOnTheSpot {
        wheel_speed: Float,
        gain: Float,
    }

    impl ArticulatedController for TurnOnTheSpot {
        fn control(&mut self, articulated: &Articulated, _input: &Vec<Float>) -> DVector<Float> {
            let v = articulated.v();
            let mut tau = DVector::zeros(articulated.dof());
            // the chassis' floating joint is the first six; the wheels follow
            // in the order front-left, rear-left, front-right, rear-right
            for (i, side) in [(6, 1.), (7, 1.), (8, -1.), (9, -1.)] {
                tau[i] = self.gain * (side * self.wheel_speed - v[i]);
            }
            tau
        }
    }

    /// A skid-steer robot turning on the spot keeps all four wheels on the
    /// ground under `TwoPass`.
    ///
    /// The mobile manipulator in how-to-build-a-robot, which this is sized
    /// after: fixed wheels, so it turns by dragging every tyre sideways. Under
    /// the cone each of those sliding contacts is thrown up at `mu` times its
    /// sideways speed, and the robot bumps on its wheels all the way round --
    /// which is the contrast asserted at the end.
    #[test]
    fn a_skid_steer_turning_on_the_spot_keeps_its_wheels_on_the_ground() {
        // Arrange
        let wheelbase = 0.152;
        let track = 0.128;
        let r = 0.0215;
        let turn = |model: ContactModel| {
            let mut state = Hybrid::empty();
            state.set_contact_model(model);
            state.set_solver_tolerance(1e-10); // the page's own
            state.add_halfspace(HalfSpace::new(Vector3::z_axis(), 0.));

            // A chassis carried at axle height, clear of the ground, on four
            // wheels standing on it
            let chassis = Rigid::new_cuboid(0.3, wheelbase, track, 0.02, "chassis");
            let mut bodies = vec![chassis];
            let mut joints = vec![Joint::new_floating(Transform3D::move_xyz(
                "chassis",
                WORLD_FRAME,
                0.,
                0.,
                r,
            ))];
            for (name, x, y) in [
                ("front_left", wheelbase / 2., track / 2.),
                ("rear_left", -wheelbase / 2., track / 2.),
                ("front_right", wheelbase / 2., -track / 2.),
                ("rear_right", -wheelbase / 2., -track / 2.),
            ] {
                bodies.push(Rigid::new_sphere(0.02, r, name));
                joints.push(Joint::new_revolute(
                    Transform3D::move_xyz(name, "chassis", x, y, 0.),
                    Vector3::y_axis(),
                ));
            }
            state.add_articulated(Articulated::new(bodies, joints));
            // About 100 rpm at the wheel. The gain is kept under what one
            // explicit step can take of a wheel spinning free, I/dt.
            state.set_controller(
                0,
                TurnOnTheSpot {
                    wheel_speed: 10.,
                    gain: 0.005,
                },
            );

            // Act - half a second, at the rate the page steps the scene at
            let dt = 1. / 3600.;
            let mut lifted: Float = 0.;
            let mut yaw: Float = 0.;
            let mut last_yaw: Float = 0.;
            for _s in 0..1800 {
                state.step(dt, &vec![]);
                let robot = &state.articulated[0];
                for wheel in robot.bodies[1..].iter() {
                    let z = wheel.pose.to_isometry().translation.z;
                    lifted = lifted.max(z - r);
                }
                let now = robot.bodies[0].pose.to_isometry().rotation.euler_angles().2;
                let mut turned = now - last_yaw;
                if turned > PI {
                    turned -= 2. * PI;
                } else if turned < -PI {
                    turned += 2. * PI;
                }
                yaw += turned;
                last_yaw = now;
            }
            (yaw, lifted)
        };

        // Assert - it turned right, the way the wheels drive it -- left side
        // forward is clockwise seen from above -- with no wheel ever leaving
        // the ground
        let (yaw, lifted) = turn(ContactModel::TwoPass);
        assert!(yaw < -0.25, "turned {yaw} rad");
        assert!(lifted < 1e-6, "lifted {lifted} m");
        // Assert - while under the cone the same robot comes off the ground.
        // It also barely turns -- a tenth of the angle -- since every
        // sideways scrub has to be paid for by lifting the whole robot, which
        // in the mass matrix's terms costs more than braking the wheels does.
        let (yaw_cone, lifted) = turn(ContactModel::Cone);
        assert!(lifted > 1e-6, "lifted {lifted} m");
        assert!(yaw_cone.abs() < yaw.abs() / 5., "turned {yaw_cone} rad");
    }

    /// A body welded to the world stays exactly where it was fixed, and what
    /// hangs off it still answers to gravity.
    ///
    /// This is a robot arm bolted to the bench: without it a free-rooted URDF is
    /// pushed around the floor by its own servos' reaction torques, and the only
    /// way in from outside was `applied_spring`, which is a force and so holds a
    /// body approximately at best.
    #[test]
    fn a_body_fixed_to_the_world_does_not_move() {
        // Arrange - a base free to move, carrying an arm that gravity swings
        let l = 0.2;
        let w = 0.05;
        let m = 0.5;
        let run = |fixed: bool| {
            let mut state = Hybrid::empty();
            let base = Rigid::new_cuboid(m, w, w, w, "base");
            let base_joint = Joint::new_floating(Transform3D::identity("base", WORLD_FRAME));
            let arm = Rigid::new_cuboid_at(&vector![l / 2., 0., 0.], m, l, w, w, "arm");
            let arm_joint =
                Joint::new_revolute(Transform3D::identity("arm", "base"), Vector3::y_axis());
            let mut robot = Articulated::new(vec![base, arm], vec![base_joint, arm_joint]);
            if fixed {
                robot.fix_to_world(0);
            }
            state.add_articulated(robot);

            // Act - one second, at the rate the page steps the scene at. The arm
            // is a pendulum with a period well inside that, so how far it got is
            // the furthest it reached rather than where it ended up.
            let dt = 1. / 3600.;
            let mut swung: Float = 0.;
            for _s in 0..3600 {
                state.step(dt, &vec![]);
                swung = swung.max(state.articulated[0].q()[7].abs());
            }
            let base = state.articulated[0].bodies[0].pose.to_isometry().translation;
            (vector![base.x, base.y, base.z], swung)
        };

        // Assert - fixed, the base has not moved at all, while the arm on it
        // swung a quarter turn or better under its own weight
        let (held, swung) = run(true);
        assert_vec_close!(held, vector![0., 0., 0.], 1e-5);
        assert!(swung > PI / 4.);
        // Assert - and it is the weld doing that, not the scene: released, the
        // same base is a second's free fall lower
        let (dropped, _) = run(false);
        assert_close!(dropped.z, -0.5 * GRAVITY, 1e-2);
    }

    #[test]
    fn range_constrained_joint() {
        // Arrange
        let mut state = build_range_constrained_joint();
        let tol = 1e-2;

        // Act
        let final_time = 2.0;
        let dt = 1e-3;
        let num_steps = (final_time / dt) as usize;
        for _s in 0..num_steps {
            state.step(dt, &vec![]);

            // Assert
            let q = state.articulated[0].q();
            assert!(q[1] >= q[0] - PI / 4. - tol);
            assert!(q[1] <= q[0] + PI / 4. + tol);
        }
    }
}
