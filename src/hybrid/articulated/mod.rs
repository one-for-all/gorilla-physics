use std::collections::HashMap;

use itertools::izip;
use na::{vector, DMatrix, DVector, Matrix1xX, Matrix6xX, Point3, UnitQuaternion, Vector3};

use crate::{
    collision::{bvh::Bvh, halfspace::HalfSpace},
    hybrid::{
        collision::{Aabb, CONTACT_TOLERANCE, HALFSPACE_CONTACT_TOLERANCE},
        rigid::{Rigid, WorldInertia},
        visual::Visual,
    },
    joint::{
        constraint::{Constraint, RangeConstraint, RelativeRangeConstraint},
        Joint, JointPosition, JointVelocity,
    },
    spatial::{pose::Pose, spatial_vector::SpatialVector},
    types::Float,
    util::{
        quaternion_derivative, spatial_force_cross, spatial_motion_cross,
        spatial_to_linear_velocity, spatial_vector_transform_multiplier,
    },
    GRAVITY, WORLD_FRAME,
};

pub mod helper;
pub mod lump;

/// How large an entry has to be for a row of a loop closure's jacobian to say
/// anything -- radians per radian on an angular row, metres per radian on a
/// linear one.
///
/// A closure whose joints all turn about one direction cannot tilt, so the two
/// rows that forbid tilting have nothing to forbid. They ought to be zero, but a
/// CAD export writes its angles to a few decimals, which leaves them a few times
/// 1e-6: small enough to be nothing physically, and large enough that the
/// null space taken of the equality rows counts them as a direction held, and
/// the mechanism locks. See `Hybrid::step`'s `solve_dense`.
const CLOSURE_ROW_TOLERANCE: Float = 1e-4;

/// The fraction of a closure's position error taken out in a step.
///
/// Less than all of it, since the correction is worked out from a linearisation
/// at one pose, and since one large jump is what a light linkage cannot take
/// gracefully. A step's worth of drift is far smaller than what this leaves.
const CLOSURE_CORRECTION: Float = 0.2;

/// How large a closure's position error -- metres, or radians of tilt -- has to
/// be before it is worth correcting.
const CLOSURE_ERROR_TOLERANCE: Float = 1e-6;

/// How small a singular value of a closure's correction, against the largest,
/// marks a direction the rows repeat rather than one they ask for.
const CLOSURE_SINGULAR_VALUE: Float = 1e-8;

/// A hand laid on one body from outside the simulation: a damped spring pulling
/// a point on that body towards wherever the hand is asking for it, held until
/// it is replaced or cleared.
///
/// It is a spring the solve evaluates rather than a force handed over ready-made
/// because **both of its ends have to be the ones this step has**. The caller is
/// not part of the physics -- a cursor dragging a link -- and it runs at the
/// display's frame rate, which at `run(60, 0)` is sixty steps behind. A force
/// worked out up there is a sixty-step-old answer to where the body was and how
/// fast it was going, and on a light body free to turn that pumps energy in
/// rather than taking it out: a 20 g part grabbed a centimetre off its centre
/// spins up to a NaN inside a second. So the caller says where it is holding and
/// where it is pulling to, and the force is worked out here, every step.
///
/// A step does not spend it, so whoever set it is the one who takes it away.
pub struct AppliedSpring {
    pub body: usize,            // index into `Articulated::bodies`
    /// Where the hand holds the body, in that body's own frame -- so it stays
    /// the same material point as the body turns under it, without the caller
    /// having to say so again. Set from a world point by `set_applied_spring`.
    pub point: Vector3<Float>,
    pub target: Vector3<Float>, // where it is pulling `point` to, world frame
    pub stiffness: Float,       // N/m
    pub damping: Float,         // N s/m, against the velocity of `point`
    pub max_force: Float,       // N, the cap on the two of them together
}

/// bodies connected to each other through joints
pub struct Articulated {
    pub bodies: Vec<Rigid>, // all the rigid bodies in it
    pub joints: Vec<Joint>, // joints[i] connects bodies[i] to its parent

    pub parents: Vec<usize>, // parents[i] -> index of parent body of body i, and parents[i] == i means parent is world

    pub show_visual: bool,

    /// What a unit of each velocity, joint after joint, adds to the spatial
    /// twist of the bodies past its joint, in world frame. Up to date as of the
    /// last [`Articulated::update_jacobians`].
    motion_subspaces: Vec<SpatialVector>,
    /// Each body's inertia in world frame, as of the last
    /// [`Articulated::update_mass_matrix`]
    world_inertias: Vec<WorldInertia>,
    pub mass_matrix: DMatrix<Float>,

    pub constraints: Vec<Constraint>, // Joint constraints for kinematic loops
    /// The two bodies of each of `constraints`, lower index first, kept for
    /// [`Articulated::self_collision_pairs`] so it does not look a frame name up
    /// for every pair of bodies on every step.
    closure_pairs: Vec<(usize, usize)>,
    pub relative_range_constraints: Vec<RelativeRangeConstraint>, // range constraint between two q
    pub range_constraints: Vec<RangeConstraint>, // range constraint on a single q

    /// An outside hand on one of the bodies, if there is one. It travels with
    /// this articulated rather than being held against its index somewhere
    /// above, so re-ordering a `Hybrid`'s articulated cannot leave it pointing
    /// at the wrong robot.
    pub applied_spring: Option<AppliedSpring>,

    /// The bodies welded to the world where they stand, as indices into
    /// `bodies`. Held here for the same reason `applied_spring` is.
    ///
    /// A weld is a constraint rather than a swapped-in `FixedJoint`, which is
    /// what lets *any* body carry one rather than only a floating root, and what
    /// makes it reversible: `dof`, `offsets` and the mass matrix keep their
    /// shapes, so nothing keyed by joint index has to be rebuilt when a body is
    /// fixed or released. `Hybrid::step` is where it is enforced.
    pub fixed_to_world: Vec<usize>,

    /// Whether its bodies collide with each other, and not only with
    /// everything else. Off unless asked for, so that a hand-built robot whose
    /// links were never shaped to clear one another keeps behaving as it was
    /// tuned to. See [`Articulated::self_collision_pairs`] for which pairs.
    pub self_collision: bool,

    /// Per body, a box around everything it collides with, taken when the
    /// articulated is built -- see [`Articulated::clears_halfspace`]. `None`
    /// for a body with nothing to collide with.
    collision_bounds: Vec<Option<CollisionBound>>,
}

/// A box in a body's own frame holding every collider the body carries, and
/// a sphere about the box's centre holding them as well.
struct CollisionBound {
    min: Vector3<Float>,
    max: Vector3<Float>,
    /// How far from the box's centre any point of any collider is. Taken over
    /// the colliders themselves -- a mesh's vertices, a sphere's surface -- so
    /// that it is the reach of the body rather than of its box: a gear is a
    /// disc, whose box reaches half as far again into its corners.
    radius: Float,
    /// How many visuals the body had when the box was taken. A body whose
    /// count has moved since is not judged by it, so a collider pushed on after
    /// the build is still looked at.
    visuals: usize,
    /// A tree over each collider's own box, in the same frame, whose items are
    /// indices into the body's visuals -- see [`Articulated::collider_pairs`].
    colliders: Bvh,
}

impl CollisionBound {
    /// The box around `body`'s colliders: each one's own box, carried into the
    /// body's frame by its isometry, and boxed again. Larger than the colliders
    /// it holds, never smaller, which is all a test that only ever rules
    /// contacts *out* needs of it.
    fn of(body: &Rigid) -> Option<Self> {
        let mut min = Vector3::repeat(Float::INFINITY);
        let mut max = Vector3::repeat(Float::NEG_INFINITY);
        let mut boxes = vec![];
        let mut items = vec![];
        for (index, (visual, iso, _color, _mu, collidable)) in body.visual.iter().enumerate() {
            if !collidable {
                continue;
            }
            let (lo, hi) = match visual {
                Visual::RigidMesh(mesh) => (mesh.aabb_min, mesh.aabb_max),
                Visual::Sphere(sphere) => (Vector3::repeat(-sphere.r), Vector3::repeat(sphere.r)),
                Visual::Cuboid(cuboid) => (-cuboid.half_extents(), cuboid.half_extents()),
                Visual::Point(_) => (Vector3::zeros(), Vector3::zeros()),
            };
            let mut collider_min = Vector3::repeat(Float::INFINITY);
            let mut collider_max = Vector3::repeat(Float::NEG_INFINITY);
            for x in [lo.x, hi.x] {
                for y in [lo.y, hi.y] {
                    for z in [lo.z, hi.z] {
                        let corner = (iso * Point3::new(x, y, z)).coords;
                        collider_min = collider_min.inf(&corner);
                        collider_max = collider_max.sup(&corner);
                    }
                }
            }
            min = min.inf(&collider_min);
            max = max.sup(&collider_max);
            boxes.push((collider_min, collider_max));
            items.push(index);
        }
        if boxes.is_empty() {
            return None;
        }

        let center = (min + max) / 2.;
        let mut radius: Float = 0.;
        for (visual, iso, _color, _mu, collidable) in body.visual.iter() {
            if !collidable {
                continue;
            }
            let from_center = |point: Point3<Float>| ((iso * point).coords - center).norm();
            let reach = match visual {
                Visual::RigidMesh(mesh) => mesh
                    .vertices
                    .iter()
                    .map(|v| from_center(Point3::from(*v)))
                    .fold(0., Float::max),
                Visual::Sphere(sphere) => from_center(Point3::origin()) + sphere.r,
                Visual::Cuboid(cuboid) => {
                    let half = cuboid.half_extents();
                    let mut reach: Float = 0.;
                    for x in [-half.x, half.x] {
                        for y in [-half.y, half.y] {
                            for z in [-half.z, half.z] {
                                reach = reach.max(from_center(Point3::new(x, y, z)));
                            }
                        }
                    }
                    reach
                }
                Visual::Point(_) => from_center(Point3::origin()),
            };
            radius = radius.max(reach);
        }
        Some(CollisionBound {
            min,
            max,
            radius,
            visuals: body.visual.len(),
            colliders: Bvh::over_pieces(boxes, items),
        })
    }
}

impl Articulated {
    pub fn new(bodies: Vec<Rigid>, joints: Vec<Joint>) -> Self {
        let mut frame_to_id = HashMap::new();
        for (i, body) in bodies.iter().enumerate() {
            frame_to_id.insert(body.inertia.frame.clone(), i);
        }
        let mut parents = vec![0; bodies.len()];
        for joint in joints.iter() {
            let parent = &joint.transform().to;
            let child = &joint.transform().from;
            if parent == WORLD_FRAME {
                parents[frame_to_id[child]] = frame_to_id[child];
            } else {
                parents[frame_to_id[child]] = frame_to_id[parent];
            }
        }

        let collision_bounds = bodies.iter().map(CollisionBound::of).collect();
        let mut state = Self {
            bodies: bodies,
            joints: joints,
            parents: parents,
            show_visual: true,
            motion_subspaces: vec![],
            world_inertias: vec![],
            mass_matrix: DMatrix::<Float>::zeros(0, 0),
            constraints: vec![],
            closure_pairs: vec![],
            relative_range_constraints: vec![],
            range_constraints: vec![],
            applied_spring: None,
            fixed_to_world: vec![],
            self_collision: false,
            collision_bounds,
        };

        state.update_body_states();
        state
    }

    /// Whether everything body `body` collides with is clear of `halfspace`,
    /// judged by one test of the box around it all rather than one per
    /// collider.
    ///
    /// A robot exported from CAD hangs hundreds of meshes off its chassis --
    /// every screw and PCB part, lumped in -- and the halfspace pass used to
    /// place and test each of them every step only to find what this box says
    /// at once: that the chassis is riding on its wheels, clear of the ground.
    ///
    /// Only ever rules contacts out: `false` means "look closer", never
    /// "touching". The box is the one taken when the articulated was built,
    /// which is when a body's visuals are settled, as a mesh's own box is taken
    /// when the mesh is; a body whose visuals have since grown or shrunk is
    /// always looked at.
    pub fn clears_halfspace(&self, body: usize, halfspace: &HalfSpace) -> bool {
        let Some(Some(bound)) = self.collision_bounds.get(body) else {
            return false;
        };
        let rigid = &self.bodies[body];
        if rigid.visual.len() != bound.visuals {
            return false;
        }

        // The halfspace brought into the body's frame, as
        // `mesh_halfspace_collide` brings it into a mesh's.
        let iso = rigid.pose.to_isometry();
        let normal = iso.inverse_transform_vector(&halfspace.normal);
        let point = iso
            .inverse_transform_point(&Point3::from(halfspace.point))
            .coords;
        // The corner of the box reaching furthest into the halfspace.
        let deepest = Vector3::from_fn(|axis, _| {
            if normal[axis] >= 0. {
                bound.min[axis]
            } else {
                bound.max[axis]
            }
        });
        // Twice the band any collider counts as touching across, so rounding
        // in the two transforms cannot rule out a contact a collider would
        // have reported.
        (deepest - point).dot(&normal) > 2. * HALFSPACE_CONTACT_TOLERANCE
    }

    /// The box around everything body `body` collides with, in world frame,
    /// for ruling out a pair of bodies with one test before testing their
    /// colliders pair by pair.
    ///
    /// `None` when there is no box to go by -- a body with nothing to collide
    /// with, or one whose visuals have changed since the box was taken -- which
    /// a caller has to read as "look closer", as [`Self::clears_halfspace`]
    /// does.
    pub fn world_collision_box(&self, body: usize) -> Option<Aabb> {
        let bound = self.collision_bounds.get(body)?.as_ref()?;
        let rigid = &self.bodies[body];
        if rigid.visual.len() != bound.visuals {
            return None;
        }
        Some(Aabb::new(bound.min, bound.max).transformed(&rigid.pose.to_isometry()))
    }

    /// A sphere around everything body `body` collides with, in world frame:
    /// its centre and its radius. For bounding how fast any point of the body
    /// can be moving, which its spin times this radius does more tightly than
    /// times the reach of its box. `None` when [`Self::world_collision_box`]
    /// is, and for the same reasons.
    pub fn world_collision_sphere(&self, body: usize) -> Option<(Vector3<Float>, Float)> {
        let bound = self.collision_bounds.get(body)?.as_ref()?;
        let rigid = &self.bodies[body];
        if rigid.visual.len() != bound.visuals {
            return None;
        }
        let center = rigid.pose.to_isometry() * Point3::from((bound.min + bound.max) / 2.);
        Some((center.coords, bound.radius))
    }

    /// The tree over body `body`'s colliders, `None` when
    /// [`Self::world_collision_box`] is, and for the same reasons.
    fn collider_tree(&self, body: usize) -> Option<&Bvh> {
        let bound = self.collision_bounds.get(body)?.as_ref()?;
        (self.bodies[body].visual.len() == bound.visuals).then_some(&bound.colliders)
    }

    /// Which colliders of body `body` and of `other`'s body `other_body` could
    /// be in contact, as `(k, l)` indices into the two bodies' visuals, in
    /// ascending order -- the order two nested loops over the visuals would
    /// take them in, which is what decides the weld between coincident contacts.
    ///
    /// One box around a body says little about a robot exported from CAD: its
    /// chassis is hundreds of screws and PCB parts, and a single tall part
    /// stretches the box over all of them, up into whatever moves above it.
    /// Then every collider of the one was placed against every collider of the
    /// other, every step, to find them all apart. Walking the two bodies' trees
    /// against each other costs what is actually near instead.
    ///
    /// Only ever rules pairs out, across the margin `boxes_apart` in
    /// `Hybrid::step` allows two bodies -- twice as far as any contact is looked
    /// for -- so the contacts found are the ones the nested loops would find. A
    /// body whose visuals have changed since its tree was taken has every
    /// collider of its offered.
    pub fn collider_pairs(
        &self,
        body: usize,
        other: &Articulated,
        other_body: usize,
    ) -> Vec<(usize, usize)> {
        let mut pairs = vec![];
        let trees = self.collider_tree(body).zip(other.collider_tree(other_body));
        if let Some((tree, other_tree)) = trees {
            let other_to_self = self.bodies[body].pose.to_isometry().inverse()
                * other.bodies[other_body].pose.to_isometry();
            tree.visit_near_pairs(other_tree, &other_to_self, 2. * CONTACT_TOLERANCE, |k, l| {
                pairs.push((k, l))
            });
            pairs.sort_unstable();
        } else {
            let collidable = |rigid: &Rigid| -> Vec<usize> {
                (0..rigid.visual.len())
                    .filter(|&k| rigid.visual[k].4)
                    .collect()
            };
            let others = collidable(&other.bodies[other_body]);
            for k in collidable(&self.bodies[body]) {
                pairs.extend(others.iter().map(|&l| (k, l)));
            }
        }
        pairs
    }

    /// The pairs of its own bodies to test against each other, each as
    /// `(i, j)` with `i < j`; none unless [`Self::self_collision`] is on.
    ///
    /// Every pair but two bodies joined by a joint -- see [`Self::joined`].
    /// Those two meet at the joint between them, and a joint is drawn as the two
    /// parts nested into one another -- a servo horn in its servo, an axle in
    /// its bearing -- so they would be in contact everywhere they were built to
    /// turn against each other. That is the one pair the shape of a robot always
    /// puts in contact; any other pair touching is something the robot does,
    /// like a gear turning the one it meshes with.
    ///
    /// Pairs already touching in the pose the robot was built in are *not*
    /// left out, as some engines do: two gears drawn in mesh are touching from
    /// the start, and they are the reason to collide a robot with itself at
    /// all. A pair touching only because its parts were drawn overlapping
    /// holds where it is rather than being pushed apart, since nothing in the
    /// contact solve pushes; it can lock the joints between them.
    pub fn self_collision_pairs(&self) -> impl Iterator<Item = (usize, usize)> + '_ {
        let n = if self.self_collision {
            self.bodies.len()
        } else {
            0
        };
        (0..n)
            .flat_map(move |i| (i + 1..n).map(move |j| (i, j)))
            .filter(|&(i, j)| !self.joined(i, j))
    }

    /// Whether a joint runs directly between bodies `i` and `j`, with `i < j`.
    ///
    /// A closure is a joint like any other, only one the tree could not hold, so
    /// its two bodies count. So does a body and the nearest ancestor it could
    /// touch: a pivot that also slides is exported as two joints, with a link of
    /// no shape and no purpose between them, and the two parts on either side of
    /// it are as nested as those of any other joint.
    fn joined(&self, i: usize, j: usize) -> bool {
        self.closure_pairs.contains(&(i, j))
            || self.parents[i] == j
            || self.parents[j] == i
            || self.nearest_solid_ancestor(i) == j
            || self.nearest_solid_ancestor(j) == i
    }

    /// The first body above `body` with something to collide with. The root's
    /// answer, when nothing above it has, is the root itself.
    fn nearest_solid_ancestor(&self, body: usize) -> usize {
        let mut ancestor = self.parents[body];
        while self.collision_bounds[ancestor].is_none() && self.parents[ancestor] != ancestor {
            ancestor = self.parents[ancestor];
        }
        ancestor
    }

    /// Take hold of one body from outside at world point `point`, replacing
    /// whatever was there. It stays until it is cleared -- see
    /// [`AppliedSpring`].
    ///
    /// `point` is read against the pose the body is in now and kept as the
    /// material point it lands on, so this is called once at the taking hold
    /// and not again; `aim_applied_spring` is what follows a cursor. A `body`
    /// past the end takes hold of nothing rather than panicking, since the
    /// caller is outside the simulation.
    pub fn set_applied_spring(
        &mut self,
        body: usize,
        point: Vector3<Float>,
        target: Vector3<Float>,
        stiffness: Float,
        damping: Float,
        max_force: Float,
    ) {
        let Some(rigid) = self.bodies.get(body) else {
            self.applied_spring = None;
            return;
        };
        let iso = rigid.pose.to_isometry();
        self.applied_spring = Some(AppliedSpring {
            body,
            point: iso.rotation.inverse() * (point - iso.translation.vector),
            target,
            stiffness,
            damping,
            max_force,
        });
    }

    /// Pull whatever is being held towards a different world point. Nothing
    /// held, nothing to aim.
    pub fn aim_applied_spring(&mut self, target: Vector3<Float>) {
        if let Some(applied) = self.applied_spring.as_mut() {
            applied.target = target;
        }
    }

    pub fn clear_applied_spring(&mut self) {
        self.applied_spring = None;
    }

    /// Weld body `body` to the world where it stands, and hold it there until it
    /// is released -- see [`Articulated::fixed_to_world`].
    ///
    /// The pose is not recorded anywhere, because it does not have to be: what
    /// the solve is given is that the body's velocity is zero, and a body that
    /// never moves is still in the pose it was fixed in. A `body` past the end,
    /// or one already fixed, welds nothing rather than panicking, since the
    /// caller is outside the simulation.
    pub fn fix_to_world(&mut self, body: usize) {
        if body < self.bodies.len() && !self.fixed_to_world.contains(&body) {
            self.fixed_to_world.push(body);
        }
    }

    /// Let body `body` go again. A step does not spend a weld, so this is the
    /// only thing that ends one.
    pub fn release_from_world(&mut self, body: usize) {
        self.fixed_to_world.retain(|&fixed| fixed != body);
    }

    pub fn is_fixed_to_world(&self, body: usize) -> bool {
        self.fixed_to_world.contains(&body)
    }

    pub fn add_constraints(&mut self, constraints: Vec<Constraint>) {
        for constraint in constraints.iter() {
            let body = |frame: &str| self.bodies.iter().position(|b| b.inertia.frame == frame);
            if let (Some(i), Some(j)) = (body(constraint.body1_frame()), body(constraint.body2_frame()))
            {
                self.closure_pairs.push((i.min(j), i.max(j)));
            }
        }
        self.constraints.extend(constraints);
    }

    /// What loop closure `constraint` asks of this articulated's velocities: the
    /// rows of `J` in `J v = 0`, and how far along each the closure has already
    /// come apart.
    ///
    /// Only the rows that say something are returned -- see
    /// [`CLOSURE_ROW_TOLERANCE`]. Whatever a dropped row would have held, the
    /// mechanism has no joint that could move it either way.
    ///
    /// The jacobians have to be up to date with the pose.
    pub fn closure_rows(&self, constraint: &Constraint) -> (DMatrix<Float>, DVector<Float>) {
        let body = |frame: &str| {
            self.bodies
                .iter()
                .position(|b| b.inertia.frame == frame)
                .unwrap()
        };
        let i_body1 = body(constraint.body1_frame());
        let i_body2 = body(constraint.body2_frame());

        // Each constrained body's spatial velocity, expressed in world frame,
        // carried into the constraint's frame and then down to the rows it holds
        let H = self.total_jacobian_to_body(i_body1) - self.total_jacobian_to_body(i_body2);
        let frame1 = self.bodies[i_body1].pose.to_isometry() * constraint.iso_to_body1();
        let frame2 = self.bodies[i_body2].pose.to_isometry() * constraint.iso_to_body2();
        let X = spatial_vector_transform_multiplier(&frame1.inverse());
        let C = constraint.constraint_matrix();
        let J = &C * X * H;

        // The same two motions as a displacement rather than a velocity, in the
        // same frame and with the same sign: body 1's point less body 2's, and
        // how far body 1's axis has tipped from body 2's.
        let axis = constraint.axis().into_inner();
        let axis2 = frame1.rotation.inverse() * frame2.rotation * axis;
        let tilt = axis2.cross(&axis);
        let gap = frame1
            .rotation
            .inverse_transform_vector(&(frame1.translation.vector - frame2.translation.vector));
        let error = &C * vector![tilt.x, tilt.y, tilt.z, gap.x, gap.y, gap.z];

        let saying: Vec<usize> = (0..J.nrows())
            .filter(|&row| J.row(row).iter().any(|e| e.abs() > CLOSURE_ROW_TOLERANCE))
            .collect();
        (
            J.select_rows(saying.iter()),
            DVector::from_iterator(saying.len(), saying.iter().map(|&row| error[row])),
        )
    }

    /// Close whatever the velocities have let its loop closures come apart.
    ///
    /// The solve holds a closure's relative velocity at zero, and that only
    /// holds the closure to first order: a pin swung around an arc by straight
    /// steps ends each one a little off the arc, and nothing brings it back. So
    /// the poses are moved, here, after the velocities are done with. Moving
    /// them rather than asking the next solve for a velocity that closes the
    /// gap is what keeps this out of the dynamics: no velocity is changed, so no
    /// energy goes in, and the contact rows that the velocity answers to are left
    /// alone.
    ///
    /// The displacement is the one that closes the error at the least kinetic
    /// metric, `dq^T M dq`, which puts it on what is light -- a linkage gives way
    /// before the servo with a rotor behind it does. Bodies welded to the world
    /// are held out of it, or a weld would creep every time the loop was
    /// corrected.
    pub fn correct_closure_drift(&mut self) {
        if self.constraints.is_empty() {
            return;
        }
        self.update_jacobians();
        let closures: Vec<(DMatrix<Float>, DVector<Float>)> = self
            .constraints
            .iter()
            .map(|constraint| self.closure_rows(constraint))
            .collect();
        let furthest = closures
            .iter()
            .flat_map(|(_, error)| error.iter())
            .fold(0., |furthest: Float, e| furthest.max(e.abs()));
        if furthest < CLOSURE_ERROR_TOLERANCE {
            return;
        }

        let mut rows: Vec<Matrix1xX<Float>> = vec![];
        let mut asked: Vec<Float> = vec![];
        for (J, error) in closures.iter() {
            for row in 0..J.nrows() {
                rows.push(J.row(row).into_owned());
                asked.push(-CLOSURE_CORRECTION * error[row]);
            }
        }
        for &body in self.fixed_to_world.iter() {
            let H = self.total_jacobian_to_body(body);
            for row in 0..6 {
                rows.push(H.row(row).into_owned());
                asked.push(0.);
            }
        }

        // With M = L L^T and dq = L^-T y, `A dq = asked` at the least dq^T M dq
        // is `A L^-T y = asked` at the least y^T y: which is what an SVD solve
        // gives, and leaves any row repeated by another to the cut-off.
        let A = DMatrix::from_rows(&rows);
        let Some(cholesky) = self.mass_matrix.clone().cholesky() else {
            return;
        };
        let L = cholesky.l();
        let Some(scaled) = L.solve_lower_triangular(&A.transpose()) else {
            return;
        };
        let svd = scaled.transpose().svd(true, true);
        let cutoff = CLOSURE_SINGULAR_VALUE * svd.singular_values.max();
        let Ok(y) = svd.solve(&DVector::from_vec(asked), cutoff) else {
            return;
        };
        let Some(dq) = L.tr_solve_lower_triangular(&y) else {
            return;
        };

        // `integrate` is the one place that knows how each joint moves, but it
        // also writes the velocity it is handed, so that is put back
        let v = self.v();
        self.integrate(dq, 1.);
        self.integrate(v, 0.);
    }

    pub fn add_relative_range_constraints(&mut self, constraints: Vec<RelativeRangeConstraint>) {
        self.relative_range_constraints.extend(constraints);
    }

    pub fn add_range_constraints(&mut self, constraints: Vec<RangeConstraint>) {
        self.range_constraints.extend(constraints);
    }

    fn update_body_states(&mut self) {
        // Note: assuming joint iso are up-to-date

        // update body poses
        for (i, joint) in self.joints.iter().enumerate() {
            let parent = self.parents[i];
            assert!(parent <= i); // parents must come before children
            let joint_iso = joint.transform().iso;
            let body_iso = if parent == i {
                // parent is world
                joint_iso
            } else {
                self.bodies[parent].pose.to_isometry() * joint_iso
            };
            self.bodies[i].pose = Pose {
                rotation: body_iso.rotation,
                translation: body_iso.translation.vector,
            }
        }

        // Note: assuming joint twist are up-to-date

        // update body twists
        for (i, joint) in self.joints.iter().enumerate() {
            let parent = self.parents[i];
            let pose = self.bodies[i].pose;
            let joint_twist = joint.twist().transform(&pose);
            let body_twist = if parent == i {
                // parent is world
                joint_twist
            } else {
                self.bodies[parent].twist + joint_twist
            };
            self.bodies[i].twist = body_twist
        }
    }

    /// The velocities a step ahead if nothing touched it or held it.
    ///
    /// [`Articulated::update_jacobians`] and [`Articulated::update_mass_matrix`]
    /// have to have been called since the pose last changed.
    pub fn free_velocity(
        &self,
        dt: Float,
        tau: DVector<Float>,
        gravity_enabled: bool,
    ) -> DVector<Float> {
        // Compute dynamics bias c(q, v)
        // First, compute bias accelerations, i.e. acceleration of each body when no external force,  and no joint acceleration
        let mut bias_accels: Vec<SpatialVector> = vec![];
        for (i, joint) in self.joints.iter().enumerate() {
            let parent = self.parents[i];
            let pose = self.bodies[i].pose;
            let joint_twist = joint.twist().transform(&pose);
            let body_twist = self.bodies[i].twist;
            let coriolis_accel = spatial_motion_cross(&body_twist, &joint_twist);
            let bias_accel = if parent == i {
                // add inv gravity accel to base to simulate gravity force
                if gravity_enabled {
                    SpatialVector::linear(vector![0., 0., GRAVITY]) + coriolis_accel
                } else {
                    coriolis_accel
                }
            } else {
                bias_accels[parent] + coriolis_accel
            };
            bias_accels.push(bias_accel);
        }

        // Compute the required wrench on each body to achieve the bias accelerations, through Newton-Euler equation
        // ref: equation (5.9) in Featherstone
        let mut wrenches: Vec<SpatialVector> = vec![];
        for (body, I, accel) in izip!(&self.bodies, &self.world_inertias, &bias_accels) {
            let v = body.twist;

            let Ia = I.mul(accel);
            let Iv = I.mul(&v);
            let vIv = spatial_force_cross(&v, &Iv);

            wrenches.push(Ia + vIv);
        }

        // Update the wrenches to be wrenches exerted by each joint on the body
        for i in (0..self.joints.len()).rev() {
            let parent = self.parents[i];
            let wrench = wrenches[i];
            if parent != i {
                // parent not world
                wrenches[parent] = wrenches[parent] + wrench;
            }
        }

        // Compute the torques exerted by each joint
        let mut c = DVector::zeros(self.motion_subspaces.len()); // dynamics bias
        let mut subspaces = self.motion_subspaces.iter().enumerate();
        for (joint, wrench) in izip!(&self.joints, &wrenches) {
            for (k, S) in subspaces.by_ref().take(joint.dof()) {
                c[k] = S.angular.dot(&wrench.angular) + S.linear.dot(&wrench.linear);
            }
        }

        // Solve for velocity
        let total_tau = tau + self.applied_generalized_force(dt) - c;
        let mass_matrix = self.mass_matrix.clone();
        let vdot = mass_matrix.cholesky().unwrap().solve(&total_tau);

        self.v() + vdot * dt
    }

    /// What `applied_spring` amounts to at the joints, zero if there is none.
    ///
    /// The force is the spring's, worked out here rather than passed in: the
    /// held point is carried into the world by the pose the body is in *this
    /// step*, the stretch is from there to where the hand is pulling, and the
    /// damping is against the velocity that point has -- which is the whole
    /// reason this lives in the solve, see [`AppliedSpring`]. The cap is on the
    /// two of them together, so the damping half can hold the body back as hard
    /// as the spring half can pull it.
    ///
    /// A force f acting at world point p is then the wrench (p x f, f) about the
    /// world origin -- the same construction contact.rs makes for a contact
    /// force -- and the body's own Jacobian carries it back to the joints as
    /// J^T w, which is where a generalized force belongs. Only the bodies
    /// between the world and the one pushed have a row that is not zero, since
    /// that is all `total_jacobian_to_body` fills in.
    ///
    /// The damping is also bounded here, and by the step: a damper of
    /// coefficient c takes c*v*dt of momentum out of a body that has m*v, so
    /// past c = m/dt it removes more than is there and the next step gets it
    /// back with the sign flipped -- which is not damping but a pump, and the
    /// lighter the body the sooner it starts. The quarter is margin for the
    /// hand being off the centre of mass, where the mass a push at a point sees
    /// is a fraction of the body's own.
    ///
    /// A `body` past the end is ignored rather than a panic: it can only come
    /// from outside the simulation, and dropping a force is a better answer
    /// there than taking the caller down with it.
    fn applied_generalized_force(&self, dt: Float) -> DVector<Float> {
        let Some(applied) = self.applied_spring.as_ref() else {
            return DVector::zeros(self.dof());
        };
        if applied.body >= self.bodies.len() {
            return DVector::zeros(self.dof());
        }

        let rigid = &self.bodies[applied.body];
        let iso = rigid.pose.to_isometry();
        let p = iso.rotation * applied.point + iso.translation.vector;
        let v = spatial_to_linear_velocity(&rigid.twist, &p);
        let damping = applied.damping.min(rigid.inertia.mass / (4. * dt));
        let mut f = (applied.target - p) * applied.stiffness - v * damping;
        let magnitude = f.norm();
        if magnitude > applied.max_force {
            f *= applied.max_force / magnitude;
        }

        let torque = p.cross(&f);
        let wrench = vector![torque[0], torque[1], torque[2], f[0], f[1], f[2]];
        self.total_jacobian_to_body(applied.body).transpose() * wrench
    }

    /// Work out the mass matrix at the pose it is in, by the composite rigid
    /// body algorithm. [`Articulated::update_jacobians`] has to have been called
    /// since the pose last changed.
    pub fn update_mass_matrix(&mut self) {
        self.world_inertias.clear();
        self.world_inertias
            .extend(self.bodies.iter().map(WorldInertia::of));
        // The inertia of everything past each joint
        let mut composites = self.world_inertias.clone();
        for i in (0..self.bodies.len()).rev() {
            let parent = self.parents[i];
            if parent != i {
                // not root body
                let inertia = composites[i];
                composites[parent].add(&inertia);
            }
        }

        let offsets = self.offsets();
        let columns = |joint: usize| offsets[joint]..offsets[joint] + self.joints[joint].dof();
        let subspaces = &self.motion_subspaces;
        let dof = self.dof();
        if self.mass_matrix.nrows() == dof {
            self.mass_matrix.fill(0.);
        } else {
            self.mass_matrix = DMatrix::zeros(dof, dof);
        }
        let M = &mut self.mass_matrix;
        for i in 0..self.joints.len() {
            for a in columns(i) {
                // The momentum of what is past joint i, moving at unit velocity a
                let F = composites[i].mul(&subspaces[a]);
                let along = |S: &SpatialVector| {
                    F.angular.dot(&S.angular) + F.linear.dot(&S.linear)
                };
                for b in columns(i) {
                    M[(a, b)] = along(&subspaces[b]);
                }
                let mut j = i;
                while self.parents[j] != j {
                    j = self.parents[j];
                    for b in columns(j) {
                        let coupling = along(&subspaces[b]);
                        M[(a, b)] = coupling;
                        M[(b, a)] = coupling;
                    }
                }
            }

            // A drivetrain's reflected rotor inertia accelerates with its own
            // joint alone, so it couples to nothing else and only adds to that
            // joint's diagonal. Armature is single-dof, hence the lone entry.
            // A fixed joint has no row at all.
            if self.joints[i].dof() > 0 {
                M[(offsets[i], offsets[i])] += self.joints[i].armature();
            }
        }
    }

    /// Compute the body twists in world frame, at the given joint velocities
    pub fn body_twists_at(&self, v: &DVector<Float>) -> Vec<SpatialVector> {
        let mut iv = 0;
        let mut body_twists = vec![];
        for (i, joint) in self.joints.iter().enumerate() {
            let parent = self.parents[i];
            let pose = self.bodies[i].pose;
            // What `Joint::twist` gives with the joint's velocity set to its
            // share of `v`, worked out in place: cloning the joint to set it
            // copied its frames' names, two strings per joint per call.
            let twist = match joint {
                Joint::FixedJoint(_) => SpatialVector::zero(),
                Joint::RevoluteJoint(j) => SpatialVector::angular(j.axis.scale(v[iv])),
                Joint::PrismaticJoint(j) => SpatialVector::linear(j.axis.scale(v[iv])),
                Joint::FloatingJoint(_) => SpatialVector::new(
                    vector![v[iv], v[iv + 1], v[iv + 2]],
                    vector![v[iv + 3], v[iv + 4], v[iv + 5]],
                ),
            };
            let joint_twist = twist.transform(&pose);
            let body_twist = if parent == i {
                joint_twist
            } else {
                body_twists[parent] + joint_twist
            };
            body_twists.push(body_twist);
            iv += joint.dof();
        }
        body_twists
    }

    /// Compute the current body twists in world frame
    pub fn body_twists(&self) -> Vec<SpatialVector> {
        self.bodies.iter().map(|b| b.twist).collect()
    }

    /// Total degrees of freedom
    pub fn dof(&self) -> usize {
        self.joints.iter().map(|j| j.dof()).sum()
    }

    /// Offset index of each joint
    pub fn offsets(&self) -> Vec<usize> {
        let mut offset = 0;
        let mut offsets = vec![];
        for joint in self.joints.iter() {
            offsets.push(offset);
            offset += joint.dof();
        }
        offsets
    }

    /// Velocity vector of the system
    pub fn v(&self) -> DVector<Float> {
        let mut v = vec![];
        for joint in self.joints.iter() {
            v.extend(joint.v().iter());
        }
        DVector::from_vec(v)
    }

    /// position vector of the system
    pub fn q(&self) -> DVector<Float> {
        let mut q = vec![];
        for joint in self.joints.iter() {
            q.extend(joint.q().iter());
        }
        DVector::from_vec(q)
    }

    /// i-th joint's q vector
    pub fn joint_q(&self, i: usize) -> DVector<Float> {
        self.joints[i].q()
    }

    pub fn mass(&self) -> Float {
        self.bodies.iter().map(|b| b.inertia.mass).sum()
    }

    /// Update joint velocities, and integrate joint positions through dt
    pub fn integrate(&mut self, v: DVector<Float>, dt: Float) {
        let mut i = 0;
        for joint in self.joints.iter_mut() {
            match joint {
                Joint::FixedJoint(_) => {}
                Joint::RevoluteJoint(j) => {
                    j.v = v[i];
                    j.set_q(j.get_q() + j.v * dt);
                }
                Joint::PrismaticJoint(j) => {
                    j.v = v[i];
                    j.set_q(j.get_q() + j.v * dt);
                }
                Joint::FloatingJoint(j) => {
                    j.v = SpatialVector::new(
                        vector![v[i], v[i + 1], v[i + 2]],
                        vector![v[i + 3], v[i + 4], v[i + 5]],
                    );
                    let quaternion_dot = quaternion_derivative(&j.get_q().rotation, &j.v.angular);
                    let translation_dot = j.get_q().rotation * j.v.linear;
                    let new_q = Pose {
                        translation: j.get_q().translation + translation_dot * dt,
                        rotation: UnitQuaternion::from_quaternion(
                            j.get_q().rotation.quaternion() + quaternion_dot * dt,
                        ),
                    };
                    j.set_q(new_q);
                }
            }

            let dof = joint.dof();
            i += dof;
        }

        self.update_body_states();
    }

    /// Work out what each joint's velocity does to the bodies past it, at the
    /// pose they are in
    pub fn update_jacobians(&mut self) {
        self.motion_subspaces.clear();
        for (joint, body) in izip!(&self.joints, &self.bodies) {
            let R = body.pose.rotation.to_rotation_matrix();
            let p = body.pose.translation;
            let mut add = |angular: Vector3<Float>, linear: Vector3<Float>| {
                let angular = R * angular;
                let linear = R * linear + p.cross(&angular);
                self.motion_subspaces
                    .push(SpatialVector::new(angular, linear));
            };
            match joint {
                Joint::FixedJoint(_) => {}
                Joint::RevoluteJoint(j) => add(*j.axis, Vector3::zeros()),
                Joint::PrismaticJoint(j) => add(Vector3::zeros(), *j.axis),
                Joint::FloatingJoint(_) => {
                    for k in 0..3 {
                        add(Vector3::ith(k, 1.), Vector3::zeros());
                    }
                    for k in 0..3 {
                        add(Vector3::zeros(), Vector3::ith(k, 1.));
                    }
                }
            }
        }
    }

    /// Jacobian from total v to the total spatial twist of ith body, expressed in world frame
    pub fn total_jacobian_to_body(&self, i: usize) -> Matrix6xX<Float> {
        let offsets = self.offsets();
        let mut H = Matrix6xX::zeros(self.motion_subspaces.len());
        let mut fill = |joint: usize| {
            for k in offsets[joint]..offsets[joint] + self.joints[joint].dof() {
                let S = &self.motion_subspaces[k];
                H.fixed_view_mut::<3, 1>(0, k).copy_from(&S.angular);
                H.fixed_view_mut::<3, 1>(3, k).copy_from(&S.linear);
            }
        };
        fill(i);
        let mut parent = i;
        while self.parents[parent] != parent {
            parent = self.parents[parent];
            fill(parent);
        }
        H
    }

    pub fn step(&mut self, dt: Float) {
        self.update_jacobians();
        self.update_mass_matrix();

        let gravity_enabled = true;
        let v = self.free_velocity(dt, DVector::zeros(self.dof()), gravity_enabled);
        self.integrate(v, dt);
    }

    pub fn set_joint_v(&mut self, i: usize, v: JointVelocity) {
        match &mut self.joints[i] {
            Joint::FixedJoint(_) => panic!("can't set fixed joint v"),
            Joint::RevoluteJoint(j) => j.v = v.float(),
            Joint::PrismaticJoint(j) => j.v = v.float(),
            Joint::FloatingJoint(j) => j.v = *v.spatial(),
        }
        self.update_body_states();
    }

    pub fn set_joint_q(&mut self, i: usize, q: JointPosition) {
        match &mut self.joints[i] {
            Joint::FixedJoint(_) => panic!("can't set fixed joint v"),
            Joint::RevoluteJoint(j) => j.set_q(q.float()),
            Joint::PrismaticJoint(j) => j.set_q(q.float()),
            Joint::FloatingJoint(j) => j.set_q(*q.pose()),
        }
        self.update_body_states();
    }

    /// Reset all joints to default state
    pub fn reset(&mut self) {
        for joint in self.joints.iter_mut() {
            joint.reset();
        }
    }

    pub fn potential_energy(&self) -> Float {
        self.bodies.iter().map(|b| b.potential_energy()).sum()
    }

    pub fn kinetic_energy(&self) -> Float {
        self.bodies.iter().map(|b| b.kinetic_energy()).sum()
    }

    pub fn total_energy(&self) -> Float {
        self.potential_energy() + self.kinetic_energy()
    }
}

#[cfg(test)]
mod articulated_tests {
    use na::{vector, UnitQuaternion, Vector3};

    use crate::{
        assert_close, assert_vec_close,
        collision::halfspace::HalfSpace,
        hybrid::{articulated::Articulated, collision::CONTACT_TOLERANCE, rigid::Rigid},
        joint::{Joint, JointPosition, JointVelocity},
        spatial::{pose::Pose, transform::Transform3D},
        types::Float,
        GRAVITY, PI, WORLD_FRAME,
    };

    /// The box around a body only rules it out of the ground when every part
    /// of it is clear: resting, tipped onto an edge, or carrying a collider put
    /// on after the build, it is looked at collider by collider.
    #[test]
    fn a_body_is_ruled_out_of_the_ground_only_when_all_of_it_is_clear() {
        let ground = HalfSpace::new(Vector3::z_axis(), 0.);
        let w = 0.1;
        let block = |height: Float| Articulated::new_cube_at("block", 1., w, &vector![0., 0., height]);

        // Resting on its face, it touches; a millimetre up, it is clear
        assert!(!block(w / 2.).clears_halfspace(0, &ground));
        assert!(block(w / 2. + 1e-3).clears_halfspace(0, &ground));

        // Turned onto an edge where it stands -- the floating joint's pose is
        // on top of where `new_cube_at` put it -- its edge is in the ground
        let mut tipped = block(w / 2. + 1e-3);
        tipped.set_joint_q(
            0,
            JointPosition::Pose(Pose {
                rotation: UnitQuaternion::from_euler_angles(PI / 4., 0., 0.),
                translation: Vector3::zeros(),
            }),
        );
        assert!(!tipped.clears_halfspace(0, &ground));

        // A sphere hung below it after the build is not in the box, so the
        // box is not trusted to speak for it
        let mut grown = block(w / 2. + 1e-3);
        grown.bodies[0].add_collision_sphere_at(&vector![0., 0., -w], w / 4.);
        assert!(!grown.clears_halfspace(0, &ground));
    }

    /// A collider is paired with what is near it, not with everything its body
    /// carries, wherever the two bodies stand and however one is turned; and a
    /// body grown since its tree was taken has all of it looked at.
    #[test]
    fn colliders_are_paired_only_with_what_is_near_them() {
        // A row of small spheres a metre apart, as a chassis is a spread of parts
        let mut wide = Rigid::new_sphere(1., 0.01, "wide");
        for x in 1..20 {
            wide.add_collision_sphere_at(&vector![x as Float, 0., 0.], 0.01);
        }
        // Two spheres a body's own 2 m apart along its y, which a quarter turn
        // about z lays along the world's -x
        let mut near = Rigid::new_sphere(1., 0.01, "near");
        near.add_collision_sphere_at(&vector![0., 2., 0.], 0.01);
        let quarter_turn = na::Isometry3::from_parts(
            vector![7., 0., 0.].into(),
            UnitQuaternion::from_euler_angles(0., 0., PI / 2.),
        );
        let bodies = vec![wide, near];
        let joints = vec![
            Joint::new_fixed(Transform3D::move_x("wide", WORLD_FRAME, 0.)),
            Joint::new_fixed(Transform3D::new("near", WORLD_FRAME, &quarter_turn)),
        ];
        let mut articulated = Articulated::new(bodies, joints);

        // Sphere 7 under its origin, sphere 5 under the one at its y = 2
        assert_eq!(
            articulated.collider_pairs(0, &articulated, 1),
            vec![(5, 1), (7, 0)]
        );
        assert_eq!(
            articulated.collider_pairs(1, &articulated, 0),
            vec![(0, 7), (1, 5)]
        );

        // Moved a millimetre further than the margin, sphere by sphere: none
        let apart = Rigid::new_sphere(1., 0.01, "apart");
        let far = Articulated::new(
            vec![apart],
            vec![Joint::new_fixed(Transform3D::move_xyz(
                "apart",
                WORLD_FRAME,
                7.,
                0.02 + 2. * CONTACT_TOLERANCE + 1e-3,
                0.,
            ))],
        );
        assert!(articulated.collider_pairs(0, &far, 0).is_empty());

        // A collider put on after the build is not in the tree, so the tree is
        // not trusted to speak for the body
        articulated.bodies[1].add_collision_sphere_at(&vector![0., 0., 50.], 0.01);
        assert_eq!(articulated.collider_pairs(0, &articulated, 1).len(), 20 * 3);
    }

    #[test]
    fn cart() {
        // Arrange
        let bodies = vec![Rigid::new_cuboid_at(
            &vector![0., 0., 0.],
            1.,
            1.,
            0.1,
            0.1,
            "cart",
        )];
        let cart_to_world = Transform3D::identity("cart", WORLD_FRAME);
        let joints = vec![Joint::new_prismatic(cart_to_world, Vector3::x_axis())];
        let mut state = Articulated::new(bodies, joints);
        let v = 1.0;
        state.set_joint_v(0, JointVelocity::Float(v));

        // Act
        let final_time = 2.0;
        let dt = 1e-3;
        let num_steps = (final_time / dt) as usize;
        for _s in 0..num_steps {
            state.step(dt);
        }

        // Assert
        assert_vec_close!(state.v(), vec![v], 1e-3);
        assert_vec_close!(state.q(), vec![final_time * v], 1e-3);
    }

    #[test]
    fn pendulum() {
        // Arrange
        let l = 1.0;
        let bodies = vec![Rigid::new_sphere_at(
            &vector![l, 0., 0.],
            1.,
            1.,
            "pendulum",
        )];
        let sphere_to_world = Transform3D::identity("pendulum", WORLD_FRAME);
        let joints = vec![Joint::new_revolute(sphere_to_world, Vector3::y_axis())];
        let mut state = Articulated::new(bodies, joints);
        let total_energy = state.total_energy();

        // Act
        let mut max_angle = 0.;
        let final_time = 2.0;
        let dt = 1e-3;
        let num_steps = (final_time / dt) as usize;
        for _s in 0..num_steps {
            state.step(dt);
            let angle = state.q()[0];
            if angle > max_angle {
                max_angle = angle;
            }
        }

        // Assert
        assert_close!(max_angle, PI, 1e-3);
        assert_close!(total_energy, state.total_energy(), 1e-2);
    }

    #[test]
    fn double_pendulum() {
        // Arrange
        let l = 1.0;
        let r = 0.1;
        let bodies = vec![
            Rigid::new_sphere_at(&vector![l, 0., 0.], 1.0, r, "pendulum"),
            Rigid::new_sphere_at(&vector![l, 0., 0.], 1.0, r, "pendulum2"),
        ];
        let pendulum_to_world = Transform3D::identity("pendulum", WORLD_FRAME);
        let pendulum2_to_pendulum = Transform3D::move_x("pendulum2", "pendulum", l);
        let joints = vec![
            Joint::new_revolute(pendulum_to_world, Vector3::y_axis()),
            Joint::new_revolute(pendulum2_to_pendulum, Vector3::y_axis()),
        ];
        let mut state = Articulated::new(bodies, joints);
        let total_energy = state.total_energy();

        // Act
        let final_time = 2.0;
        let dt = 1e-3;
        let num_steps = (final_time / dt) as usize;
        for _s in 0..num_steps {
            state.step(dt);
        }

        // Assert
        assert_close!(total_energy, state.total_energy(), 1e-1);
    }

    /// A spring on the centre of mass, along the one axis a cart can move on,
    /// takes it to where it was asked for and leaves it there.
    #[test]
    fn an_applied_spring_pulls_a_body_to_where_it_is_asked_for() {
        // Arrange
        let m = 1.0;
        let bodies = vec![Rigid::new_cuboid_at(
            &vector![0., 0., 0.],
            m,
            1.,
            0.1,
            0.1,
            "cart",
        )];
        let cart_to_world = Transform3D::identity("cart", WORLD_FRAME);
        let joints = vec![Joint::new_prismatic(cart_to_world, Vector3::x_axis())];
        let mut state = Articulated::new(bodies, joints);

        // Act
        let x = 0.05;
        state.set_applied_spring(0, vector![0., 0., 0.], vector![x, 0., 0.], 200., 8., 20.);
        let final_time = 5.0;
        let dt = 1e-3;
        let num_steps = (final_time / dt) as usize;
        for _s in 0..num_steps {
            state.step(dt);
        }

        // Assert
        assert_vec_close!(state.q(), vec![x], 1e-3);
        assert_vec_close!(state.v(), vec![0.], 1e-3);
    }

    /// The lever arm is the half that is easy to get wrong, and the cheapest
    /// way to pin it is to cancel gravity with it: a force of m*g straight up
    /// at the bob is the same wrench gravity puts there and the opposite sign,
    /// so a pendulum that would otherwise swing to PI does not move at all.
    /// Get `point x force` backwards and it swings twice as fast instead.
    ///
    /// A spring of stiffness k asked for the bob m*g/k above where it already
    /// is pulls with exactly that force for as long as the bob does not move --
    /// which, if the cancellation holds, it does not.
    #[test]
    fn an_applied_spring_at_a_point_cancels_gravity_there() {
        // Arrange
        let l = 1.0;
        let m = 1.0;
        let bodies = vec![Rigid::new_sphere_at(&vector![l, 0., 0.], m, 1., "pendulum")];
        let sphere_to_world = Transform3D::identity("pendulum", WORLD_FRAME);
        let joints = vec![Joint::new_revolute(sphere_to_world, Vector3::y_axis())];
        let mut state = Articulated::new(bodies, joints);

        // Act
        let k = 100.;
        state.set_applied_spring(
            0,
            vector![l, 0., 0.],
            vector![l, 0., m * GRAVITY / k],
            k,
            0.,
            100.,
        );
        let final_time = 2.0;
        let dt = 1e-3;
        let num_steps = (final_time / dt) as usize;
        for _s in 0..num_steps {
            state.step(dt);
        }

        // Assert
        assert_vec_close!(state.q(), vec![0.], 1e-6);
        assert_vec_close!(state.v(), vec![0.], 1e-6);

        // And it is the spring doing that, not the joint standing still on its
        // own: taken away, the pendulum swings as `pendulum` above says it does.
        state.clear_applied_spring();
        let mut max_angle = 0.;
        for _s in 0..num_steps {
            state.step(dt);
            if state.q()[0] > max_angle {
                max_angle = state.q()[0];
            }
        }
        assert_close!(max_angle, PI, 1e-3);
    }

    /// A 20 g printed part held by one corner -- a dropped object being nudged
    /// -- settles where the hand asks for it instead of spinning up.
    ///
    /// The arrangement is the browser's: the hand is taken hold of and aimed
    /// from up in the page, and the solve steps sixty times per animation frame
    /// underneath it. That is why neither end of the spring can be the caller's
    /// to work out. Against a sixty-step-old point and velocity it pumps energy
    /// in rather than taking it out, and the part reaches a NaN mass matrix
    /// within a second of being touched (roadmap#10).
    #[test]
    fn a_light_body_held_by_a_corner_does_not_spin_up() {
        // Arrange
        let m = 0.02;
        let w = 0.05;
        let corner = vector![w / 2., w / 2., 0.];
        let mut state = Articulated::new_cube_at("block", m, w, &vector![0., 0., 0.5]);
        let held = |state: &Articulated| {
            let iso = state.bodies[0].pose.to_isometry();
            iso.rotation * corner + iso.translation.vector
        };
        let target = held(&state) + vector![0.05, 0., 0.];

        // Act -- the gains and the cap are the page's own, from www/src/nudge.ts
        let dt = 1. / 3600.;
        state.set_applied_spring(0, held(&state), target, 200., 8., 20.);
        let mut fastest: Float = 0.;
        for _frame in 0..120 {
            for _substep in 0..60 {
                state.step(dt);
            }
            fastest = fastest.max(state.bodies[0].twist.angular.norm());
        }

        // Assert - the hand has the corner where it asked for it, to a millimetre
        assert_vec_close!(held(&state), target, 5e-3);
        // Assert - and the part is turning no faster than the swing of a thing
        // hanging by a corner, rather than winding up without limit. It does
        // swing: a rotation about the point being held moves that point not at
        // all, so there is nothing for the damping to take the energy out
        // through, exactly as with a real hand pinching one corner.
        assert!(fastest < 40., "wound up to {} rad/s", fastest);
    }
}
