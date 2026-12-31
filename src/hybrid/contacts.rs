//! Finding a step's contacts: every pass over the scene's colliders, and the
//! row each contact puts to the velocity solve.

use std::{collections::HashMap, ops::Range};

use itertools::izip;
use na::{Isometry3, Matrix3, Matrix3xX, Matrix6xX, Point3, UnitVector3, Vector3};

use super::{
    articulated::Articulated,
    collision::{
        cuboid_cuboid_collide, cuboid_point_collide, lens, mesh_cuboid_collide,
        mesh_halfspace_collide, mesh_mesh_collide_cached, mesh_point_collide, mesh_sphere_collide,
        sphere_cuboid_collide, Aabb, Contact, MeshPairCache, CONTACT_TOLERANCE, MESH_CONTACT_SLOP,
    },
    deformable::deformable_deformable_ccd,
    rigid::{rigid_cloth_ccd, rigid_deformable_cd, Rigid},
    static_body::StaticCuboid,
    velocity::{FreeVelocities, VelocityLayout},
    visual::{sphere_collide, CuboidGeometry, Visual},
    Hybrid,
};
use crate::{
    collision::halfspace::HalfSpace,
    spatial::spatial_vector::SpatialVector,
    types::Float,
    util::{
        contact_frame_multiplier, spatial_to_linear_velocity, spatial_to_linear_velocity_multiplier,
    },
};

/// A contact as the velocity solve takes it.
///
/// What the coefficient of friction does is the solve's to decide, and depends
/// on [`ContactModel`](super::ContactModel).
pub(super) struct ContactRow {
    /// From the stacked velocity to the contact's own frame: normal, then the
    /// two tangentials
    pub J: Matrix3xX<Float>,
    /// Coefficient of friction
    pub mu: Float,
    /// How far it may close this step -- see [`Contact::gap`]
    pub gap: Float,
}

/// A contact with something made of nodes: where, its normal, and how much of
/// it each node carries
type NodeContact = (Vector3<Float>, UnitVector3<Float>, Vec<(usize, Float)>);

/// From a body's spatial velocity -- `H` maps some velocities to it -- to the
/// velocity of its material point at `contact`, in the contact's frame `C`.
fn point_jacobian(
    C: &Matrix3<Float>,
    point: &Vector3<Float>,
    H: &Matrix6xX<Float>,
) -> Matrix3xX<Float> {
    C * spatial_to_linear_velocity_multiplier(point) * H
}

/// Every contact `collide` finds with one of `rigid`'s colliders, given the
/// collider, where it is in the world, and where its origin is; each with the
/// collider's own coefficient of friction, if it has one.
fn collider_contacts<I: IntoIterator<Item = Contact>>(
    rigid: &Rigid,
    mut collide: impl FnMut(&Visual, &Isometry3<Float>, &Vector3<Float>) -> I,
) -> Vec<(Contact, Option<Float>)> {
    let mut contacts = vec![];
    for (collider, iso_collider_to_body, _color, mu, collidable) in rigid.visual.iter() {
        if !collidable {
            continue;
        }
        let iso = rigid.pose.to_isometry() * iso_collider_to_body;
        let found = collide(collider, &iso, &iso.translation.vector);
        contacts.extend(found.into_iter().map(|contact| (contact, *mu)));
    }
    contacts
}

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

/// A sphere around everything a body collides with -- its centre and radius, see
/// `Articulated::world_collision_sphere` -- if it has one to go by.
struct Reach(Option<(Vector3<Float>, Float)>);

impl Reach {
    /// Whether the body could be in contact with a cuboid placed at `iso`.
    ///
    /// A furnished room is dozens of cuboids, and a robot in it is near one or
    /// two of them. Only ever rules contacts out: the sphere is grown by twice
    /// the contact tolerance, which is far more than rounding, so whatever a
    /// collider would report is still looked for.
    fn meets_cuboid(&self, iso: &Isometry3<Float>, geometry: &CuboidGeometry) -> bool {
        let Some((center, radius)) = &self.0 else {
            return true;
        };
        let reach = radius + 2. * CONTACT_TOLERANCE;
        let half = geometry.half_extents();
        // First by the sphere around the cuboid, which most are ruled out by:
        // |d| > reach + |half|, without the root, as (a + b)^2 <= 2 (a^2 + b^2)
        let apart = (center - iso.translation.vector).norm_squared();
        if apart > 2. * (reach * reach + half.norm_squared()) {
            return false;
        }
        // Then by how far the centre is from the cuboid itself
        let local = iso.inverse_transform_point(&Point3::from(*center)).coords;
        let outside = (local.abs() - half).sup(&Vector3::zeros());
        outside.norm_squared() <= reach * reach
    }
}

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

/// The contacts of one collider with a halfspace.
fn halfspace_contacts(
    halfspace: &HalfSpace,
    collider: &Visual,
    iso: &Isometry3<Float>,
    position: &Vector3<Float>,
) -> Vec<Contact> {
    let n = halfspace.normal;
    match collider {
        Visual::Point(_point) => halfspace
            .has_inside(position)
            .then(|| Contact::new(*position, n))
            .into_iter()
            .collect(),
        Visual::Sphere(sphere) => halfspace
            .intersect_sphere(position, sphere.r)
            .map(|cp| Contact::new(cp, n))
            .into_iter()
            .collect(),
        Visual::Cuboid(cuboid) => cuboid
            .points(iso)
            .into_iter()
            .filter(|point| halfspace.has_inside(point))
            .map(|point| Contact::new(point, n))
            .collect(),
        Visual::RigidMesh(mesh) => mesh_halfspace_collide(mesh, iso, halfspace),
    }
}

impl Hybrid {
    /// Every contact of the step, in the scene as it stands.
    pub(super) fn find_contacts(
        &mut self,
        dt: Float,
        layout: &VelocityLayout,
        free: &FreeVelocities,
    ) -> Vec<ContactRow> {
        let mut rows = vec![];
        self.halfspace_deformable_contacts(layout, &mut rows);
        self.halfspace_articulated_contacts(layout, &mut rows);
        self.articulated_articulated_contacts(dt, layout, free, &mut rows);
        self.static_articulated_contacts(layout, &mut rows);
        self.articulated_deformable_contacts(dt, layout, free, &mut rows);
        self.articulated_cloth_contacts(dt, layout, free, &mut rows);
        self.deformable_deformable_contacts(dt, layout, free, &mut rows);
        rows
    }

    fn halfspace_deformable_contacts(&self, layout: &VelocityLayout, rows: &mut Vec<ContactRow>) {
        for halfspace in self.halfspaces.iter() {
            for (deformable, columns) in izip!(&self.deformables, &layout.deformables) {
                for (i_node, node) in deformable.get_positions().iter().enumerate() {
                    if halfspace.has_inside(node) {
                        let mut J = Matrix3xX::zeros(layout.total);
                        J.fixed_view_mut::<3, 3>(0, columns.start + i_node * 3)
                            .copy_from(&contact_frame_multiplier(&halfspace.normal));
                        rows.push(ContactRow {
                            J,
                            mu: self.friction_mu,
                            gap: 0.,
                        });
                    }
                }
            }
        }
    }

    fn halfspace_articulated_contacts(&self, layout: &VelocityLayout, rows: &mut Vec<ContactRow>) {
        for halfspace in self.halfspaces.iter() {
            for (articulated, columns) in izip!(&self.articulated, &layout.articulated) {
                for (body, rigid) in articulated.bodies.iter().enumerate() {
                    // Most of a robot is nowhere near the ground, and one box
                    // around a body's colliders says so for all of them.
                    if articulated.clears_halfspace(body, halfspace) {
                        continue;
                    }
                    let contacts = collider_contacts(rigid, |collider, iso, position| {
                        halfspace_contacts(halfspace, collider, iso, position)
                    });
                    if contacts.is_empty() {
                        continue;
                    }
                    let H = articulated.total_jacobian_to_body(body);
                    for (contact, mu) in contacts.iter() {
                        let C = contact_frame_multiplier(&contact.normal);
                        let mut J = Matrix3xX::zeros(layout.total);
                        J.columns_range_mut(columns.clone())
                            .copy_from(&point_jacobian(&C, &contact.point, &H));
                        let mu = mu.unwrap_or(self.friction_mu);
                        rows.push(ContactRow {
                            J,
                            mu,
                            gap: contact.gap,
                        });
                    }
                }
            }
        }
    }

    /// Contacts between two articulated, and between two bodies of one that
    /// collides with itself.
    fn articulated_articulated_contacts(
        &mut self,
        dt: Float,
        layout: &VelocityLayout,
        free: &FreeVelocities,
        rows: &mut Vec<ContactRow>,
    ) {
        // With nothing else to touch, there is no box to take
        if self.articulated.len() < 2 && !self.articulated.iter().any(|a| a.self_collision) {
            return;
        }
        // Each body's box, once, to rule pairs out by
        let body_boxes: Vec<Vec<Option<Aabb>>> = self
            .articulated
            .iter()
            .map(|a| {
                (0..a.bodies.len())
                    .map(|b| a.world_collision_box(b))
                    .collect()
            })
            .collect();
        // And how it is moving, now or once this step's forces have acted, for
        // how wide a band to search its meshes across against another's
        let body_motions: Vec<Vec<BodyMotion>> = izip!(&self.articulated, &free.articulated)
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

        for (a, articulated) in self.articulated.iter().enumerate() {
            for i in 0..articulated.bodies.len() {
                for (b, articulated2) in self.articulated.iter().enumerate().skip(a + 1) {
                    for j in 0..articulated2.bodies.len() {
                        if boxes_apart(&body_boxes[a][i], &body_boxes[b][j]) {
                            continue;
                        }
                        let speed = closing_speed(&body_motions[a][i], &body_motions[b][j]);
                        let contacts = body_body_contacts(
                            articulated,
                            articulated2,
                            self.friction_mu,
                            mesh_contact_band(speed, dt),
                            &mut self.mesh_pair_caches,
                            [a, i, b, j],
                        );
                        if contacts.is_empty() {
                            continue;
                        }
                        let H = articulated.total_jacobian_to_body(i);
                        let H2 = articulated2.total_jacobian_to_body(j);
                        for (contact, mu) in contacts.iter() {
                            let C = contact_frame_multiplier(&contact.normal);
                            let mut J = Matrix3xX::zeros(layout.total);
                            J.columns_range_mut(layout.articulated[a].clone())
                                .copy_from(&point_jacobian(&C, &contact.point, &H));
                            J.columns_range_mut(layout.articulated[b].clone())
                                .copy_from(&point_jacobian(&-C, &contact.point, &H2));
                            rows.push(ContactRow {
                                J,
                                mu: *mu,
                                gap: contact.gap,
                            });
                        }
                    }
                }
            }
        }

        // The same contacts as between two articulated, between two bodies of
        // one -- see `Articulated::self_collision_pairs` for which two. Both
        // bodies' velocities come out of the one articulated's, so the two
        // jacobians land in the same columns, and the contact is held by
        // their difference: what body i does along the normal relative to
        // what body j does.
        for (a, articulated) in self.articulated.iter().enumerate() {
            for (i, j) in articulated.self_collision_pairs() {
                if boxes_apart(&body_boxes[a][i], &body_boxes[a][j]) {
                    continue;
                }
                let speed = closing_speed(&body_motions[a][i], &body_motions[a][j]);
                let contacts = body_body_contacts(
                    articulated,
                    articulated,
                    self.friction_mu,
                    mesh_contact_band(speed, dt),
                    &mut self.mesh_pair_caches,
                    [a, i, a, j],
                );
                if contacts.is_empty() {
                    continue;
                }
                let H =
                    articulated.total_jacobian_to_body(i) - articulated.total_jacobian_to_body(j);
                for (contact, mu) in contacts.iter() {
                    let C = contact_frame_multiplier(&contact.normal);
                    let mut J = Matrix3xX::zeros(layout.total);
                    J.columns_range_mut(layout.articulated[a].clone())
                        .copy_from(&point_jacobian(&C, &contact.point, &H));
                    rows.push(ContactRow {
                        J,
                        mu: *mu,
                        gap: contact.gap,
                    });
                }
            }
        }
    }

    fn static_articulated_contacts(&self, layout: &VelocityLayout, rows: &mut Vec<ContactRow>) {
        if self.static_bodies.is_empty() && self.static_cuboids.is_empty() {
            return;
        }
        let reaches: Vec<Vec<Reach>> = self
            .articulated
            .iter()
            .map(|a| {
                (0..a.bodies.len())
                    .map(|b| Reach(a.world_collision_sphere(b)))
                    .collect()
            })
            .collect();

        for static_body in self.static_bodies.iter() {
            let mesh = &static_body.mesh;
            let near = |_: &Reach| true;
            self.contacts_with_static(layout, rows, &reaches, near, |collider, iso, position| {
                match collider {
                    Visual::Sphere(sphere) => mesh_sphere_collide(mesh, position, sphere.r),
                    Visual::Point(_point) => mesh_point_collide(mesh, position),
                    Visual::Cuboid(cuboid) => mesh_cuboid_collide(mesh, iso, cuboid),
                    // Not implemented yet
                    Visual::RigidMesh(_) => vec![],
                }
            });
        }

        for StaticCuboid { geom, iso } in self.static_cuboids.iter() {
            let near = |reach: &Reach| reach.meets_cuboid(iso, geom);
            self.contacts_with_static(layout, rows, &reaches, near, |collider, _iso, position| {
                match collider {
                    Visual::Sphere(sphere) => sphere_cuboid_collide(position, sphere, iso, geom)
                        .into_iter()
                        .map(Contact::flipped)
                        .collect(),
                    Visual::Point(_point) => cuboid_point_collide(iso, geom, position),
                    // Not implemented yet
                    Visual::Cuboid(_) | Visual::RigidMesh(_) => vec![],
                }
            });
        }
    }

    /// The contacts `collide` finds between one thing that never moves and
    /// each body `near` does not rule out, their normals running from the thing
    /// to the body.
    fn contacts_with_static(
        &self,
        layout: &VelocityLayout,
        rows: &mut Vec<ContactRow>,
        reaches: &[Vec<Reach>],
        near: impl Fn(&Reach) -> bool,
        collide: impl Fn(&Visual, &Isometry3<Float>, &Vector3<Float>) -> Vec<Contact>,
    ) {
        for (articulated, columns, reaches) in
            izip!(&self.articulated, &layout.articulated, reaches)
        {
            for (body, rigid) in articulated.bodies.iter().enumerate() {
                if !near(&reaches[body]) {
                    continue;
                }
                let contacts = collider_contacts(rigid, &collide);
                if contacts.is_empty() {
                    continue;
                }
                let H = articulated.total_jacobian_to_body(body);
                for (contact, _mu) in contacts.iter() {
                    let C = contact_frame_multiplier(&contact.normal);
                    let mut J = Matrix3xX::zeros(layout.total);
                    J.columns_range_mut(columns.clone())
                        .copy_from(&point_jacobian(&C, &contact.point, &H));
                    rows.push(ContactRow {
                        J,
                        mu: self.friction_mu,
                        gap: contact.gap,
                    });
                }
            }
        }
    }

    fn articulated_deformable_contacts(
        &self,
        dt: Float,
        layout: &VelocityLayout,
        free: &FreeVelocities,
        rows: &mut Vec<ContactRow>,
    ) {
        self.contacts_with_nodes(layout, free, rows, &layout.deformables, |body, twist, i| {
            rigid_deformable_cd(body, &self.deformables[i], twist, &free.deformables[i], dt)
        });
    }

    fn articulated_cloth_contacts(
        &self,
        dt: Float,
        layout: &VelocityLayout,
        free: &FreeVelocities,
        rows: &mut Vec<ContactRow>,
    ) {
        self.contacts_with_nodes(layout, free, rows, &layout.cloths, |body, twist, i| {
            rigid_cloth_ccd(body, &self.cloths[i], twist, &free.cloths[i], dt)
        });
    }

    /// The contacts `collide` finds between each body, at its free twist, and
    /// each of the soft things whose nodes' velocities are at `soft_columns`:
    /// a point, a normal, and how much of it each node carries.
    fn contacts_with_nodes(
        &self,
        layout: &VelocityLayout,
        free: &FreeVelocities,
        rows: &mut Vec<ContactRow>,
        soft_columns: &[Range<usize>],
        collide: impl Fn(&Rigid, &SpatialVector, usize) -> Vec<NodeContact>,
    ) {
        if soft_columns.is_empty() {
            return;
        }
        for (articulated, columns, v) in
            izip!(&self.articulated, &layout.articulated, &free.articulated)
        {
            let twists = articulated.body_twists_at(v);
            for (body, rigid) in articulated.bodies.iter().enumerate() {
                for (i_soft, soft) in soft_columns.iter().enumerate() {
                    for (point, normal, node_weights) in collide(rigid, &twists[body], i_soft) {
                        let C = contact_frame_multiplier(&normal);
                        let mut J = Matrix3xX::zeros(layout.total);
                        for (i_node, weight) in node_weights.iter() {
                            J.fixed_view_mut::<3, 3>(0, soft.start + i_node * 3)
                                .copy_from(&(-weight * C));
                        }
                        let H = articulated.total_jacobian_to_body(body);
                        J.columns_range_mut(columns.clone())
                            .copy_from(&point_jacobian(&C, &point, &H));
                        rows.push(ContactRow {
                            J,
                            mu: self.friction_mu,
                            gap: 0.,
                        });
                    }
                }
            }
        }
    }

    fn deformable_deformable_contacts(
        &self,
        dt: Float,
        layout: &VelocityLayout,
        free: &FreeVelocities,
        rows: &mut Vec<ContactRow>,
    ) {
        for (i1, d1) in self.deformables.iter().enumerate() {
            for (i2, d2) in self.deformables.iter().enumerate().skip(i1 + 1) {
                let (v1, v2) = (&free.deformables[i1], &free.deformables[i2]);
                let (start1, start2) = (layout.deformables[i1].start, layout.deformables[i2].start);
                for (_cp, n, n1_ws, n2_ws) in deformable_deformable_ccd(d1, d2, v1, v2, dt).iter() {
                    let C = contact_frame_multiplier(n);
                    let mut J = Matrix3xX::zeros(layout.total);
                    for (i_node, weight) in n1_ws.iter() {
                        J.fixed_view_mut::<3, 3>(0, start1 + i_node * 3)
                            .copy_from(&(-weight * C));
                    }
                    for (i_node, weight) in n2_ws.iter() {
                        J.fixed_view_mut::<3, 3>(0, start2 + i_node * 3)
                            .copy_from(&(*weight * C));
                    }
                    rows.push(ContactRow {
                        J,
                        mu: self.friction_mu,
                        gap: 0.,
                    });
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use na::{vector, Vector3};

    use super::{closing_speed, BodyMotion};
    use crate::{assert_close, spatial::spatial_vector::SpatialVector, types::Float};

    /// A gap can only be closed by the motion between two bodies, so what they
    /// share -- a chassis driving, an arm swinging the hand they are both on --
    /// does not widen the search between them.
    #[test]
    fn closing_speed_is_the_motion_between_two_bodies() {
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
}
