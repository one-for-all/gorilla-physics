use clarabel::{
    algebra::{CscMatrix, MatrixMathMut},
    solver::{
        DefaultSettingsBuilder, DefaultSolver, IPSolver,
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
            cuboid_cuboid_collide, cuboid_point_collide, mesh_cuboid_collide,
            mesh_halfspace_collide, mesh_mesh_collide, mesh_point_collide, mesh_sphere_collide,
            sphere_cuboid_collide, Contact,
        },
        control::{ArticulatedController, NullArticulatedController},
        deformable::deformable_deformable_ccd,
        profile::{Phase, StepProfile},
        rigid::{rigid_cloth_ccd, rigid_deformable_cd},
        static_body::{StaticBody, StaticCuboid},
        visual::{sphere_collide, Visual},
    },
    types::Float,
    util::{
        dual_friction_cone_multipler, spatial_to_linear_velocity_multiplier,
        spatial_vector_transform_multiplier,
    },
};

pub use deformable::Deformable;
pub use rigid::Rigid;

pub mod articulated;
pub mod builders;
pub mod cloth;
pub mod collision;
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
            solver,
            profile: StepProfile::new(),
            time: 0.,
        }
    }

    pub fn set_friction_mu(&mut self, mu: Float) {
        self.friction_mu = mu;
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
        let mut contact_Js: Vec<Matrix3xX<Float>> = vec![];
        let mu = self.friction_mu; // friction coefficient

        // halfspace - deformable collision detection
        for halfspace in self.halfspaces.iter() {
            let n = &halfspace.normal;
            let mut i_deformable_offset = 0;
            for (_i_deform, deformable) in self.deformables.iter().enumerate() {
                for (i_node, node) in deformable.get_positions().iter().enumerate() {
                    if halfspace.has_inside(node) {
                        let C = dual_friction_cone_multipler(n, mu);

                        // set jacobian for deformable part
                        let icol = offset_deformable + i_deformable_offset + i_node * 3;
                        let mut J = Matrix3xX::zeros(total_dof);
                        J.fixed_view_mut::<3, 3>(0, icol).copy_from(&C);

                        contact_Js.push(J);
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
                        let C = dual_friction_cone_multipler(&contact.normal, mu);
                        let mut J = Matrix3xX::zeros(total_dof);
                        let H = articulated.total_jacobian_to_body(i_joint);
                        let X = spatial_to_linear_velocity_multiplier(&contact.point);
                        J.view_mut((0, icol_arti), (3, dof)).copy_from(&(C * X * H));

                        contact_Js.push(J);
                    }
                }
                icol_arti += dof;
            }
        }

        // articulated - articulated collision detection
        let mut icol_arti = offset_articulated;
        for (i_articulated, articulated) in self.articulated.iter().enumerate() {
            let dof = articulated.dof();
            for (i_joint, (rigid, _joint)) in
                izip!(articulated.bodies.iter(), articulated.joints.iter()).enumerate()
            {
                let mut icol_arti2 = icol_arti + dof;
                for (_i_articulated2, articulated2) in
                    self.articulated.iter().skip(i_articulated + 1).enumerate()
                {
                    let dof2 = articulated2.dof();
                    for (i_joint2, (rigid2, _joint2)) in
                        izip!(articulated2.bodies.iter(), articulated2.joints.iter()).enumerate()
                    {
                        let mut contact_mu_list = vec![];
                        for (collider, iso_collider_to_body, _color, mu1, collidable) in
                            rigid.visual.iter()
                        {
                            if !collidable {
                                continue;
                            }
                            let iso = rigid.pose.to_isometry() * iso_collider_to_body;
                            let collider_pos = iso.translation.vector;

                            for (collider2, iso_collider_to_body2, _color2, mu2, collidable2) in
                                rigid2.visual.iter()
                            {
                                if !collidable2 {
                                    continue;
                                }
                                let iso2 = rigid2.pose.to_isometry() * iso_collider_to_body2;
                                let collider_pos2 = iso2.translation.vector;

                                // Each of these reports normals running from the
                                // first collider named to the second; what goes
                                // into the solve runs from body 2 to body 1
                                let found: Vec<Contact> = match (collider, collider2) {
                                    (Visual::Sphere(sphere), Visual::Sphere(sphere2)) => {
                                        // swap 2 and 1, so that normal goes from 2 to 1
                                        sphere_collide(
                                            &collider_pos2,
                                            sphere2.r,
                                            &collider_pos,
                                            sphere.r,
                                        )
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
                                        mesh_mesh_collide(mesh, &iso, mesh2, &iso2)
                                            .into_iter()
                                            .map(Contact::flipped)
                                            .collect()
                                    }
                                    (Visual::Point(_point), Visual::Cuboid(_cuboid)) => {
                                        // TODO: Point - cuboid collision detection
                                        vec![]
                                    }
                                    _ => {
                                        // only handle the pairs above for now
                                        vec![]
                                    }
                                };

                                let pair_mu = pair_friction(*mu1, *mu2, mu);
                                contact_mu_list.extend(found.into_iter().map(|c| (c, pair_mu)));
                            }
                        }
                        for (contact, pair_mu) in contact_mu_list.iter() {
                            let C = dual_friction_cone_multipler(&contact.normal, *pair_mu);

                            let mut J = Matrix3xX::zeros(total_dof);
                            let H = articulated.total_jacobian_to_body(i_joint);
                            let H2 = articulated2.total_jacobian_to_body(i_joint2);

                            let X = spatial_to_linear_velocity_multiplier(&contact.point);

                            J.view_mut((0, icol_arti), (3, dof)).copy_from(&(C * X * H));
                            J.view_mut((0, icol_arti2), (3, dof2))
                                .copy_from(&(-C * X * H2));
                            contact_Js.push(J);
                        }
                    }
                    icol_arti2 += dof2;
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
                        let C = dual_friction_cone_multipler(&contact.normal, mu);
                        let mut J = Matrix3xX::zeros(total_dof);
                        let H = articulated.total_jacobian_to_body(i_joint);
                        let X = spatial_to_linear_velocity_multiplier(&contact.point);
                        J.view_mut((0, icol_arti), (3, dof)).copy_from(&(C * X * H));

                        contact_Js.push(J);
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
                        let C = dual_friction_cone_multipler(&contact.normal, mu);
                        let mut J = Matrix3xX::zeros(total_dof);
                        let H = articulated.total_jacobian_to_body(i_joint);
                        let X = spatial_to_linear_velocity_multiplier(&contact.point);
                        J.view_mut((0, icol_arti), (3, dof)).copy_from(&(C * X * H));

                        contact_Js.push(J);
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
                        let C = dual_friction_cone_multipler(&n, mu);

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
                        contact_Js.push(J);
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

                        let C = dual_friction_cone_multipler(n, mu);

                        // set jacobian for cloth part
                        for (i_node, weight) in node_weights.iter() {
                            let icol = offset_cloth + i_cloth_offset + i_node * 3;
                            J.fixed_view_mut::<3, 3>(0, icol).copy_from(&(-weight * C));
                        }

                        // jacobian for articulated body
                        let H = articulated.total_jacobian_to_body(i_joint);

                        let X = spatial_to_linear_velocity_multiplier(&cp);

                        J.view_mut((0, icol_arti), (3, dof)).copy_from(&(C * X * H));
                        contact_Js.push(J);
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

                    let C = dual_friction_cone_multipler(n, mu);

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

                    contact_Js.push(J);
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
                // Compute jacobian to each constrained body's spatial velocity (expressed in world frame)
                let i_body1 = articulated
                    .bodies
                    .iter()
                    .position(|b| b.inertia.frame == constraint.body1_frame())
                    .unwrap();
                let i_body2 = articulated
                    .bodies
                    .iter()
                    .position(|b| b.inertia.frame == constraint.body2_frame())
                    .unwrap();
                let H1 = articulated.total_jacobian_to_body(i_body1);
                let H2 = articulated.total_jacobian_to_body(i_body2);

                // Compute transform from world frame to constraint frame
                let frame1_to_world = &articulated.bodies[i_body1].pose.to_isometry();
                let constraint_to_frame1 = constraint.iso_to_body1();
                let constraint_to_world = frame1_to_world * constraint_to_frame1;
                let world_to_constraint = constraint_to_world.inverse();

                let X = spatial_vector_transform_multiplier(&world_to_constraint);
                // Transform matrix of spatial velocity to constraint velocity
                let C = constraint.constraint_matrix();
                let mut J = DMatrix::zeros(C.nrows(), total_dof);
                J.view_mut((0, icol_arti), (C.nrows(), dof))
                    .copy_from(&(C * X * (H1 - H2)));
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
                let dof_offsets = articulated.offsets();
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
                let dof_offsets = articulated.offsets();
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
        let num_friction = friction_joints.len();
        self.profile.mark(Phase::Constraints);

        // Set up and solve the optimization on the primal for the final velocity
        // min_v,t 1/2 * (||v - v_free||_M)^2 + dt * γ^T * t
        //      s.t. Jv ∈ K
        //           |Sv| <= t, elementwise
        //  where
        //      v is the final velocity, t is the auxiliary variable for modeling dry friction
        //      γ is the non-zero dry friction on each joint
        //      v_free is free velocity under no constraints
        //      M is the mass matrix
        //      J is the Jacobian that maps system velocity to constraint space velocity
        //      K is the velocity constraint cone
        //      S is the selection matrix for non-zero dry friction joints
        //
        // The friction term is the max-dissipation form of Coulomb friction: at the
        // optimum t = |Sv|, so it contributes dt * Σ γ_j*|v_j|, whose subgradient puts
        //      M(v - v_free) = -dt * γ*sign(v) + J^T*λ
        // into the stationarity condition -- a torque of magnitude γ_j opposing motion
        // once the joint slides, and anything within [-γ_j, γ_j] holding it still while
        // it sticks. The dt turns that torque into an impulse, so both terms of the
        // objective are energies; without it friction would grow as the step shrinks.
        //
        // Each joint gets its own t_j. One shared ||Sv|| <= t would couple them, letting
        // a fast joint inflate t and pay for a second joint's motion. Per joint, |v_j| <=
        // t_j is a pair of half-spaces, which is cheaper than a second order cone.
        let num_var = total_dof + num_friction; // v, then one t per friction joint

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

        // Solve convex optimization to resolve contact
        let P = if num_friction > 0 {
            // t only ever enters the objective linearly, so its block of P is zero
            let mut P_full: DMatrix<Float> = DMatrix::zeros(num_var, num_var);
            P_full
                .view_mut((0, 0), (total_dof, total_dof))
                .copy_from(&M);
            CscMatrix::from(P_full.row_iter())
        } else {
            CscMatrix::from(M.row_iter())
        };
        let g = -v_free.transpose() * M;
        let mut q: Vec<Float> = Vec::from(g.as_slice());
        q.extend(friction_joints.iter().map(|(_, friction)| friction * dt));

        let contact_dof: usize = contact_Js.len() * 3;
        let constraint_dof: usize = constraint_Js.iter().map(|j| j.shape().0).sum();
        let vel_constraint_dof: usize = vel_constraint_Js.len();
        let friction_dof: usize = num_friction * 2; // two half-spaces per joint

        let mut rows: Vec<Matrix1xX<Float>> = vec![];
        for contact_J in contact_Js.iter() {
            // Note: multiply by -1 to fit the second order cone formulation
            rows.extend(contact_J.row_iter().map(|r| -r.into_owned()));
        }
        for constraint_J in constraint_Js.iter() {
            rows.extend(constraint_J.row_iter().map(|r| r.into_owned()));
        }
        rows.extend(vel_constraint_Js);

        let A = if rows.len() + friction_dof > 0 {
            let mut J: DMatrix<Float> = DMatrix::zeros(rows.len() + friction_dof, num_var);
            for (irow, row) in rows.iter().enumerate() {
                J.view_mut((irow, 0), (1, total_dof)).copy_from(row);
            }
            // |v_j| <= t_j, as the half-space pair v_j - t_j <= 0 and -v_j - t_j <= 0
            for (i_friction, (icol_v, _)) in friction_joints.iter().enumerate() {
                let irow = rows.len() + i_friction * 2;
                let icol_t = total_dof + i_friction;
                J[(irow, *icol_v)] = 1.;
                J[(irow, icol_t)] = -1.;
                J[(irow + 1, *icol_v)] = -1.;
                J[(irow + 1, icol_t)] = -1.;
            }
            CscMatrix::from(J.row_iter())
        } else {
            CscMatrix::zeros((0, num_var))
        };
        let b = vec![0.; A.m];
        let mut cones: Vec<SupportedConeT<Float>> = vec![SecondOrderConeT(3); contact_Js.len()];
        assert_eq!(
            contact_dof + constraint_dof + vel_constraint_dof + friction_dof,
            A.m
        );
        if constraint_dof > 0 {
            cones.append(&mut vec![ZeroConeT(constraint_dof)]);
        }
        if vel_constraint_dof > 0 {
            cones.append(&mut vec![NonnegativeConeT(vel_constraint_dof)]);
        }
        if friction_dof > 0 {
            cones.append(&mut vec![NonnegativeConeT(friction_dof)]);
        }

        self.solver =
            DefaultSolver::new(&P, &q, &A, &b, &cones, self.solver.settings().clone()).unwrap();
        self.profile.mark(Phase::Assemble);

        let v_sol = if total_dof > 0 {
            self.solver.solve();
            // drop the trailing friction slacks t, keeping the velocity
            DVector::from(self.solver.solution.x[..total_dof].to_vec())
        } else {
            DVector::zeros(0)
        };
        self.profile.mark(Phase::Solve);

        // Update articulated velocities and poses
        let mut i = offset_articulated;
        for articulated in self.articulated.iter_mut() {
            let dof = articulated.dof();
            let v = v_sol.rows(i, dof).into_owned();
            articulated.integrate(v, dt);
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
            Deformable, Hybrid, Rigid,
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

        // Act
        let final_time = 0.1;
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

    /// A body whose visual asks for no friction at all slides along the ground
    /// instead of being pinned to the spot.
    ///
    /// Zero is what the simulator's placement panel writes for an object the user
    /// wants frictionless (roadmap#13). The dual cone's normal row used to be
    /// `n / mu`, so such a contact reached the solve as a row of infinities and it
    /// answered with a velocity of exactly zero -- a body glued down, which is the
    /// opposite of what was asked for, and with nothing anywhere to say so.
    #[test]
    fn a_frictionless_body_slides_along_the_ground() {
        // Arrange
        let v0 = 0.2;
        let w = 0.05;
        let slide = |mu: Float| {
            let mut state = Hybrid::empty();
            state.add_halfspace(HalfSpace::new(Vector3::z_axis(), 0.));
            let mut cube = Articulated::new_cube_at("block", 0.02, w, &vector![0., 0., w / 2.]);
            cube.bodies[0].visual[0].3 = Some(mu);
            cube.set_joint_v(
                0,
                JointVelocity::Spatial(SpatialVector::linear(vector![v0, 0., 0.])),
            );
            state.add_articulated(cube);

            // Act - one second, at the rate the page steps the scene at
            let dt = 1. / 3600.;
            for _s in 0..3600 {
                state.step(dt, &vec![]);
            }
            state.articulated[0].bodies[0].pose.to_isometry().translation
        };

        // Assert - it has gone a second's travel at the speed it was pushed off
        // at, having neither slowed down nor sunk into the floor
        let free = slide(0.);
        assert_close!(free.x, v0, 1e-3);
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
    #[test]
    fn two_bodies_slide_on_each_other_at_their_own_friction() {
        // Arrange
        let v0 = 0.2;
        let w = 0.05;
        let slide = |mu: Float| {
            let mut state = Hybrid::empty();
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

            // Act - one second, at the rate the page steps the scene at
            let dt = 1. / 3600.;
            for _s in 0..3600 {
                state.step(dt, &vec![]);
            }
            state.articulated[1].bodies[0].pose.to_isometry().translation
        };

        // Assert - frictionless, it keeps the speed it was pushed off at rather
        // than being held by a coefficient belonging to the scene and not to it
        let free = slide(0.);
        assert_close!(free.x, v0, 1e-2);
        // Assert - and the contact is still working: on ABS's own 0.35 the same
        // block stops within a centimetre, and stays up on the one below it
        let gripped = slide(0.35);
        assert!(gripped.x < 0.01);
        assert_close!(gripped.z, 1. + w / 2., 1e-3);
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
