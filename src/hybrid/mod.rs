use std::{collections::HashMap, ops::Range};

use clarabel::solver::{DefaultSettings, DefaultSettingsBuilder};
use itertools::izip;
use na::{DMatrix, DVector, Vector3};

use crate::{
    collision::halfspace::HalfSpace,
    hybrid::{
        articulated::Articulated,
        cloth::Cloth,
        collision::MeshPairCache,
        contacts::ContactRow,
        control::{ArticulatedController, NullArticulatedController},
        joint_rows::JointRows,
        profile::{Phase, StepProfile},
        static_body::{StaticBody, StaticCuboid},
        velocity::{FreeVelocities, VelocityLayout},
        velocity_solve::{equality_null_space, VelocitySolve},
    },
    types::Float,
};

pub use deformable::Deformable;
pub use rigid::Rigid;
pub use velocity_solve::ContactModel;

mod active_set;
pub mod articulated;
pub mod builders;
pub mod cloth;
pub mod collision;
mod cone_islands;
pub mod cone_qp;
mod contacts;
pub mod control;
pub mod deformable;
pub mod experimental;
mod joint_rows;
pub mod mesh;
pub mod profile;
pub mod rigid;
pub mod static_body;
mod velocity;
mod velocity_solve;
pub mod visual;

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
    /// Whether `ContactModel::TwoPass` first tries to solve outright -- see
    /// `set_direct_solve`.
    direct_solve: bool,

    /// What each pair of meshes found near each other on the last step, for
    /// the next to start from -- see `mesh_mesh_collide_cached`. Keyed by the
    /// two bodies, as articulated and body index each, and the two visuals on
    /// them; an entry left over from a robot that has since gone holds the
    /// features it was found for, and is walked afresh rather than believed.
    mesh_pair_caches: HashMap<[usize; 6], MeshPairCache>,

    /// What every velocity solve is held to
    solver_settings: DefaultSettings<Float>,

    /// What each phase of `step` is costing. Always accumulating; read and
    /// reset through `InterfaceHybrid::profile_take`.
    pub profile: StepProfile,

    pub time: Float, // total time since reset
}

impl Hybrid {
    pub fn empty() -> Self {
        let solver_settings = DefaultSettingsBuilder::default()
            .verbose(false)
            .tol_gap_rel(1e-7)
            .build()
            .unwrap();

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
            direct_solve: false,
            mesh_pair_caches: HashMap::new(),
            solver_settings,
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

    /// Have [`ContactModel::TwoPass`] guess what each contact and joint is
    /// doing and solve outright, before turning to the interior point method --
    /// see [`active_set`].
    ///
    /// On a robot rolling on two wheels, or sitting on the floor, nearly every
    /// step is settled this way, at a fraction of the cost and more exactly: the
    /// answer is right to rounding, where the interior point method stops at the
    /// tolerance set. So the two differ by about that tolerance each step, and a
    /// scene that magnifies small differences ends up elsewhere. It is opt-in
    /// for that reason, as [`Hybrid::set_dense_cone_solve`] is.
    pub fn set_direct_solve(&mut self, direct: bool) {
        self.direct_solve = direct;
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
        self.solver_settings = DefaultSettingsBuilder::default()
            .verbose(false)
            .tol_gap_rel(tolerance)
            .tol_gap_abs(tolerance)
            .tol_feas(tolerance)
            .build()
            .unwrap();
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

        let taus = self.run_controllers(dt, input);

        let layout = VelocityLayout::of(self);
        let free = self.free_velocities(dt, taus);
        let v_free = free.stacked(&layout);
        self.profile.mark(Phase::FreeVelocity);

        // contact handling
        // reference: Contact Models in Robotics, 2024
        //            equation (21) - Optimization on the primal
        let contacts = self.find_contacts(dt, &layout, &free);
        self.profile.mark(Phase::Collision);

        let joints = JointRows::of(self, &layout);
        self.profile.mark(Phase::Constraints);

        let M = self.mass_matrix(&layout);
        let v = self.solve_velocity(dt, &layout, &M, &v_free, &contacts, &joints);

        self.integrate(dt, &layout, &v);
        self.profile.mark(Phase::Integrate);
        self.profile.finish();
    }

    /// Run every articulated's controller through the step, and return the
    /// torques they ask for.
    fn run_controllers(&mut self, dt: Float, input: &Vec<Float>) -> Vec<DVector<Float>> {
        // Let each controller simulate the step it is about to be asked for a
        // torque over, from the state the step starts in.
        for (controller, articulated) in izip!(self.controllers.iter_mut(), self.articulated.iter())
        {
            controller.advance(dt, articulated);
        }
        self.profile.mark(Phase::Board);

        // Compute controller torques
        let taus = izip!(self.controllers.iter_mut(), self.articulated.iter())
            .map(|(c, a)| c.control(a, input))
            .collect();
        self.profile.mark(Phase::Control);

        // Step the controllers for time effect
        for (controller, articulated) in izip!(self.controllers.iter_mut(), self.articulated.iter())
        {
            controller.step(dt, articulated);
        }
        self.profile.mark(Phase::Board);
        taus
    }

    /// Solve for the free velocity of the system under no constraints
    fn free_velocities(&self, dt: Float, taus: Vec<DVector<Float>>) -> FreeVelocities {
        FreeVelocities {
            articulated: izip!(self.articulated.iter(), taus)
                .map(|(a, tau)| a.free_velocity(dt, tau, self.gravity_enabled))
                .collect(),
            deformables: self
                .deformables
                .iter()
                .map(|d| d.free_velocity(dt, self.gravity_enabled))
                .collect(),
            cloths: self.cloths.iter().map(|c| c.free_velocity(dt)).collect(),
        }
    }

    /// The mass matrix of the stacked velocity, a block per thing. It depends
    /// on where the joints are, so it is put together afresh every step.
    fn mass_matrix(&self, layout: &VelocityLayout) -> DMatrix<Float> {
        let mut M = DMatrix::zeros(layout.total, layout.total);
        let mut place = |columns: &Range<usize>, block: &DMatrix<Float>| {
            M.view_mut((columns.start, columns.start), block.shape())
                .copy_from(block);
        };
        for (articulated, columns) in izip!(&self.articulated, &layout.articulated) {
            place(columns, &articulated.mass_matrix);
        }
        for (deformable, columns) in izip!(&self.deformables, &layout.deformables) {
            place(columns, &deformable.mass_matrix());
        }
        for (cloth, columns) in izip!(&self.cloths, &layout.cloths) {
            place(columns, &cloth.mass_matrix());
        }
        M
    }

    /// Solve convex optimization to resolve contact
    fn solve_velocity(
        &mut self,
        dt: Float,
        layout: &VelocityLayout,
        M: &DMatrix<Float>,
        v_free: &DVector<Float>,
        contacts: &[ContactRow],
        joints: &JointRows,
    ) -> DVector<Float> {
        // The Cone model island by island, when asked for -- see
        // `set_dense_cone_solve`
        if self.contact_model == ContactModel::Cone && self.dense_cone_solve {
            let whole = cone_islands::WholeProblem {
                M,
                v_free,
                contacts,
                joints,
                dt,
                settings: &self.solver_settings,
            };
            return cone_islands::solve(&whole, layout, &mut self.profile);
        }

        // What the dense solve has been held to Clarabel on is the two
        // passes, which pose only non-negative rows and slipping
        // contacts' cones. The single friction cone is left to Clarabel,
        // as every scene posing it was tuned on: its contacts sit on the
        // edge of their cones whenever they slide, which is where two
        // interior point methods stopped at the same loose tolerance
        // part furthest -- a sphere struck square on by a cube's corner
        // drifted off its spin in one and not the other.
        let dense = self.contact_model == ContactModel::TwoPass;
        let problem = VelocitySolve {
            M,
            v_free,
            constraint_Js: &joints.held,
            vel_constraint_Js: &joints.limits,
            friction_joints: &joints.friction,
            dt,
            settings: self.solver_settings.clone(),
            dense,
            direct: self.direct_solve,
            free: if dense {
                equality_null_space(&joints.held, layout.total)
            } else {
                None
            },
        };
        match self.contact_model {
            ContactModel::Cone => problem.solve_cone(contacts, &mut self.profile),
            ContactModel::TwoPass => problem.solve_two_pass(contacts, &mut self.profile),
        }
    }

    /// Give everything its new velocity, and move it by it
    fn integrate(&mut self, dt: Float, layout: &VelocityLayout, v: &DVector<Float>) {
        let of = |columns: &Range<usize>| v.rows_range(columns.clone()).into_owned();
        for (articulated, columns) in izip!(&mut self.articulated, &layout.articulated) {
            articulated.integrate(of(columns), dt);
            articulated.correct_closure_drift();
        }
        for (deformable, columns) in izip!(&mut self.deformables, &layout.deformables) {
            let v = of(columns);
            deformable.q += &v * dt;
            deformable.qdot = v;
        }
        for (cloth, columns) in izip!(&mut self.cloths, &layout.cloths) {
            let v = of(columns);
            cloth.q += &v * dt;
            cloth.qdot = v;
        }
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
mod tests;
