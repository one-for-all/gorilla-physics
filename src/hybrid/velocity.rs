//! The stacked velocity of everything in a scene, which the step solves for as
//! one vector.

use std::ops::Range;

use na::DVector;

use crate::types::Float;

use super::Hybrid;

/// Which columns of the stacked velocity each thing's own velocity is at: the
/// articulated first, then the deformables, then the cloths.
pub(super) struct VelocityLayout {
    pub articulated: Vec<Range<usize>>,
    pub deformables: Vec<Range<usize>>,
    pub cloths: Vec<Range<usize>>,
    /// How long the stacked velocity is
    pub total: usize,
}

impl VelocityLayout {
    pub fn of(scene: &Hybrid) -> Self {
        let mut total = 0;
        let mut place = |dof: usize| {
            total += dof;
            total - dof..total
        };
        let articulated = scene.articulated.iter().map(|a| place(a.dof())).collect();
        let deformables = scene.deformables.iter().map(|d| place(d.dof())).collect();
        let cloths = scene.cloths.iter().map(|c| place(c.dof())).collect();
        Self {
            articulated,
            deformables,
            cloths,
            total,
        }
    }

    /// Everything's columns, in order
    pub fn all(&self) -> impl Iterator<Item = &Range<usize>> {
        self.articulated
            .iter()
            .chain(self.deformables.iter())
            .chain(self.cloths.iter())
    }
}

/// The velocity everything would have at the end of the step if nothing touched
/// it or held it.
pub(super) struct FreeVelocities {
    pub articulated: Vec<DVector<Float>>,
    pub deformables: Vec<DVector<Float>>,
    pub cloths: Vec<DVector<Float>>,
}

impl FreeVelocities {
    /// As one vector, laid out as [`VelocityLayout`] has it
    pub fn stacked(&self, layout: &VelocityLayout) -> DVector<Float> {
        DVector::from_iterator(
            layout.total,
            self.articulated
                .iter()
                .chain(self.deformables.iter())
                .chain(self.cloths.iter())
                .flat_map(|v| v.iter().copied()),
        )
    }
}
