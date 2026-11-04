use na::{Isometry3, Vector3};

use crate::types::Float;

/// Max number of faces in a leaf node
const LEAF_SIZE: usize = 4;

/// A box carried into another frame: its centre there, and how far the box
/// around its rotated self reaches from that centre
#[derive(Clone, Copy)]
struct Placed {
    center: [Float; 3],
    half: [Float; 3],
}

#[derive(Clone, Debug)]
struct BvhNode {
    aabb_min: Vector3<Float>,
    aabb_max: Vector3<Float>,
    /// Index of the right child; the left child is always the next node in
    /// `nodes` (preorder layout). Unused for leaves.
    right: usize,
    /// Range into `face_indices`; `count == 0` marks an internal node
    start: usize,
    count: usize,
}

/// Bounding volume hierarchy over the faces of a triangle mesh, for pruning
/// per-face collision tests down to the faces near a query volume
#[derive(Clone, Debug, Default)]
pub struct Bvh {
    nodes: Vec<BvhNode>,
    face_indices: Vec<usize>,
    /// Per-face AABBs, indexed by face, for exact filtering within leaves
    face_aabbs: Vec<(Vector3<Float>, Vector3<Float>)>,
    /// The item each box stands for, for a tree built by
    /// [`Bvh::over_pieces`]; empty when every box is an item of its own
    items: Vec<usize>,
    /// Per box, a box around the outward normals of the surface it covers,
    /// for a tree given them by [`Bvh::with_normals`]; empty otherwise
    normals: Vec<(Vector3<Float>, Vector3<Float>)>,
}

/// How far two outward normals have to point against each other, as a
/// cosine, for the surfaces they belong to to face each other -- see
/// [`Bvh::with_normals`]. Two that are square to each other do not face; this
/// is how much rounding is allowed for before they are taken to.
const FACING_COSINE: Float = 1e-9;

/// Whether the surface under normals in the box `mine` can face the one under
/// normals in the box `theirs` -- `theirs` already carried by `rotation` into
/// the frame `mine` is in. See [`Bvh::with_normals`].
pub fn faces(
    mine: &(Vector3<Float>, Vector3<Float>),
    theirs: &(Vector3<Float>, Vector3<Float>),
    rotation: &na::Rotation3<Float>,
) -> bool {
    let center = rotation * ((theirs.0 + theirs.1) / 2.);
    let half = rotation.matrix().abs() * ((theirs.1 - theirs.0) / 2.);
    let low = core::array::from_fn(|i| center[i] - half[i]);
    let high = core::array::from_fn(|i| center[i] + half[i]);
    least_dot(&mine.0, &mine.1, &low, &high) < -FACING_COSINE
}

/// Whether the surface under normals in the box `mine` can face one whose
/// normal is exactly `normal`, in the frame `mine` is in
///
/// The cheaper and the tighter of the two ways to ask it of a face and a
/// corner: the face's one normal carried into the corner's frame, rather than
/// the box around the corner's normals carried into the face's -- a box turned
/// is a larger box.
pub fn faces_normal(mine: &(Vector3<Float>, Vector3<Float>), normal: &Vector3<Float>) -> bool {
    let n = [normal.x, normal.y, normal.z];
    least_dot(&mine.0, &mine.1, &n, &n) < -FACING_COSINE
}

/// The least `m . n` over `m` in the box `[a, b]` and `n` in `[c, d]`: a sum,
/// axis by axis, of the least of the four products of the ends
fn least_dot(a: &Vector3<Float>, b: &Vector3<Float>, c: &[Float; 3], d: &[Float; 3]) -> Float {
    (0..3)
        .map(|i| {
            (a[i] * c[i])
                .min(a[i] * d[i])
                .min(b[i] * c[i])
                .min(b[i] * d[i])
        })
        .sum()
}

impl Bvh {
    pub fn build(vertices: &[Vector3<Float>], faces: &[[usize; 3]]) -> Self {
        let n = faces.len();

        // Per-face AABBs and centroids, indexed by face
        let mut face_aabbs = Vec::with_capacity(n);
        let mut centroids = Vec::with_capacity(n);
        for face in faces.iter() {
            let v1 = vertices[face[0]];
            let v2 = vertices[face[1]];
            let v3 = vertices[face[2]];
            let min = v1.inf(&v2).inf(&v3);
            let max = v1.sup(&v2).sup(&v3);
            centroids.push((min + max) / 2.);
            face_aabbs.push((min, max));
        }

        let mut bvh = Self {
            nodes: vec![],
            face_indices: (0..n).collect(),
            face_aabbs,
            items: vec![],
            normals: vec![],
        };
        if n > 0 {
            bvh.build_node(0, n, &centroids);
        }
        bvh
    }

    /// A tree over boxes each standing for a piece of an item -- `items[i]` is
    /// the one box `i` covers part of -- for items a single box fits badly.
    ///
    /// A sliver of a triangle lying across a mesh is boxed by a box it fills
    /// almost none of, and every query that comes near that box finds it:
    /// the long thin triangles a CAD exporter fans a gear's cap into made up
    /// most of what one gear found of the other, nearly all of them nowhere
    /// near it. Cut into pieces that each fit their own box, it is found only
    /// where it is. Queries report items, so one may be reported once per
    /// piece.
    pub fn over_pieces(boxes: Vec<(Vector3<Float>, Vector3<Float>)>, items: Vec<usize>) -> Self {
        assert_eq!(boxes.len(), items.len());
        let n = boxes.len();
        let centroids: Vec<Vector3<Float>> =
            boxes.iter().map(|(min, max)| (min + max) / 2.).collect();
        let mut bvh = Self {
            nodes: vec![],
            face_indices: (0..n).collect(),
            face_aabbs: boxes,
            items,
            normals: vec![],
        };
        if n > 0 {
            bvh.build_node(0, n, &centroids);
        }
        bvh
    }

    /// The item box `i` stands for
    fn item(&self, i: usize) -> usize {
        if self.items.is_empty() {
            i
        } else {
            self.items[i]
        }
    }

    /// The same tree, knowing which way the surface under each box faces --
    /// `normals[i]` the box around the outward normals at box `i` -- so that
    /// [`Bvh::visit_near_pairs`] between two trees that both know can leave
    /// out every pair whose surfaces do not face each other.
    ///
    /// Two surfaces touch only where they face: a vertex rests on a face only
    /// if a face of its own turns towards it, an edge crosses an edge only if
    /// a face beside one turns towards a face beside the other. Two gears
    /// whose toothed rings share their top and bottom planes are what this is
    /// for: every corner of one ring's cap lies in the plane of the other's,
    /// within any tolerance of it, and nothing about where either is tells
    /// them apart. Which way they face does -- both caps face the same way,
    /// and the flanks beside them square to it. It is asked of the boxes in
    /// the leaves the walk reaches, not of the nodes on the way: a node holds
    /// enough of a mesh to face every way, and asking it cost more than it
    /// ruled out.
    pub fn with_normals(mut self, normals: Vec<(Vector3<Float>, Vector3<Float>)>) -> Self {
        assert_eq!(normals.len(), self.face_aabbs.len());
        self.normals = normals;
        self
    }

    /// Build the node covering `face_indices[start..start + count]`, splitting
    /// recursively at the median centroid along the longest axis
    fn build_node(&mut self, start: usize, count: usize, centroids: &[Vector3<Float>]) -> usize {
        let mut aabb_min = Vector3::repeat(Float::MAX);
        let mut aabb_max = Vector3::repeat(Float::MIN);
        for i_face in self.face_indices[start..start + count].iter() {
            let (min, max) = &self.face_aabbs[*i_face];
            aabb_min = aabb_min.inf(min);
            aabb_max = aabb_max.sup(max);
        }

        let node_index = self.nodes.len();
        self.nodes.push(BvhNode {
            aabb_min,
            aabb_max,
            right: 0,
            start,
            count,
        });

        if count <= LEAF_SIZE {
            return node_index;
        }

        // Longest axis of the centroid bounds
        let mut cmin = Vector3::repeat(Float::MAX);
        let mut cmax = Vector3::repeat(Float::MIN);
        for i_face in self.face_indices[start..start + count].iter() {
            cmin = cmin.inf(&centroids[*i_face]);
            cmax = cmax.sup(&centroids[*i_face]);
        }
        let extent = cmax - cmin;
        let axis = extent.imax();

        // Median split: both halves are non-empty since count > LEAF_SIZE,
        // so recursion always terminates
        let mid = count / 2;
        self.face_indices[start..start + count]
            .select_nth_unstable_by(mid, |a, b| centroids[*a][axis].total_cmp(&centroids[*b][axis]));

        self.nodes[node_index].count = 0; // mark internal
        self.build_node(start, mid, centroids);
        let right = self.build_node(start + mid, count - mid, centroids);
        self.nodes[node_index].right = right;
        node_index
    }

    /// Returns the indices of all faces whose AABB overlaps the query AABB
    pub fn collect_overlapping(
        &self,
        qmin: &Vector3<Float>,
        qmax: &Vector3<Float>,
    ) -> Vec<usize> {
        let mut result = vec![];
        if self.nodes.is_empty() {
            return result;
        }

        let mut stack = vec![0];
        while let Some(i) = stack.pop() {
            let node = &self.nodes[i];
            if node.aabb_min.x > qmax.x
                || node.aabb_max.x < qmin.x
                || node.aabb_min.y > qmax.y
                || node.aabb_max.y < qmin.y
                || node.aabb_min.z > qmax.z
                || node.aabb_max.z < qmin.z
            {
                continue;
            }
            if node.count > 0 {
                for i_face in self.face_indices[node.start..node.start + node.count].iter() {
                    let (min, max) = &self.face_aabbs[*i_face];
                    if min.x <= qmax.x
                        && max.x >= qmin.x
                        && min.y <= qmax.y
                        && max.y >= qmin.y
                        && min.z <= qmax.z
                        && max.z >= qmin.z
                    {
                        result.push(self.item(*i_face));
                    }
                }
            } else {
                stack.push(i + 1);
                stack.push(node.right);
            }
        }
        result
    }

    /// Calls `visit` with every pair of faces, one of this tree's and one of
    /// `other`'s, whose boxes come within `tol` of each other once `other_to_self`
    /// has carried `other` into this tree's frame -- and, when both trees know
    /// which way their surfaces face, whose surfaces can face each other (see
    /// [`Bvh::with_normals`]).
    ///
    /// The two trees are walked together, so a pair of meshes far apart costs a
    /// test of their two roots, and one in contact costs about as much as the
    /// pairs of faces actually near each other -- not as much as every face in
    /// the region where their bounds overlap, which for two gears in mesh is
    /// most of both rims.
    ///
    /// A box of `other`'s is carried over as the box around its rotated self,
    /// which is larger than it, so a pair may be visited that is not quite that
    /// close; never the reverse. What `visit` does with a pair is the exact test.
    pub fn visit_near_pairs(
        &self,
        other: &Bvh,
        other_to_self: &Isometry3<Float>,
        tol: Float,
        visit: impl FnMut(usize, usize),
    ) {
        self.walk(other, other_to_self, tol, true, visit)
    }

    /// [`Bvh::visit_near_pairs`], but for leaving out the pairs that do not
    /// face each other -- for a caller that keeps the pairs to use again once
    /// the two have turned, when a pair that does not face now might.
    pub fn visit_all_near_pairs(
        &self,
        other: &Bvh,
        other_to_self: &Isometry3<Float>,
        tol: Float,
        visit: impl FnMut(usize, usize),
    ) {
        self.walk(other, other_to_self, tol, false, visit)
    }

    fn walk(
        &self,
        other: &Bvh,
        other_to_self: &Isometry3<Float>,
        tol: Float,
        by_facing: bool,
        mut visit: impl FnMut(usize, usize),
    ) {
        if self.nodes.is_empty() || other.nodes.is_empty() {
            return;
        }

        let rotation = other_to_self.rotation.to_rotation_matrix().into_inner();
        let r: [[Float; 3]; 3] = core::array::from_fn(|i| core::array::from_fn(|j| rotation[(i, j)]));
        let t = other_to_self.translation.vector;
        let t = [t.x, t.y, t.z];
        // A box of `other`'s, carried into this frame: its centre, and how far
        // the box around its rotated self reaches from there. A box of normals
        // is carried the same way, but for the translation.
        let carry = |min: &Vector3<Float>, max: &Vector3<Float>, shift: bool| -> Placed {
            let c = [(min.x + max.x) / 2., (min.y + max.y) / 2., (min.z + max.z) / 2.];
            let h = [(max.x - min.x) / 2., (max.y - min.y) / 2., (max.z - min.z) / 2.];
            let mut placed = Placed {
                center: [0.; 3],
                half: [0.; 3],
            };
            for i in 0..3 {
                placed.center[i] = r[i][0] * c[0] + r[i][1] * c[1] + r[i][2] * c[2];
                if shift {
                    placed.center[i] += t[i];
                }
                placed.half[i] =
                    r[i][0].abs() * h[0] + r[i][1].abs() * h[1] + r[i][2].abs() * h[2];
            }
            placed
        };
        let near = |min: &Vector3<Float>, max: &Vector3<Float>, placed: &Placed| -> bool {
            min.x - tol <= placed.center[0] + placed.half[0]
                && placed.center[0] - placed.half[0] <= max.x + tol
                && min.y - tol <= placed.center[1] + placed.half[1]
                && placed.center[1] - placed.half[1] <= max.y + tol
                && min.z - tol <= placed.center[2] + placed.half[2]
                && placed.center[2] - placed.half[2] <= max.z + tol
        };
        // Whether the surfaces under two boxes of normals can face each other
        let facing = by_facing && !self.normals.is_empty() && !other.normals.is_empty();
        let can_face = |mine: &(Vector3<Float>, Vector3<Float>), theirs: &Placed| -> bool {
            let low = core::array::from_fn(|i| theirs.center[i] - theirs.half[i]);
            let high = core::array::from_fn(|i| theirs.center[i] + theirs.half[i]);
            least_dot(&mine.0, &mine.1, &low, &high) < -FACING_COSINE
        };
        // Only the items are asked whether they face: a node holds enough of
        // a mesh to face every way, and asking it cost more than it saved
        let carried = |node: usize| -> Placed {
            let box_of = &other.nodes[node];
            carry(&box_of.aabb_min, &box_of.aabb_max, true)
        };

        // Each pair goes on the stack with `other`'s node already carried
        // over, so that walking down this tree against one node of the other
        // carries that node once rather than at every step down
        let mut stack = Vec::with_capacity(64);
        stack.push((0, 0, carried(0)));
        while let Some((i, j, placed)) = stack.pop() {
            let mine = &self.nodes[i];
            if !near(&mine.aabb_min, &mine.aabb_max, &placed) {
                continue;
            }
            let theirs = &other.nodes[j];

            let descend_mine = match (mine.count > 0, theirs.count > 0) {
                (true, true) => {
                    let mut their_boxes = [(0, placed, placed); LEAF_SIZE];
                    for (slot, &face) in their_boxes
                        .iter_mut()
                        .zip(other.face_indices[theirs.start..theirs.start + theirs.count].iter())
                    {
                        let (min, max) = &other.face_aabbs[face];
                        let way = if facing {
                            let (lo, hi) = &other.normals[face];
                            carry(lo, hi, false)
                        } else {
                            placed
                        };
                        *slot = (face, carry(min, max, true), way);
                    }
                    for &my_face in self.face_indices[mine.start..mine.start + mine.count].iter() {
                        let (min, max) = &self.face_aabbs[my_face];
                        for (their_face, placed, way) in their_boxes[..theirs.count].iter() {
                            if near(min, max, placed)
                                && (!facing || can_face(&self.normals[my_face], way))
                            {
                                visit(self.item(my_face), other.item(*their_face));
                            }
                        }
                    }
                    continue;
                }
                // Descend whichever side is not a leaf, or the larger of two
                // that are not, so that the two halves of a pair shrink together
                (true, false) => false,
                (false, true) => true,
                (false, false) => {
                    let my_size = (mine.aabb_max - mine.aabb_min).sum();
                    let their_size = (theirs.aabb_max - theirs.aabb_min).sum();
                    my_size >= their_size
                }
            };
            if descend_mine {
                stack.push((i + 1, j, placed));
                stack.push((mine.right, j, placed));
            } else {
                for child in [j + 1, theirs.right] {
                    stack.push((i, child, carried(child)));
                }
            }
        }
    }

    /// Returns the indices of all faces reaching to within `tol` of the plane
    /// through `point` with normal `normal`, on the side the normal points away
    /// from -- i.e. every face that can hold a vertex inside that halfspace.
    ///
    /// The faces are a superset of the ones actually reaching in, since the test
    /// is on AABBs, so a scan filtered through this stays exact.
    pub fn collect_below_plane(
        &self,
        normal: &Vector3<Float>,
        point: &Vector3<Float>,
        tol: Float,
    ) -> Vec<usize> {
        let mut result = vec![];
        if self.nodes.is_empty() {
            return result;
        }

        // How far the deepest corner of an AABB reaches past the plane. That
        // corner takes the min extent on the axes the normal points along and
        // the max extent on the rest; if it clears the plane, the whole box does
        let depth = |min: &Vector3<Float>, max: &Vector3<Float>| {
            let mut corner = Vector3::zeros();
            for axis in 0..3 {
                corner[axis] = if normal[axis] >= 0. {
                    min[axis]
                } else {
                    max[axis]
                };
            }
            (corner - point).dot(normal)
        };

        let mut stack = vec![0];
        while let Some(i) = stack.pop() {
            let node = &self.nodes[i];
            if depth(&node.aabb_min, &node.aabb_max) > tol {
                continue;
            }
            if node.count > 0 {
                for i_face in self.face_indices[node.start..node.start + node.count].iter() {
                    let (min, max) = &self.face_aabbs[*i_face];
                    if depth(min, max) <= tol {
                        result.push(self.item(*i_face));
                    }
                }
            } else {
                stack.push(i + 1);
                stack.push(node.right);
            }
        }
        result
    }
}

#[cfg(test)]
mod bvh_tests {
    use na::{vector, Vector3};
    use rand::rng;
    use rand::Rng;

    use super::Bvh;
    use crate::types::Float;

    /// BVH queries return exactly the faces a brute-force AABB overlap test
    /// returns, on a random triangle soup with random query boxes
    #[test]
    fn matches_brute_force() {
        let mut rng = rng();

        let num_faces = 200;
        let mut vertices: Vec<Vector3<Float>> = vec![];
        let mut faces = vec![];
        for i in 0..num_faces {
            let base = vector![
                rng.random_range(-5.0..5.0),
                rng.random_range(-5.0..5.0),
                rng.random_range(-5.0..5.0)
            ];
            for _ in 0..3 {
                vertices.push(
                    base + vector![
                        rng.random_range(-0.5..0.5),
                        rng.random_range(-0.5..0.5),
                        rng.random_range(-0.5..0.5)
                    ],
                );
            }
            faces.push([3 * i, 3 * i + 1, 3 * i + 2]);
        }

        let bvh = Bvh::build(&vertices, &faces);

        for _ in 0..100 {
            let center = vector![
                rng.random_range(-6.0..6.0),
                rng.random_range(-6.0..6.0),
                rng.random_range(-6.0..6.0)
            ];
            let half = vector![
                rng.random_range(0.1..2.0),
                rng.random_range(0.1..2.0),
                rng.random_range(0.1..2.0)
            ];
            let qmin = center - half;
            let qmax = center + half;

            let mut expected: Vec<usize> = faces
                .iter()
                .enumerate()
                .filter(|(_, face)| {
                    let min = vertices[face[0]].inf(&vertices[face[1]]).inf(&vertices[face[2]]);
                    let max = vertices[face[0]].sup(&vertices[face[1]]).sup(&vertices[face[2]]);
                    !(min.x > qmax.x
                        || max.x < qmin.x
                        || min.y > qmax.y
                        || max.y < qmin.y
                        || min.z > qmax.z
                        || max.z < qmin.z)
                })
                .map(|(i, _)| i)
                .collect();

            let mut actual = bvh.collect_overlapping(&qmin, &qmax);
            expected.sort();
            actual.sort();
            assert_eq!(actual, expected);
        }
    }

    /// Plane queries return exactly the faces a brute-force test returns, and
    /// in particular never drop a face holding a vertex below the plane
    #[test]
    fn plane_query_matches_brute_force() {
        let mut rng = rng();

        let num_faces = 200;
        let mut vertices: Vec<Vector3<Float>> = vec![];
        let mut faces = vec![];
        for i in 0..num_faces {
            let base = vector![
                rng.random_range(-5.0..5.0),
                rng.random_range(-5.0..5.0),
                rng.random_range(-5.0..5.0)
            ];
            for _ in 0..3 {
                vertices.push(
                    base + vector![
                        rng.random_range(-0.5..0.5),
                        rng.random_range(-0.5..0.5),
                        rng.random_range(-0.5..0.5)
                    ],
                );
            }
            faces.push([3 * i, 3 * i + 1, 3 * i + 2]);
        }

        let bvh = Bvh::build(&vertices, &faces);
        let tol = 1e-8;

        for _ in 0..100 {
            let normal: Vector3<Float> = vector![
                rng.random_range(-1.0..1.0),
                rng.random_range(-1.0..1.0),
                rng.random_range(-1.0..1.0)
            ]
            .normalize();
            let point = vector![
                rng.random_range(-6.0..6.0),
                rng.random_range(-6.0..6.0),
                rng.random_range(-6.0..6.0)
            ];

            let mut expected: Vec<usize> = faces
                .iter()
                .enumerate()
                .filter(|(_, face)| {
                    let min = vertices[face[0]].inf(&vertices[face[1]]).inf(&vertices[face[2]]);
                    let max = vertices[face[0]].sup(&vertices[face[1]]).sup(&vertices[face[2]]);
                    let mut corner = Vector3::zeros();
                    for axis in 0..3 {
                        corner[axis] = if normal[axis] >= 0. { min[axis] } else { max[axis] };
                    }
                    (corner - point).dot(&normal) <= tol
                })
                .map(|(i, _)| i)
                .collect();

            let mut actual = bvh.collect_below_plane(&normal, &point, tol);
            expected.sort();
            actual.sort();
            assert_eq!(actual, expected);

            // Every vertex below the plane is carried by a returned face
            for (i, face) in faces.iter().enumerate() {
                if face
                    .iter()
                    .any(|&v| (vertices[v] - point).dot(&normal) <= tol)
                {
                    assert!(actual.contains(&i));
                }
            }
        }
    }

    /// Building and querying an empty mesh does not panic
    #[test]
    fn empty_mesh() {
        let bvh = Bvh::build(&[], &[]);
        assert!(bvh
            .collect_overlapping(&Vector3::zeros(), &Vector3::zeros())
            .is_empty());
        assert!(bvh
            .collect_below_plane(&Vector3::z(), &Vector3::zeros(), 1e-8)
            .is_empty());
    }
}
