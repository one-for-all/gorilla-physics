//! Contacts between two meshes.

use na::{Isometry3, Point3, UnitVector3, Vector3};

use crate::{
    collision::bvh::{faces, faces_normal, Bvh},
    hybrid::{
        collision::shared::{
            edge_edge_contact, point_triangle_contact, push_welded, support_polygon, Aabb,
            Contact, DeepContact, MeshEdge, CONTACT_TOLERANCE, SUPPORT_DIRECTIONS,
        },
        visual::rigid_mesh::RigidMesh,
    },
    types::Float,
};

/// How closely two contact normals have to agree, as the cosine of the angle
/// between them, for their contacts to belong to the same patch.
///
/// About eight degrees, which is wide enough to gather the normals of one flat
/// patch -- they differ only by the rounding in normalizing each face -- and of
/// the gently varying ones a curved surface makes, while still splitting the two
/// walls of a groove into the separate patches they are.
const NORMAL_CLUSTER_COSINE: Float = 0.99;

/// Collision detection between two meshes
/// Returns a list of contacts in world frame, whose normals point from mesh 1 to
/// mesh 2
///
/// `iso1` and `iso2` take each mesh from its own frame to world. Everything runs
/// in mesh 1's frame: only the features of mesh 2 that come near mesh 1 are
/// brought into it, rather than transforming (and re-BVH-ing) either mesh, the
/// same way `mesh_halfspace_collide` moves the plane instead of the mesh.
///
/// Three kinds of contact are found, none of which covers another: a vertex of
/// mesh 2 resting on a face of mesh 1, a vertex of mesh 1 resting on a face of
/// mesh 2, and an edge of one crossing an edge of the other. Two boxes meeting
/// face to face touch only at vertices, one resting a corner on the other's
/// broad face touches at that one vertex with no vertex of the other anywhere
/// near it, and two bars laid across each other touch at neither -- only where
/// their edges cross.
///
/// Contact is a proximity test, as it is for the cuboid corners in
/// `mesh_cuboid_collide`: a feature counts once it comes within
/// `CONTACT_TOLERANCE` of the other mesh's surface. Neither mesh has the cheap
/// inside test a cuboid does, so a mesh driven clean through another in one step
/// -- far enough that no feature is left near a surface -- reports nothing. The
/// contact has to be caught on approach rather than recovered from afterwards.
/// What is caught on approach carries the distance still between the two as
/// its [`Contact::gap`], so that being within tolerance does not also mean
/// being held a tolerance apart.
///
/// Two faces meeting flat put every vertex and every edge crossing in the
/// overlap into contact at once, which is a row of the contact QP each, so the
/// contacts are reduced to the corners of the patches they form -- see
/// [`reduce_to_support_polygons`].
pub fn mesh_mesh_collide(
    mesh1: &RigidMesh,
    iso1: &Isometry3<Float>,
    mesh2: &RigidMesh,
    iso2: &Isometry3<Float>,
) -> Vec<Contact> {
    mesh_mesh_collide_within(mesh1, iso1, mesh2, iso2, CONTACT_TOLERANCE)
}

/// [`mesh_mesh_collide`] across a band of `tol` rather than the whole of
/// `CONTACT_TOLERANCE`: a feature counts as in contact once it is within `tol`
/// of the other mesh.
///
/// Since every contact carries the gap it was found across, the band only
/// decides what is caught in time, not where the two come to rest; a caller
/// that knows how little the two can close in a step can search a narrower
/// one, and the cost falls steeply with it on a finely faceted mesh.
///
/// Each kind of contact is a walk of one mesh's BVH against the other's -- its
/// faces against the other's corners, its corners against the other's faces,
/// its edges against the other's edges, every one of them built once per mesh
/// (see [`RigidMesh::contact_features`]) -- so what a call costs follows the
/// features that are actually near each other. The pairs each walk turns up
/// are taken in order of the features' own numbering rather than the order the
/// trees happen to give them in, so that which of two coincident contacts the
/// weld keeps does not depend on how either tree was split.
pub fn mesh_mesh_collide_within(
    mesh1: &RigidMesh,
    iso1: &Isometry3<Float>,
    mesh2: &RigidMesh,
    iso2: &Isometry3<Float>,
    tol: Float,
) -> Vec<Contact> {
    mesh_mesh_collide_cached(mesh1, iso1, mesh2, iso2, tol, None)
}

/// What a walk between two meshes turned up near each other, kept for the
/// next call between the same two to start from -- see
/// [`mesh_mesh_collide_cached`].
#[derive(Clone, Debug, Default)]
pub struct MeshPairCache {
    /// Whose features these are: `MeshFeatures::id`, mesh 1's then mesh 2's
    ids: (u64, u64),
    /// Mesh 2 in mesh 1's frame when they were found; `None` until they are
    relative: Option<Isometry3<Float>>,
    /// How far apart they were looked for
    reach: Float,
    /// Whether the walk looked further than it was asked, and kept the pairs
    /// that do not face as well as those that do, to be used again; one that
    /// did not holds only for the pose it was walked in
    kept: bool,
    /// How many calls since the walk
    calls: usize,
    /// The pairs each walk turned up, in order
    face_corner: Vec<(usize, usize)>,
    corner_face: Vec<(usize, usize)>,
    edge_edge: Vec<(usize, usize)>,
}

/// How much further than asked a walk kept for reuse looks, as a share of
/// what was asked: the room the two have to move before it is walked again.
const CACHE_MARGIN: Float = 1.;

/// A ball around every point lying both within `r1` of `c1` and within `r2`
/// of `c2` -- the lens two balls overlap in -- or `None` if they do not
///
/// Cut by the plane the two spheres meet in, the lens is a cap of each ball,
/// and while neither cap is more than half its ball both fit in the ball
/// around the circle they meet in. Otherwise the smaller ball holds it.
pub(crate) fn lens(c1: &Vector3<Float>, r1: Float, c2: &Vector3<Float>, r2: Float) -> Option<(Vector3<Float>, Float)> {
    let d = (c2 - c1).norm();
    if d >= r1 + r2 {
        return None;
    }
    let smaller = if r1 <= r2 { (*c1, r1) } else { (*c2, r2) };
    if d <= (r1 - r2).abs() {
        return Some(smaller);
    }
    // From c1 to the plane the spheres meet in, along the line to c2
    let a = (d * d + r1 * r1 - r2 * r2) / (2. * d);
    if a < 0. || a > d {
        return Some(smaller);
    }
    Some((c1 + (c2 - c1) * (a / d), (r1 * r1 - a * a).max(0.).sqrt()))
}

impl MeshPairCache {
    /// How far any point of mesh 2 that is now within `tol` of mesh 1 can
    /// have moved, in mesh 1's frame, since the walk kept here -- `None` if
    /// there is none, or it was of other features
    ///
    /// Such a point is now within mesh 1's sphere grown by `tol`, and within
    /// mesh 2's, so within the lens the two overlap in (see [`lens`]). Two
    /// gears in mesh overlap in a lens a fraction of either across, around
    /// where their pitch circles touch -- which is very nearly where the one
    /// rolls on the other, and so very nearly still. The chord the turn since
    /// sweeps across that lens, and how far its centre has moved, bound it.
    fn moved_since(
        &self,
        ids: (u64, u64),
        now: &Isometry3<Float>,
        spheres: [(&Vector3<Float>, Float); 2],
        tol: Float,
    ) -> Option<Float> {
        let then = self.relative?;
        if self.ids != ids {
            return None;
        }
        let [(c1, r1), (c2, r2)] = spheres;
        let Some((center, radius)) = lens(c1, r1 + tol, &(now * Point3::from(*c2)).coords, r2) else {
            // Nothing of mesh 2 can be within reach of mesh 1 at all
            return Some(0.);
        };
        // Where a point of mesh 2 now at `center` was then
        let back = then * now.inverse();
        let turn = back.rotation.angle();
        let center_moved = ((back * Point3::from(center)).coords - center).norm();
        Some(2. * (turn / 2.).sin() * radius + center_moved)
    }
}

/// [`mesh_mesh_collide_within`], starting from what the last call between the
/// same two meshes found, in `cache`, when that still holds -- and leaving
/// what this one found there for the next.
///
/// Walking both trees costs a step more than anything else between two gears
/// in mesh, and from one step to the next it turns up nearly the same pairs.
/// So a walk kept for reuse looks further than asked -- `CACHE_MARGIN` times
/// as far again -- and keeps every pair it finds, facing or not, since the
/// two may turn until they do; the next calls use its pairs instead of
/// walking again, for as long as nothing of mesh 2 can have moved into reach
/// from outside what it looked across (see [`MeshPairCache::moved_since`]).
/// Two at rest walk once. Two turning so fast that a kept walk would not
/// outlast the next step are walked across `tol` alone, every step, as if
/// nothing were kept.
///
/// The contacts are the same either way: the pairs kept are a superset of
/// those a walk at `tol` would turn up, each is held to the same tests --
/// whether it faces among them -- and they are taken in the same order.
pub fn mesh_mesh_collide_cached(
    mesh1: &RigidMesh,
    iso1: &Isometry3<Float>,
    mesh2: &RigidMesh,
    iso2: &Isometry3<Float>,
    tol: Float,
    cache: Option<&mut MeshPairCache>,
) -> Vec<Contact> {
    // Mesh 2's frame to mesh 1's, which is the frame the rest of this works in
    let mesh2_to_1 = iso1.inverse() * iso2;

    // Early-out: contact requires the two boxes, one grown by tol, to overlap.
    // Asked before anything else, so that a pair of meshes that never come
    // near each other never has its features built.
    let aabb1 = Aabb::of_mesh(mesh1).inflated(tol);
    let aabb2 = Aabb::of_mesh(mesh2).transformed(&mesh2_to_1);
    if !aabb1.overlaps(&aabb2) {
        return vec![];
    }

    let features1 = mesh1.contact_features();
    let features2 = mesh2.contact_features();
    let ids = (features1.id, features2.id);
    let spheres = [
        (&features1.center, features1.radius),
        (&features2.center, features2.radius),
    ];
    let mut uncached = MeshPairCache::default();
    let keeping = cache.is_some();
    let cache = cache.unwrap_or(&mut uncached);

    let moved = cache.moved_since(ids, &mesh2_to_1, spheres, tol);
    let holds = cache.kept && moved.is_some_and(|moved| tol + moved <= cache.reach);
    if holds {
        cache.calls += 1;
    } else {
        // Whether a walk kept now would outlast the next step, going by how
        // far the two moved a call on average since the last one
        let margin = CACHE_MARGIN * tol;
        let lasts = moved.is_none_or(|moved| 2. * moved / (cache.calls + 1) as Float <= margin);
        let kept = keeping && lasts;
        cache.ids = ids;
        cache.relative = Some(mesh2_to_1);
        cache.reach = if kept { tol + margin } else { tol };
        cache.kept = kept;
        cache.calls = 0;
        let reach = cache.reach;
        let walk = |mine: &Bvh, theirs: &Bvh, pairs: &mut Vec<(usize, usize)>, swap: bool| {
            pairs.clear();
            let mut found = |a, b| pairs.push(if swap { (b, a) } else { (a, b) });
            if kept {
                mine.visit_all_near_pairs(theirs, &mesh2_to_1, reach, &mut found);
            } else {
                mine.visit_near_pairs(theirs, &mesh2_to_1, reach, &mut found);
            }
            pairs.sort_unstable();
            pairs.dedup();
        };
        // A corner of mesh 2 over a face of mesh 1; a corner of mesh 1 over a
        // face of mesh 2, kept face first like the other; an edge of one
        // crossing an edge of the other
        walk(&features1.face_bvh, &features2.corner_bvh, &mut cache.face_corner, false);
        walk(&features1.corner_bvh, &features2.face_bvh, &mut cache.corner_face, true);
        walk(&features1.edge_bvh, &features2.edge_bvh, &mut cache.edge_edge, false);
    }

    let tol_sq = tol * tol;
    let rotation = mesh2_to_1.rotation.to_rotation_matrix();
    let into_1 = |point: &Vector3<Float>| (mesh2_to_1 * Point3::from(*point)).coords;
    let mut contacts = vec![];

    // A corner of mesh 2 over a face of mesh 1, whose outward normal already
    // runs from mesh 1 towards mesh 2
    for &(i_face, i_corner) in cache.face_corner.iter() {
        let Some(normal) = features1.face_normals[i_face] else {
            continue;
        };
        if !faces_normal(&features2.corner_facing[i_corner], &(rotation.inverse() * normal)) {
            continue;
        }
        let point = into_1(&mesh2.vertices[features2.corners[i_corner]]);
        let face = mesh1.faces[i_face].map(|i| mesh1.vertices[i]);
        let guards = &features1.face_guards[i_face];
        if let Some(found) = vertex_face_contact(&point, &face, &normal, guards, 1., tol_sq) {
            push_welded(&mut contacts, found);
        }
    }

    // A corner of mesh 1 over a face of mesh 2, whose normal runs the other way
    for &(i_face, i_corner) in cache.corner_face.iter() {
        let Some(normal) = features2.face_normals[i_face] else {
            continue;
        };
        let normal = rotation * normal;
        if !faces_normal(&features1.corner_facing[i_corner], &normal) {
            continue;
        }
        let point = mesh1.vertices[features1.corners[i_corner]];
        let face = mesh2.faces[i_face].map(|i| into_1(&mesh2.vertices[i]));
        let guards = features2.face_guards[i_face].map(|guard| guard.map(|n| rotation * n));
        if let Some(found) = vertex_face_contact(&point, &face, &normal, &guards, -1., tol_sq) {
            push_welded(&mut contacts, found);
        }
    }

    // An edge of one crossing an edge of the other
    for &(i_edge1, i_edge2) in cache.edge_edge.iter() {
        if !faces(&features1.edge_facing[i_edge1], &features2.edge_facing[i_edge2], &rotation) {
            continue;
        }
        let edge1 = features1.edges[i_edge1].placed(mesh1, None);
        let edge2 = features2.edges[i_edge2].placed(mesh2, Some(&mesh2_to_1));
        let [a, b] = &edge1.ends;
        let [c, d] = &edge2.ends;
        let Some(found) = edge_edge_contact((a, b), &edge1.outward, (c, d), tol_sq) else {
            continue;
        };
        push_welded(&mut contacts, judged_through(found, &edge1, &edge2));
    }

    // Back out to world frame
    reduce_to_support_polygons(contacts)
        .into_iter()
        .map(|contact| contact.transformed(iso1))
        .collect()
}

/// How much nearer the plane of a face across a convex edge a vertex has to
/// be, than the face it is behind, to leave through that one instead: rounding,
/// so that two faces it is all but equally deep behind both keep it rather
/// than each handing it to the other. See `vertex_face_contact`.
const GUARD_MARGIN: Float = 1e-12;

/// The contact of a vertex with a face, if it lies over the face and within
/// `tol` of it: at the vertex, along the face's outward normal turned by
/// `sign`, as deep as the vertex is below the face
///
/// `sign` is +1 when the face's outward normal already points the way the
/// reported normal should -- from mesh 1 to mesh 2 -- and -1 when it points
/// back the other way. How deep the vertex is does not depend on it: below
/// the face is inside that face's mesh either way.
///
/// A vertex behind the face is a contact with it only if the face is the
/// nearest way out. `guards` are the outward normals, in the same frame, of
/// the faces across this one's convex edges -- the other sides of a corner of
/// the solid -- and a vertex nearer the plane of one of those than this one's
/// leaves through that face instead, or is not inside at all (in front of
/// it, in the wedge beyond the corner). Every face it is behind reports it,
/// at the same point, and the weld keeps whichever came first; held along a
/// face it is not nearest to, it pushes the wrong way. Two gears in mesh do
/// exactly this at every tooth tip: a vertex of the mating flank sinks a few
/// micrometres -- within the slop -- into the corner where the tip meets the
/// tooth's flank, a little nearer the flank than the tip. Held along the tip's
/// normal, which points nowhere the pair can turn, it locked them; along the
/// flank's it is the contact the two drive each other through.
fn vertex_face_contact(
    point: &Vector3<Float>,
    face: &[Vector3<Float>; 3],
    normal: &Vector3<Float>,
    guards: &[Option<Vector3<Float>>; 3],
    sign: Float,
    tol_sq: Float,
) -> Option<DeepContact> {
    let (_closest, offset) = point_triangle_contact(point, face, tol_sq)?;
    let depth = -offset.dot(normal);
    if depth > 0. {
        // Each guard's plane passes through its edge, which starts at the
        // corner of the same number
        for (corner, guard) in face.iter().zip(guards.iter()) {
            if guard.is_some_and(|guard| (point - corner).dot(&guard) > GUARD_MARGIN - depth) {
                return None;
            }
        }
    }
    Some(DeepContact {
        contact: Contact::new(*point, UnitVector3::new_normalize(sign * normal)),
        depth,
    })
}

/// Below this, two edges are touching rather than apart or through each other,
/// and the line between them says nothing about which way is out.
const EDGE_TOUCHING: Float = 1e-9;

/// An edge-edge contact, with whether the two edges are through each other
/// settled by the faces that carry each of them rather than by the sign of the
/// gap along their summed normal.
///
/// `edge_edge_contact` orients the common perpendicular out of the first mesh
/// by that sum, and calls the pair deep when the second edge sits back along
/// it. On a finely faceted curve -- the chamfered rim of a gear tooth -- the
/// sum can stand nearly square on the perpendicular, so edges up to the whole
/// tolerance *apart* came out deep, with their normal pointing back into the
/// first mesh. A deep contact is held where it is, so two gears in mesh were
/// held by thirty of them and could not turn at all.
///
/// The pair is through each other only if each edge's closest point lies
/// inside the other mesh at the other edge -- see [`MeshEdge::has_inside`]. Otherwise they are apart, and the
/// normal runs from the first edge to the second, the distance between them
/// being the gap. Edges all but touching keep what `edge_edge_contact` said,
/// since that is the case its orientation rule exists for: a body at rest on
/// another, where the gap is too small to point anywhere.
fn judged_through(found: DeepContact, edge1: &MeshEdge, edge2: &MeshEdge) -> DeepContact {
    // From the first edge's closest point to the second's: the perpendicular
    // `found` runs along, back by its depth
    let offset = -found.depth * found.contact.normal.into_inner();
    let distance = offset.norm();
    if distance < EDGE_TOUCHING {
        return found;
    }

    let through = edge1.has_inside(&offset) && edge2.has_inside(&-offset);
    let normal = UnitVector3::new_unchecked(offset / distance);
    let (normal, depth) = if through {
        (-normal, distance)
    } else {
        (normal, -distance)
    };
    DeepContact {
        contact: Contact::new(found.contact.point, normal),
        depth,
    }
}

/// Cut each patch of contacts down to the corners of the polygon supporting it
///
/// The contacts are grouped by normal first. A single patch would do for two
/// meshes meeting on one pair of faces, but a mesh sitting in a groove or a
/// corner of another rests on two or three faces at once, and reducing those
/// together would keep the corners of the union and drop whole faces' worth of
/// contact -- the ones holding the body sideways. Each group is reduced in its
/// own tangent plane by [`support_polygon`], so every face that is in contact
/// keeps its own support polygon.
fn reduce_to_support_polygons(contacts: Vec<DeepContact>) -> Vec<Contact> {
    // Too few to be worth grouping: nothing can be dropped anyway
    if contacts.len() <= SUPPORT_DIRECTIONS + 1 {
        return contacts.into_iter().map(DeepContact::into_contact).collect();
    }

    // Group by normal. The running sum of a group's normals is what a candidate
    // is compared against, rather than the first normal to land in it, so that
    // the direction a group stands for is the middle of the ones it holds.
    let mut patches: Vec<(Vector3<Float>, Vec<usize>)> = vec![];
    for (i, held) in contacts.iter().enumerate() {
        let found = patches
            .iter_mut()
            .find(|(sum, _)| sum.dot(&held.contact.normal) > NORMAL_CLUSTER_COSINE * sum.norm());
        match found {
            Some((sum, members)) => {
                *sum += held.contact.normal.into_inner();
                members.push(i);
            }
            None => patches.push((held.contact.normal.into_inner(), vec![i])),
        }
    }

    let mut reduced = vec![];
    for (sum, members) in patches.iter() {
        if members.len() <= SUPPORT_DIRECTIONS + 1 {
            reduced.extend(members.iter().map(|&i| contacts[i].into_contact()));
            continue;
        }

        let patch = members
            .iter()
            .map(|&i| (i, contacts[i].contact.point, contacts[i].depth));
        let normal = UnitVector3::new_normalize(*sum);
        reduced.extend(
            support_polygon(&normal, patch)
                .into_iter()
                .map(|i| contacts[i].into_contact()),
        );
    }

    reduced
}

#[cfg(test)]
mod tests {
    use na::{vector, Isometry3, Point3, Translation3, UnitQuaternion, Vector3};

    use crate::{
        assert_close, assert_vec_close,
        hybrid::{
            collision::{
                mesh_mesh::mesh_mesh_collide,
                shared::{MESH_CONTACT_SLOP, MESH_PUSH_OUT_MAX, SUPPORT_DIRECTIONS},
            },
            visual::rigid_mesh::RigidMesh,
        },
        types::Float,
        PI,
    };

    /// A box mesh of the given full extents, centred on its own origin, wound
    /// so that every face normal points out of it
    fn box_mesh(w: Float, d: Float, h: Float) -> RigidMesh {
        let (x, y, z) = (w / 2., d / 2., h / 2.);
        let obj = format!(
            "v {mx} {my} {mz}\nv {x} {my} {mz}\nv {x} {y} {mz}\nv {mx} {y} {mz}\n\
             v {mx} {my} {z}\nv {x} {my} {z}\nv {x} {y} {z}\nv {mx} {y} {z}\n\
             f 1 3 2\nf 1 4 3\nf 5 6 7\nf 5 7 8\nf 1 2 6\nf 1 6 5\n\
             f 2 3 7\nf 2 7 6\nf 3 4 8\nf 3 8 7\nf 4 1 5\nf 4 5 8\n",
            mx = -x,
            my = -y,
            mz = -z
        );

        RigidMesh::new_from_obj(&obj)
    }

    /// A pyramid on a 0.4 m square base, its apex 1 m up, wound outward
    fn spike_mesh() -> RigidMesh {
        RigidMesh::new_from_obj(
            "v 0 0 1\nv -0.2 -0.2 0\nv 0.2 -0.2 0\nv 0.2 0.2 0\nv -0.2 0.2 0\n\
             f 1 2 3\nf 1 3 4\nf 1 4 5\nf 1 5 2\nf 2 3 4\nf 2 4 5\n",
        )
    }

    /// A mesh of flat square plates, each subdivided into an `n` by `n` grid of
    /// quads and wound so that its normals point along +z before `iso` puts it
    /// in place
    ///
    /// One face of a mesh only ever holds a handful of contacts, so it takes a
    /// tessellated one -- which is what a mesh off a CAD or scan pipeline is --
    /// for a flat contact to report the hundreds the reduction exists to cut.
    fn plates_mesh(plates: &[(Float, usize, Isometry3<Float>)]) -> RigidMesh {
        let mut vertices = String::new();
        let mut faces = String::new();
        let mut offset = 0;
        for &(size, n, iso) in plates.iter() {
            let at = |k: usize| size * (k as Float / n as Float - 0.5);
            for i in 0..=n {
                for j in 0..=n {
                    let p = iso * Point3::new(at(i), at(j), 0.);
                    vertices += &format!("v {} {} {}\n", p.x, p.y, p.z);
                }
            }

            // Wound anticlockwise seen from +z, so that both triangles of each
            // quad face the way the plate does
            let corner = |i: usize, j: usize| offset + i * (n + 1) + j + 1;
            for i in 0..n {
                for j in 0..n {
                    let (a, b) = (corner(i, j), corner(i + 1, j));
                    let (c, d) = (corner(i + 1, j + 1), corner(i, j + 1));
                    faces += &format!("f {a} {b} {c}\nf {a} {c} {d}\n");
                }
            }
            offset += (n + 1) * (n + 1);
        }

        RigidMesh::new_from_obj(&(vertices + &faces))
    }

    /// The same mesh with every face given its own copy of its three corners,
    /// sharing none of them
    ///
    /// Which is how a binary STL stores a mesh, and how a CAD exporter writes an
    /// OBJ that splits a vertex per material or per shading group -- an Onshape
    /// export of a two-tone part repeats about half of its vertices. The solid
    /// is exactly the same one: same faces, in the same order, over the same
    /// positions.
    fn split_vertices(mesh: &RigidMesh) -> RigidMesh {
        let mut split = mesh.clone();
        split.vertices = mesh
            .faces
            .iter()
            .flat_map(|face| face.map(|index| mesh.vertices[index]))
            .collect();
        split.faces = (0..mesh.faces.len())
            .map(|i| [3 * i, 3 * i + 1, 3 * i + 2])
            .collect();
        split.recompute_aabb();
        split
    }

    /// A mesh vertex reaching a face of the other mesh contacts it, with the
    /// normal running from the first mesh to the second, reported in world frame
    #[test]
    fn mesh_mesh_collide_finds_the_vertex_on_a_face() {
        let spike = spike_mesh();
        // A slab far wider than the pyramid, so that none of its own corners
        // come anywhere near the mesh: only the apex is in contact
        let slab = box_mesh(4., 4., 1.);

        // The apex off the diagonal the slab's bottom face is split along, so
        // that it lands squarely inside one triangle of it
        let spike_iso = Isometry3::translation(0.5, 0., 0.);
        let apex = vector![0.5, 0., 1.];

        // Bottom face at z = 1, i.e. resting on the apex
        let touching = Isometry3::translation(0., 0., 1.5);
        let contacts = mesh_mesh_collide(&spike, &spike_iso, &slab, &touching);
        assert_eq!(contacts.len(), 1);
        assert_vec_close!(contacts[0].point, apex, 1e-9);
        // Out of the spike and into the slab, i.e. the way the slab is pushed
        assert_vec_close!(*contacts[0].normal, vector![0., 0., 1.], 1e-9);

        // The apex just through the face still counts
        let sunk = Isometry3::translation(0., 0., 1.4995);
        assert_eq!(mesh_mesh_collide(&spike, &spike_iso, &slab, &sunk).len(), 1);

        // Clear of the apex, nothing
        let clear = Isometry3::translation(0., 0., 1.51);
        assert!(mesh_mesh_collide(&spike, &spike_iso, &slab, &clear).is_empty());

        // Nowhere near, nothing
        let away = Isometry3::translation(20., 0., 1.5);
        assert!(mesh_mesh_collide(&spike, &spike_iso, &slab, &away).is_empty());

        // The normal runs the other way round when the meshes are swapped
        let contacts = mesh_mesh_collide(&slab, &touching, &spike, &spike_iso);
        assert_eq!(contacts.len(), 1);
        assert_vec_close!(contacts[0].point, apex, 1e-9);
        assert_vec_close!(*contacts[0].normal, vector![0., 0., -1.], 1e-9);
    }

    /// Two extruded solids with their caps in one plane, as two gears in mesh
    /// are, the one's upright edge pressed through the other's wall. Each end of
    /// that edge crosses the rim of the wall, and that is what holds the two: the
    /// corner there lies in the plane of the cap however deep it sinks, so the
    /// vertex-face pass gives it up to the cap. A tilt of the size a CAD export
    /// leaves makes no difference, either way round.
    #[test]
    fn mesh_mesh_collide_holds_an_edge_through_a_wall_whose_cap_it_shares() {
        // The size of a tooth, since what a tilt moves scales with it
        let wall = box_mesh(0.01, 0.01, 0.005);
        let prism = box_mesh(0.002, 0.002, 0.005);
        let half_diagonal = (2e-6 as Float).sqrt();
        // Within the slop, and sunk far enough that the contact, halfway across,
        // does not weld to whatever the corner itself reports
        let depth = 4e-6;
        let at = |tilt: Vector3<Float>| {
            Isometry3::from_parts(
                Translation3::new(0.005 + half_diagonal - depth, 0., 0.),
                UnitQuaternion::from_scaled_axis(tilt)
                    * UnitQuaternion::from_euler_angles(0., 0., PI / 4.),
            )
        };
        let along_wall = |iso: &Isometry3<Float>| {
            mesh_mesh_collide(&wall, &Isometry3::identity(), &prism, iso)
                .into_iter()
                .filter(|contact| contact.normal.x > 0.99)
                .collect::<Vec<_>>()
        };

        let contacts = along_wall(&at(Vector3::zeros()));
        assert_eq!(contacts.len(), 2);
        for contact in contacts.iter() {
            assert_close!(contact.point.x, 0.005 - depth / 2., 1e-9);
            assert_close!(contact.point.z.abs(), 0.0025, 1e-9);
            assert_close!(contact.gap, MESH_CONTACT_SLOP - depth, 1e-9);
        }

        for size in [3e-9, 5e-6] {
            for tilt in [vector![size, 0., 0.], vector![0., size, 0.]] {
                assert!(!along_wall(&at(tilt)).is_empty(), "tilted by {tilt:?}");
                assert!(!along_wall(&at(-tilt)).is_empty(), "tilted by {:?}", -tilt);
            }
        }
    }

    /// A contact found within tolerance of touching carries the distance still
    /// left to close, so the solve can let the two close it; one through the
    /// face by more than the slop is pushed back out
    #[test]
    fn mesh_mesh_collide_reports_the_gap_left() {
        let spike = spike_mesh();
        let slab = box_mesh(4., 4., 1.);
        let spike_iso = Isometry3::translation(0.5, 0., 0.);

        // Apart: it may close the gap, and the slop past it
        let gap = 4e-4;
        let hovering = Isometry3::translation(0., 0., 1.5 + gap);
        let contacts = mesh_mesh_collide(&spike, &spike_iso, &slab, &hovering);
        assert_eq!(contacts.len(), 1);
        let allowed = gap + MESH_CONTACT_SLOP;
        assert!((contacts[0].gap - allowed).abs() < 1e-9, "{}", contacts[0].gap);

        // Within the slop: it may close what is left of it
        let within = MESH_CONTACT_SLOP / 2.;
        let resting = Isometry3::translation(0., 0., 1.5 - within);
        let contacts = mesh_mesh_collide(&spike, &spike_iso, &slab, &resting);
        assert_eq!(contacts.len(), 1);
        let allowed = MESH_CONTACT_SLOP - within;
        assert!((contacts[0].gap - allowed).abs() < 1e-9, "{}", contacts[0].gap);

        // Half a millimetre through: it is eased back out, at no more than
        // the cap a step
        let sunk = Isometry3::translation(0., 0., 1.4995);
        let contacts = mesh_mesh_collide(&spike, &spike_iso, &slab, &sunk);
        assert_eq!(contacts.len(), 1);
        assert!((contacts[0].gap + MESH_PUSH_OUT_MAX).abs() < 1e-12, "{}", contacts[0].gap);
    }

    /// The contact is the same one wherever in the world the pair sits: moving
    /// both meshes together carries the contact point and normal along with them
    #[test]
    fn mesh_mesh_collide_reports_contacts_in_world_frame() {
        let spike = spike_mesh();
        let slab = box_mesh(4., 4., 1.);
        let spike_iso = Isometry3::translation(0.5, 0., 0.);
        let slab_iso = Isometry3::translation(0., 0., 1.5);

        // Both meshes turned a quarter turn about x and moved off the origin
        let world = Isometry3::from_parts(
            Translation3::new(-3., 7., 2.),
            UnitQuaternion::from_axis_angle(&Vector3::x_axis(), PI / 2.),
        );
        let contacts = mesh_mesh_collide(&spike, &(world * spike_iso), &slab, &(world * slab_iso));
        assert_eq!(contacts.len(), 1);
        assert_vec_close!(
            contacts[0].point,
            (world * Point3::new(0.5, 0., 1.)).coords,
            1e-9
        );
        assert_vec_close!(*contacts[0].normal, world.rotation * Vector3::z(), 1e-9);
    }

    /// Two bars laid across each other touch only where their edges cross:
    /// neither one has a vertex over a face of the other
    #[test]
    fn mesh_mesh_collide_finds_the_edge_edge_points() {
        // A bar along x, its top face at z = 0.05
        let along_x = box_mesh(2., 0.1, 0.1);
        // A bar along y, laid across it with its bottom face 0.5 mm through
        let along_y = box_mesh(0.1, 2., 0.1);
        let across = Isometry3::translation(0., 0., 0.0995);

        let contacts = mesh_mesh_collide(&along_x, &Isometry3::identity(), &along_y, &across);

        // The four crossings of the bars' long top and bottom edges, and
        // nothing where the diagonals the two faces are triangulated along
        // cross them or each other: those are flat edges, and a crossing of
        // one lies inside the patch the four corners already hold up -- see
        // `FLAT_EDGE_COSINE`
        assert_eq!(contacts.len(), 4);
        for corner in [
            vector![0.05, 0.05, 0.04975],
            vector![0.05, -0.05, 0.04975],
            vector![-0.05, 0.05, 0.04975],
            vector![-0.05, -0.05, 0.04975],
        ] {
            assert!(
                contacts.iter().any(|c| (c.point - corner).norm() < 1e-9),
                "no contact at {corner:?}"
            );
        }
        // Every one of them pushes the upper bar up
        for contact in contacts.iter() {
            assert_vec_close!(*contact.normal, vector![0., 0., 1.], 1e-9);
        }

        // Lifted clear of the lower bar, nothing
        let lifted = Isometry3::translation(0., 0., 0.12);
        assert!(mesh_mesh_collide(&along_x, &Isometry3::identity(), &along_y, &lifted).is_empty());
    }

    /// A mesh that repeats its corners rather than sharing them contacts exactly
    /// as the same solid does when its faces share them
    ///
    /// Which way an edge faces out of its mesh is the sum of the normals of the
    /// faces carrying it, and reaching both of them means recognising that two
    /// faces name the same edge. Off the face's own vertex indices that fails on
    /// a mesh like this one -- neither face refers to the shared corners by the
    /// index the other used -- so each visit to an edge keeps a single face's
    /// normal. Where that is the side face's rather than the top face's it is
    /// square on the perpendicular the two edges contact along and says nothing
    /// about which way the contact pushes, leaving the sign to the gap between
    /// the edges: and two bodies already through each other, which is what a
    /// resting contact is, get a normal pointing *into* the mesh. The friction
    /// cone of a contact pointing one way and one pointing the other admits no
    /// relative velocity at all, so the two bodies weld and hang wherever they
    /// touched.
    ///
    /// The URDF this came off is a CAD export whose meshes repeat about half
    /// their vertices, and a printed block dropped on the corner of one of its
    /// links stuck to it in mid-air. Dropping the same block on the same part
    /// exported with its vertices shared did not.
    #[test]
    fn mesh_mesh_collide_reads_a_mesh_that_repeats_its_vertices_the_same_way() {
        // The crossed bars of `mesh_mesh_collide_finds_the_edge_edge_points`,
        // which touch only where their edges cross -- so every contact here is
        // one whose normal an edge's outward direction settles
        let along_x = box_mesh(2., 0.1, 0.1);
        let along_y = box_mesh(0.1, 2., 0.1);
        let across = Isometry3::translation(0., 0., 0.0995);

        let shared = mesh_mesh_collide(&along_x, &Isometry3::identity(), &along_y, &across);
        let repeated = mesh_mesh_collide(
            &split_vertices(&along_x),
            &Isometry3::identity(),
            &split_vertices(&along_y),
            &across,
        );

        assert_eq!(repeated.len(), shared.len());
        for contact in shared.iter() {
            let found = repeated
                .iter()
                .find(|it| (it.point - contact.point).norm() < 1e-9)
                .unwrap_or_else(|| panic!("no contact at {:?}", contact.point));
            assert_vec_close!(*found.normal, *contact.normal, 1e-9);
        }
        // Every one of them holds the upper bar up, rather than some of them
        // pulling it down through the lower one
        for contact in repeated.iter() {
            assert_vec_close!(*contact.normal, vector![0., 0., 1.], 1e-9);
        }
    }

    /// A tessellated plate landing flat on a face touches it at every one of its
    /// vertices, which is far more contact than the patch needs; what comes back
    /// is the corners of that patch, and the whole of it, not just the middle
    #[test]
    fn mesh_mesh_collide_reduces_a_flat_patch_to_its_support_polygon() {
        // 121 vertices, every one of them landing on the slab
        let plate = plates_mesh(&[(1., 10, Isometry3::identity())]);
        // Far wider than the plate, so that none of its own corners are near it
        let slab = box_mesh(4., 4., 1.);

        // The plate resting on the slab's top face at z = 0.5
        let contacts = mesh_mesh_collide(
            &slab,
            &Isometry3::identity(),
            &plate,
            &Isometry3::translation(0., 0., 0.5),
        );

        assert!(!contacts.is_empty());
        assert!(
            contacts.len() <= SUPPORT_DIRECTIONS + 1,
            "{} contacts survived the reduction",
            contacts.len()
        );

        // All one patch, so all one normal: out of the slab and into the plate
        for contact in contacts.iter() {
            assert_vec_close!(*contact.normal, vector![0., 0., 1.], 1e-9);
        }

        // The corners of the plate are what stops it rocking, so they are the
        // contacts that have to survive
        for corner in [
            vector![0.5, 0.5, 0.5],
            vector![0.5, -0.5, 0.5],
            vector![-0.5, 0.5, 0.5],
            vector![-0.5, -0.5, 0.5],
        ] {
            assert!(
                contacts.iter().any(|c| (c.point - corner).norm() < 1e-9),
                "no contact at {corner:?}"
            );
        }
    }

    /// A mesh in contact on two faces at once is reduced a patch at a time, so
    /// the face holding it sideways survives the face holding it up
    #[test]
    fn mesh_mesh_collide_reduces_each_contact_patch_separately() {
        // A floor at z = 0 and a wall at x = -0.5 facing along +x, both
        // tessellated finely enough to swamp either patch on their own
        let corner = plates_mesh(&[
            (2., 6, Isometry3::identity()),
            (
                2.,
                6,
                Isometry3::from_parts(
                    Translation3::new(-0.5, 0., 0.5),
                    UnitQuaternion::from_axis_angle(&Vector3::y_axis(), PI / 2.),
                ),
            ),
        ]);

        // A box filling the corner: its underside on the floor, its left face
        // against the wall
        let block = box_mesh(1., 2., 1.);
        let contacts = mesh_mesh_collide(
            &corner,
            &Isometry3::identity(),
            &block,
            &Isometry3::translation(0., 0., 0.5),
        );

        // Reduced, but to a support polygon per patch rather than one overall
        assert!(
            contacts.len() <= 2 * (SUPPORT_DIRECTIONS + 1),
            "{} contacts survived the reduction",
            contacts.len()
        );
        for held in [vector![0., 0., 1.], vector![1., 0., 0.]] {
            assert!(
                contacts.iter().any(|c| (*c.normal - held).norm() < 1e-6),
                "nothing left holding the block along {held:?}"
            );
        }
    }
}
