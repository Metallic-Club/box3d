//! Box3D, the 3D physics engine, compiled from this fork's C sources, behind the flat C interface in
//! `shim/metallic_box3d.h`.
//!
//! The shim fills Box3D's own definitions from their defaults in C, so these bindings never mirror Box3D's large
//! structs: every function takes scalars, ids stored as integers (0 is none), and the small `#[repr(C)]` structs below.
//! Everything is `unsafe` to call; a safe wrapper (Metallic's `metallic_physics`) keeps ids valid and calls from one
//! thread at a time per world.

#![no_std]
#![allow(non_camel_case_types)]

use core::ffi::{c_char, c_int, c_void};

/// A position and rotation: `q` is a unit quaternion (x, y, z, w).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct mb3_transform {
    /// The position.
    pub p: [f32; 3],
    /// The rotation (x, y, z, w).
    pub q: [f32; 4],
}

/// What a shape is made of. Where two shapes touch, their friction is the average of theirs weighted by their friction
/// weights, and their restitution likewise by their restitution weights (both weights 0: the plain average).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct mb3_material {
    /// Mass per unit volume.
    pub density: f32,
    /// Coulomb friction, usually 0 to 1.
    pub friction: f32,
    /// Bounciness, 0 to 1.
    pub restitution: f32,
    /// How much this shape's friction counts where it touches another.
    pub friction_weight: f32,
    /// How much this shape's restitution counts where it touches another.
    pub restitution_weight: f32,
}

/// Which shapes a shape meets: two collide when each one's category has a bit of the other's mask. Rays have the
/// category [`MB3_QUERY_BIT`] and meet every other category: a shape rays find has that bit in its mask, and no shape
/// has it in its category.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct mb3_filter {
    /// The groups the shape is in.
    pub category: u64,
    /// The groups it meets.
    pub mask: u64,
}

/// The category of rays: in the mask of every shape they may hit, in no shape's category.
pub const MB3_QUERY_BIT: u64 = 1 << 63;

/// A body that moved in the last step.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct mb3_move {
    /// The body's user data.
    pub user: u64,
    /// Where it is now.
    pub transform: mb3_transform,
    /// 1 when it fell asleep this step.
    pub fell_asleep: u8,
}

/// Where a ray hit a shape.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct mb3_ray_hit {
    /// The user data of the shape hit, or of its body when the shape has none.
    pub user: u64,
    /// The point hit.
    pub point: [f32; 3],
    /// The surface's normal there.
    pub normal: [f32; 3],
    /// How far along the ray, 0 to 1.
    pub fraction: f32,
}

/// Whether a ray may hit the body with user data `user`.
pub type mb3_accept_fn = unsafe extern "C" fn(context: *mut c_void, user: u64) -> bool;

/// A capsule for the character mover queries: its two hemispheres' centres, relative to the query's origin, and its
/// radius.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct mb3_capsule {
    /// The first hemisphere's centre.
    pub center1: [f32; 3],
    /// The second hemisphere's centre.
    pub center2: [f32; 3],
    /// The hemispheres' radius.
    pub radius: f32,
}

/// A plane between a capsule mover and a shape it touches, relative to the query's origin: the capsule's core point
/// `p` is clear of it when `dot(normal, p) >= offset`.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct mb3_mover_plane {
    /// The user data of the shape, or of its body when the shape has none.
    pub user: u64,
    /// The plane's normal, pointing at the mover.
    pub normal: [f32; 3],
    /// The plane's offset along its normal.
    pub offset: f32,
    /// The shape's closest point.
    pub point: [f32; 3],
}

/// A body that never moves.
pub const MB3_STATIC: c_int = 0;
/// A body moved by setting its velocity, unmoved by forces.
pub const MB3_KINEMATIC: c_int = 1;
/// A body moved by forces and collisions.
pub const MB3_DYNAMIC: c_int = 2;

/// Holds the two frames together.
pub const MB3_JOINT_WELD: c_int = 0;
/// Holds the frames' origins together; B turns within a cone about A's z axis and a twist about B's.
pub const MB3_JOINT_SPHERICAL: c_int = 1;
/// Holds the frames' origins together; B turns about A's z axis only.
pub const MB3_JOINT_REVOLUTE: c_int = 2;
/// B slides along A's x axis and does not turn.
pub const MB3_JOINT_PRISMATIC: c_int = 3;
/// Keeps the frames' origins `length` apart (or between `lower` and `upper`), as a spring or rigidly.
pub const MB3_JOINT_DISTANCE: c_int = 4;
/// Locks B's motion along each of A's axes in `lock[0..3]`, and its turning about all but A's z with `lock[3]`.
pub const MB3_JOINT_LOCK: c_int = 5;
/// Only stops the two bodies colliding.
pub const MB3_JOINT_FILTER: c_int = 6;

/// A joint between two bodies at a frame on each (in the body); fields its kind does not use are ignored.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct mb3_joint {
    /// One of the `MB3_JOINT_*` kinds.
    pub kind: c_int,
    /// The first body.
    pub body_a: u64,
    /// The second body.
    pub body_b: u64,
    /// The joint's frame on the first body.
    pub frame_a: mb3_transform,
    /// The joint's frame on the second body.
    pub frame_b: mb3_transform,
    /// Whether the two bodies still collide.
    pub collide: bool,
    /// A limit: a revolute's angle or a spherical's cone (`upper`, radians), a prismatic's translation, a distance
    /// joint's length.
    pub limit: bool,
    /// The limit's low end.
    pub lower: f32,
    /// The limit's high end.
    pub upper: f32,
    /// A spherical's twist limit (radians).
    pub twist_limit: bool,
    /// The twist limit's low end.
    pub twist_lower: f32,
    /// The twist limit's high end.
    pub twist_upper: f32,
    /// A spring towards `target` (a distance joint's towards `length`).
    pub spring: bool,
    /// The spring's stiffness, in cycles per second.
    pub hertz: f32,
    /// The spring's damping ratio.
    pub damping: f32,
    /// What the spring pulls towards: an angle or a translation.
    pub target: f32,
    /// A distance joint's rest length.
    pub length: f32,
    /// A motor along or about the joint's axis.
    pub motor: bool,
    /// The motor's speed.
    pub motor_speed: f32,
    /// The motor's most force or torque.
    pub motor_max: f32,
    /// [`MB3_JOINT_LOCK`]'s axes.
    pub lock: [bool; 4],
}

/// Told of a failed check just before the program stops: what was checked, and where. Returns nonzero to stop.
pub type mb3_assert_fcn =
    unsafe extern "C" fn(condition: *const c_char, file: *const c_char, line: c_int) -> c_int;

/// Told of what Box3D has to say: invalid input, a body that had to be stopped.
pub type mb3_log_fcn = unsafe extern "C" fn(message: *const c_char);

unsafe extern "C" {
    /// Sends Box3D's failed checks and messages, of every world, to these, called on whichever thread they come from.
    pub fn mb3_set_handlers(assert_fcn: mb3_assert_fcn, log_fcn: mb3_log_fcn);
    /// A world with `gravity`, stepped on `workers` threads (1: the caller's alone). 0 when it could not be made.
    pub fn mb3_world_create(gravity: *const f32, workers: u32) -> u32;
    /// Destroys `world` and everything in it.
    pub fn mb3_world_destroy(world: u32);
    /// Sets `world`'s gravity.
    pub fn mb3_world_set_gravity(world: u32, gravity: *const f32);
    /// How hard and how fast overlapping shapes are pushed apart: the contact stiffness in cycles per second, its
    /// damping ratio, and the most speed the push-out gives them (Box3D's defaults: 30, 10 and 3 m/s).
    pub fn mb3_world_set_contact_tuning(
        world: u32,
        hertz: f32,
        damping_ratio: f32,
        push_speed: f32,
    );
    /// Advances `world` by `dt` seconds in `sub_steps` sub-steps.
    pub fn mb3_world_step(world: u32, dt: f32, sub_steps: c_int);
    /// The bodies that moved in the last step: copies up to `capacity` into `out`, returns how many there are.
    pub fn mb3_world_moves(world: u32, out: *mut mb3_move, capacity: c_int) -> c_int;
    /// How many bodies are awake.
    pub fn mb3_world_awake_count(world: u32) -> c_int;
    /// The nearest shape along `translation` from `origin` whose body `accept` takes (every one when it is `None`),
    /// into `hit`. Returns whether there is one.
    pub fn mb3_world_cast_ray(
        world: u32,
        origin: *const f32,
        translation: *const f32,
        accept: Option<mb3_accept_fn>,
        context: *mut c_void,
        hit: *mut mb3_ray_hit,
    ) -> bool;
    /// The planes between `capsule` at `origin` and every shape it touches that `accept` takes: writes up to
    /// `capacity` into `out`, returns how many there are.
    pub fn mb3_world_collide_mover(
        world: u32,
        origin: *const f32,
        capsule: *const mb3_capsule,
        accept: Option<mb3_accept_fn>,
        context: *mut c_void,
        out: *mut mb3_mover_plane,
        capacity: c_int,
    ) -> c_int;
    /// How far (0 to 1) `capsule` at `origin` moves along `translation` before meeting a shape `accept` takes.
    pub fn mb3_world_cast_mover(
        world: u32,
        origin: *const f32,
        capsule: *const mb3_capsule,
        translation: *const f32,
        accept: Option<mb3_accept_fn>,
        context: *mut c_void,
    ) -> f32;
    /// Whether `capsule` at `origin` overlaps a shape `accept` takes.
    pub fn mb3_world_overlap_capsule(
        world: u32,
        origin: *const f32,
        capsule: *const mb3_capsule,
        accept: Option<mb3_accept_fn>,
        context: *mut c_void,
    ) -> bool;

    /// A body of `kind` ([`MB3_STATIC`], ...) at `at`, carrying `user`. 0 when it could not be made.
    pub fn mb3_body_create(world: u32, kind: c_int, at: *const mb3_transform, user: u64) -> u64;
    /// Destroys `body` and its shapes.
    pub fn mb3_body_destroy(body: u64);
    /// Makes `body` static, kinematic or dynamic.
    pub fn mb3_body_set_type(body: u64, kind: c_int);
    /// Moves `body` to `at` at once (a teleport).
    pub fn mb3_body_set_transform(body: u64, at: *const mb3_transform);
    /// Where `body` is.
    pub fn mb3_body_transform(body: u64, out: *mut mb3_transform);
    /// Sets `body`'s velocities.
    pub fn mb3_body_set_velocity(body: u64, linear: *const f32, angular: *const f32);
    /// `body`'s velocities.
    pub fn mb3_body_velocity(body: u64, linear: *mut f32, angular: *mut f32);
    /// Whether `body` is awake.
    pub fn mb3_body_is_awake(body: u64) -> bool;
    /// Wakes `body` or puts it to sleep.
    pub fn mb3_body_set_awake(body: u64, awake: bool);

    /// The mass of `body`, from its shapes' densities.
    pub fn mb3_body_mass(body: u64) -> f32;

    /// A box of half-extents `half` on `body`, placed at `local` in it (null: at its origin, unturned).
    pub fn mb3_shape_box(
        body: u64,
        local: *const mb3_transform,
        half: *const f32,
        material: *const mb3_material,
        filter: mb3_filter,
    ) -> u64;
    /// A sphere on `body`, centred at `local`'s position (null: its origin).
    pub fn mb3_shape_sphere(
        body: u64,
        local: *const mb3_transform,
        radius: f32,
        material: *const mb3_material,
        filter: mb3_filter,
    ) -> u64;
    /// The convex hull of `count` points (x, y, z each, 4 to 128 of them), placed at `local` in `body`.
    pub fn mb3_shape_hull(
        body: u64,
        local: *const mb3_transform,
        points: *const f32,
        count: c_int,
        material: *const mb3_material,
        filter: mb3_filter,
    ) -> u64;
    /// Says the hull `shape` stands for a cylinder along the X of `local`, `half_length` to each side: it rolls on its
    /// curved side as a true one does, whatever its number of facets.
    pub fn mb3_shape_set_round(
        shape: u64,
        local: *const mb3_transform,
        half_length: f32,
        radius: f32,
    );
    /// A triangle mesh for [`mb3_shape_mesh`]: `point_count` points (x, y, z each) and `triangle_count` triangles of
    /// three indices each, wound counter-clockwise seen from outside (a mesh collides on its front only). Points within
    /// `weld` of one another are made one (0: none). Null when it could not be made. Box3D copies the input; the mesh
    /// must outlive every shape made from it.
    pub fn mb3_mesh_create(
        points: *const f32,
        point_count: c_int,
        indices: *const i32,
        triangle_count: c_int,
        weld: f32,
    ) -> *mut c_void;
    /// Frees a mesh from [`mb3_mesh_create`] (null is ignored). No shape may still use it.
    pub fn mb3_mesh_destroy(mesh: *mut c_void);
    /// A shape on `body` that is `mesh` stretched by `scale` (3 floats) along the body's axes. Box3D collides a mesh
    /// only with spheres, capsules and hulls, and only on static bodies. 0 when it could not be made.
    pub fn mb3_shape_mesh(
        body: u64,
        mesh: *const c_void,
        scale: *const f32,
        material: *const mb3_material,
        filter: mb3_filter,
    ) -> u64;
    /// Gives `shape` user data of its own (not 0), which rays report in place of its body's.
    pub fn mb3_shape_set_user(shape: u64, user: u64);
    /// Destroys `shape`, updating its body's mass.
    pub fn mb3_shape_destroy(shape: u64);
    /// A joint as `def` says, in `world`. 0 when it could not be made.
    pub fn mb3_joint_create(world: u32, def: *const mb3_joint) -> u64;
    /// Destroys `joint`, waking its bodies.
    pub fn mb3_joint_destroy(joint: u64);
    /// Changes a revolute's, prismatic's or distance joint's motor: its speed and most force or torque.
    pub fn mb3_joint_set_motor(joint: u64, speed: f32, max: f32);
    /// A revolute's angle, a prismatic's translation, a distance joint's length.
    pub fn mb3_joint_measure(joint: u64) -> f32;
    /// Pushes `body` with `force` at world `point` (null: its centre of mass) and turns it with `torque` (null: none),
    /// in the world's axes, waking it.
    pub fn mb3_body_apply(body: u64, force: *const f32, point: *const f32, torque: *const f32);
    /// Gives `body` its shapes' mass, and a rotational inertia of at least `inertia` about each axis (0: its shapes'): a
    /// light body jointed between heavy ones is too much for the solver otherwise, and shakes. A body that is gone is
    /// passed over.
    pub fn mb3_body_steady(body: u64, inertia: f32);
    /// The world centre of mass of `body`, and its rotational inertia about it in its own axes (x, y, z).
    pub fn mb3_body_mass_data(body: u64, center: *mut f32, inertia: *mut f32);
    /// The inverse of `body`'s inertia about its centre of mass, in the world's axes, by columns (9 numbers): the change
    /// of its turning speed a torque makes in a second. All zero for a body no torque turns.
    pub fn mb3_body_inverse_inertia(body: u64, out: *mut f32);
    /// Changes the velocity of `body` at once by `impulse` (kg m/s, in the world's axes) at its centre of mass, waking
    /// it.
    pub fn mb3_body_apply_impulse(body: u64, impulse: *const f32);

    /// The nearest shape a convex shape meets moving along `translation`: the hull of `count` points (x, y, z each,
    /// relative to `origin`; 1 to 128) grown by `radius`. Only shapes `filter` lets the query meet and `accept` takes
    /// count, and shapes the cast starts in are passed over. Fills `hit` and returns whether there was one.
    pub fn mb3_world_cast_shape(
        world: u32,
        origin: *const f32,
        points: *const f32,
        count: c_int,
        radius: f32,
        translation: *const f32,
        filter: mb3_filter,
        accept: Option<mb3_accept_fn>,
        context: *mut c_void,
        hit: *mut mb3_ray_hit,
    ) -> bool;
    /// The user data of the shapes a convex shape (as for [`mb3_world_cast_shape`]) overlaps that `filter` lets the
    /// query meet and `accept` takes: writes up to `capacity` into `out` and returns how many there are. A body with
    /// several shapes may come more than once.
    pub fn mb3_world_overlap_shape(
        world: u32,
        origin: *const f32,
        points: *const f32,
        count: c_int,
        radius: f32,
        filter: mb3_filter,
        accept: Option<mb3_accept_fn>,
        context: *mut c_void,
        out: *mut u64,
        capacity: c_int,
    ) -> c_int;
    /// The user data of the shapes whose bounds may overlap the box from `lower` to `upper`, as
    /// [`mb3_world_overlap_shape`] gives them. A shape's bounds are a little larger than it.
    pub fn mb3_world_overlap_aabb(
        world: u32,
        lower: *const f32,
        upper: *const f32,
        filter: mb3_filter,
        accept: Option<mb3_accept_fn>,
        context: *mut c_void,
        out: *mut u64,
        capacity: c_int,
    ) -> c_int;
}

#[cfg(test)]
mod tests {
    extern crate std;

    use std::sync::Mutex;

    use super::*;

    /// Box3D's table of worlds is global and unlocked: the tests make and destroy theirs one at a time.
    static WORLDS: Mutex<()> = Mutex::new(());

    const MATERIAL: mb3_material = mb3_material {
        density: 1000.0,
        friction: 0.6,
        restitution: 0.0,
        friction_weight: 1.0,
        restitution_weight: 1.0,
    };
    /// Collides with its own kind, and rays find it.
    const SOLID: mb3_filter = mb3_filter {
        category: 1,
        mask: 1 | MB3_QUERY_BIT,
    };

    fn at(x: f32, y: f32) -> mb3_transform {
        mb3_transform {
            p: [x, y, 0.0],
            q: [0.0, 0.0, 0.0, 1.0],
        }
    }

    fn settle(world: u32) {
        for _ in 0..240 {
            unsafe { mb3_world_step(world, 1.0 / 60.0, 4) };
        }
    }

    fn height(body: u64) -> f32 {
        let mut out = mb3_transform::default();
        unsafe { mb3_body_transform(body, &mut out) };
        out.p[1]
    }

    /// A capsule mover standing on a floor beside a wall: it touches the floor (one plane, facing up), a cast into the
    /// wall stops short of it, one along the floor goes all the way, and it overlaps the wall only when put into it.
    /// The filter callback skips what it refuses.
    #[test]
    fn a_capsule_mover_collides_casts_and_overlaps() {
        let _worlds = WORLDS
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        unsafe extern "C" fn not_the_wall(_: *mut c_void, user: u64) -> bool {
            user != 2
        }
        unsafe {
            let world = mb3_world_create([0.0, -9.81, 0.0].as_ptr(), 1);
            // The floor's top at y = 0, the wall's face at x = 3.
            let floor = mb3_body_create(world, MB3_STATIC, &at(0.0, -0.5), 1);
            mb3_shape_box(
                floor,
                core::ptr::null(),
                [20.0, 0.5, 20.0].as_ptr(),
                &MATERIAL,
                SOLID,
            );
            let wall = mb3_body_create(world, MB3_STATIC, &at(4.0, 2.0), 2);
            mb3_shape_box(
                wall,
                core::ptr::null(),
                [1.0, 2.0, 20.0].as_ptr(),
                &MATERIAL,
                SOLID,
            );
            // 2 m tall, 0.5 m round, its feet on the floor.
            let capsule = mb3_capsule {
                center1: [0.0, 0.5, 0.0],
                center2: [0.0, 1.5, 0.0],
                radius: 0.5,
            };
            let origin = [0.0, 0.0, 0.0];
            let mut planes = [mb3_mover_plane::default(); 8];
            let count = mb3_world_collide_mover(
                world,
                origin.as_ptr(),
                &capsule,
                None,
                core::ptr::null_mut(),
                planes.as_mut_ptr(),
                8,
            );
            assert_eq!(count, 1, "{planes:?}");
            assert_eq!(planes[0].user, 1);
            assert!(planes[0].normal[1] > 0.99, "{:?}", planes[0]);
            // Into the wall: stops with the capsule's side at x = 3.
            let into = mb3_world_cast_mover(
                world,
                origin.as_ptr(),
                &capsule,
                [5.0, 0.0, 0.0].as_ptr(),
                None,
                core::ptr::null_mut(),
            );
            assert!((into * 5.0 - 2.5).abs() < 0.05, "{into}");
            // Skipping the wall, nothing stops it.
            let through = mb3_world_cast_mover(
                world,
                origin.as_ptr(),
                &capsule,
                [5.0, 0.0, 0.0].as_ptr(),
                Some(not_the_wall),
                core::ptr::null_mut(),
            );
            assert_eq!(through, 1.0);
            let above = [0.0, 0.02, 0.0];
            let clear = mb3_world_overlap_capsule(
                world,
                above.as_ptr(),
                &capsule,
                None,
                core::ptr::null_mut(),
            );
            assert!(!clear, "just above the floor, nothing overlaps");
            let inside = mb3_world_overlap_capsule(
                world,
                [3.2, 0.1, 0.0].as_ptr(),
                &capsule,
                None,
                core::ptr::null_mut(),
            );
            assert!(inside);
            assert!(!mb3_world_overlap_capsule(
                world,
                [3.2, 0.1, 0.0].as_ptr(),
                &capsule,
                Some(not_the_wall),
                core::ptr::null_mut(),
            ));
            mb3_world_destroy(world);
        }
    }

    /// A sphere and a box cast down onto a floor stop on it, past a box they start in; shapes overlap what they are
    /// in, and the bounds query finds what is near; an impulse sets a loose box moving.
    #[test]
    fn shapes_cast_and_overlap_and_impulses_push() {
        let _worlds = WORLDS
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        const QUERY: mb3_filter = mb3_filter {
            category: MB3_QUERY_BIT,
            mask: !MB3_QUERY_BIT,
        };
        unsafe extern "C" fn not_the_crate(_: *mut c_void, user: u64) -> bool {
            user != 2
        }
        unsafe {
            let world = mb3_world_create([0.0, 0.0, 0.0].as_ptr(), 1);
            // The floor's top at y = 0; a crate from y = 4 to 6 the casts start in.
            let floor = mb3_body_create(world, MB3_STATIC, &at(0.0, -0.5), 1);
            mb3_shape_box(
                floor,
                core::ptr::null(),
                [20.0, 0.5, 20.0].as_ptr(),
                &MATERIAL,
                SOLID,
            );
            let crate_ = mb3_body_create(world, MB3_STATIC, &at(0.0, 5.0), 2);
            mb3_shape_box(
                crate_,
                core::ptr::null(),
                [1.0, 1.0, 1.0].as_ptr(),
                &MATERIAL,
                SOLID,
            );

            let origin = [0.0, 5.0, 0.0];
            let down = [0.0, -10.0, 0.0];
            let mut hit = mb3_ray_hit::default();
            let centre = [0.0f32, 0.0, 0.0];
            let sphere = mb3_world_cast_shape(
                world,
                origin.as_ptr(),
                centre.as_ptr(),
                1,
                0.5,
                down.as_ptr(),
                QUERY,
                None,
                core::ptr::null_mut(),
                &mut hit,
            );
            assert!(sphere);
            assert_eq!(hit.user, 1, "the crate it starts in is passed over");
            assert!((hit.fraction * 10.0 - 4.5).abs() < 0.02, "{hit:?}");
            assert!(hit.normal[1] > 0.99, "{hit:?}");
            // A box half a metre tall stops with its bottom on the floor.
            let mut corners = [0.0f32; 24];
            for (i, corner) in corners.chunks_mut(3).enumerate() {
                corner[0] = if i & 1 == 0 { -0.5 } else { 0.5 };
                corner[1] = if i & 2 == 0 { -0.25 } else { 0.25 };
                corner[2] = if i & 4 == 0 { -0.5 } else { 0.5 };
            }
            let block = mb3_world_cast_shape(
                world,
                origin.as_ptr(),
                corners.as_ptr(),
                8,
                0.0,
                down.as_ptr(),
                QUERY,
                None,
                core::ptr::null_mut(),
                &mut hit,
            );
            assert!(block);
            assert!((hit.fraction * 10.0 - 4.75).abs() < 0.02, "{hit:?}");

            let mut found = [0u64; 4];
            let inside = mb3_world_overlap_shape(
                world,
                origin.as_ptr(),
                centre.as_ptr(),
                1,
                0.5,
                QUERY,
                None,
                core::ptr::null_mut(),
                found.as_mut_ptr(),
                4,
            );
            assert_eq!((inside, found[0]), (1, 2));
            let skipped = mb3_world_overlap_shape(
                world,
                origin.as_ptr(),
                centre.as_ptr(),
                1,
                0.5,
                QUERY,
                Some(not_the_crate),
                core::ptr::null_mut(),
                found.as_mut_ptr(),
                4,
            );
            assert_eq!(skipped, 0);
            let near = mb3_world_overlap_aabb(
                world,
                [-0.5, 3.5, -0.5].as_ptr(),
                [0.5, 4.5, 0.5].as_ptr(),
                QUERY,
                None,
                core::ptr::null_mut(),
                found.as_mut_ptr(),
                4,
            );
            assert_eq!((near, found[0]), (1, 2));
            // A shape whose mask lacks the query's category is never found.
            let unseen = mb3_world_overlap_aabb(
                world,
                [-0.5, 3.5, -0.5].as_ptr(),
                [0.5, 4.5, 0.5].as_ptr(),
                mb3_filter {
                    category: 1 << 62,
                    mask: !0,
                },
                None,
                core::ptr::null_mut(),
                found.as_mut_ptr(),
                4,
            );
            assert_eq!(unseen, 0);

            let loose = mb3_body_create(world, MB3_DYNAMIC, &at(10.0, 5.0), 3);
            mb3_shape_box(
                loose,
                core::ptr::null(),
                [0.5, 0.5, 0.5].as_ptr(),
                &MATERIAL,
                SOLID,
            );
            let mass = mb3_body_mass(loose);
            mb3_body_apply_impulse(loose, [2.0 * mass, 0.0, 0.0].as_ptr());
            let (mut linear, mut angular) = ([0.0f32; 3], [0.0f32; 3]);
            mb3_body_velocity(loose, linear.as_mut_ptr(), angular.as_mut_ptr());
            assert!((linear[0] - 2.0).abs() < 1e-4, "{linear:?}");
            mb3_world_destroy(world);
        }
    }

    /// A box dropped onto a static floor comes to rest on it, and a ray from above finds it.
    /// A cylinder thinned to a hair has no hull Box3D can work out: it is refused, where it used to stop the program or
    /// never come back.
    #[test]
    fn a_hull_thinned_to_a_hair_is_refused() {
        let _worlds = WORLDS
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        unsafe {
            let world = mb3_world_create([0.0, 0.0, 0.0].as_ptr(), 1);
            let body = mb3_body_create(world, MB3_STATIC, &at(0.0, 0.0), 1);
            let mut refused = 0;
            for half in [
                68.645065f32,
                101.082245,
                118.83013,
                224.42798,
                317.80325,
                385.94516,
            ] {
                let mut radius = 0.3f32;
                while radius > 0.0004 {
                    let points: [[f32; 3]; 32] = core::array::from_fn(|i| {
                        let angle = (i / 2) as f32 * core::f32::consts::TAU / 16.0;
                        let x = if i % 2 == 0 { -half } else { half };
                        [x, radius * angle.cos(), radius * angle.sin()]
                    });
                    let shape = mb3_shape_hull(
                        body,
                        core::ptr::null(),
                        points.as_ptr().cast(),
                        32,
                        &MATERIAL,
                        SOLID,
                    );
                    if shape == 0 {
                        refused += 1;
                        assert!(radius < 0.025, "{half} long, {radius} thick");
                    }
                    radius *= 0.97;
                }
            }
            assert!(refused > 0);
            mb3_world_destroy(world);
        }
    }

    #[test]
    fn a_box_falls_onto_the_floor_and_a_ray_finds_it() {
        let _worlds = WORLDS
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        unsafe {
            let world = mb3_world_create([0.0, -9.81, 0.0].as_ptr(), 1);
            assert_ne!(world, 0);
            let floor = mb3_body_create(world, MB3_STATIC, &at(0.0, 0.0), 1);
            assert_ne!(
                mb3_shape_box(
                    floor,
                    core::ptr::null(),
                    [10.0, 0.5, 10.0].as_ptr(),
                    &MATERIAL,
                    SOLID
                ),
                0
            );
            let falling = mb3_body_create(world, MB3_DYNAMIC, &at(0.0, 5.0), 2);
            assert_ne!(
                mb3_shape_box(
                    falling,
                    core::ptr::null(),
                    [0.5; 3].as_ptr(),
                    &MATERIAL,
                    SOLID
                ),
                0
            );
            settle(world);
            assert!(
                (height(falling) - 1.0).abs() < 0.05,
                "resting on the floor: {}",
                height(falling)
            );
            assert!((mb3_body_mass(falling) - 1000.0).abs() < 1.0);
            let mut hit = mb3_ray_hit::default();
            assert!(mb3_world_cast_ray(
                world,
                [0.0, 10.0, 0.0].as_ptr(),
                [0.0, -20.0, 0.0].as_ptr(),
                None,
                core::ptr::null_mut(),
                &mut hit,
            ));
            assert_eq!(hit.user, 2);
            assert!((hit.point[1] - 1.5).abs() < 0.05, "{:?}", hit.point);
            mb3_world_destroy(world);
        }
    }

    /// A shape placed off its body's origin collides there; one whose mask leaves out the floor's category falls
    /// through it, and one without the query bit is not found by rays.
    #[test]
    fn shapes_are_placed_in_their_body_and_filtered() {
        let _worlds = WORLDS
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        unsafe {
            let world = mb3_world_create([0.0, -9.81, 0.0].as_ptr(), 1);
            let floor = mb3_body_create(world, MB3_STATIC, &at(0.0, 0.0), 1);
            mb3_shape_box(
                floor,
                core::ptr::null(),
                [50.0, 0.5, 50.0].as_ptr(),
                &MATERIAL,
                SOLID,
            );
            // The box sits 2 above its body's origin, so the body rests 2 lower than a plain one.
            let offset = mb3_body_create(world, MB3_DYNAMIC, &at(0.0, 6.0), 2);
            mb3_shape_box(offset, &at(0.0, 2.0), [0.5; 3].as_ptr(), &MATERIAL, SOLID);
            // In another group, which the floor's does not meet, and hidden from rays.
            let ghost = mb3_body_create(world, MB3_DYNAMIC, &at(10.0, 5.0), 3);
            let apart = mb3_filter {
                category: 2,
                mask: 2,
            };
            mb3_shape_sphere(ghost, core::ptr::null(), 0.5, &MATERIAL, apart);
            settle(world);
            assert!((height(offset) + 1.0).abs() < 0.05, "{}", height(offset));
            assert!(height(ghost) < -10.0, "fell through: {}", height(ghost));
            let mut hit = mb3_ray_hit::default();
            let found = mb3_world_cast_ray(
                world,
                [10.0, 2.0, 0.0].as_ptr(),
                [0.0, -100.0, 0.0].as_ptr(),
                None,
                core::ptr::null_mut(),
                &mut hit,
            );
            assert!(
                found && hit.user == 1,
                "the floor, not the ghost below it: {hit:?}"
            );
            mb3_world_destroy(world);
        }
    }

    /// A body with two shapes: a ray reports the shape it hits by the shape's own user data, and the body's for a
    /// shape without.
    #[test]
    fn rays_report_the_shape_hit() {
        let _worlds = WORLDS
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        unsafe {
            let world = mb3_world_create([0.0, -9.81, 0.0].as_ptr(), 1);
            let body = mb3_body_create(world, MB3_STATIC, &at(0.0, 0.0), 1);
            let left = mb3_shape_box(body, &at(-2.0, 0.0), [0.5; 3].as_ptr(), &MATERIAL, SOLID);
            mb3_shape_box(body, &at(2.0, 0.0), [0.5; 3].as_ptr(), &MATERIAL, SOLID);
            mb3_shape_set_user(left, 7);
            let cast = |x: f32| {
                let mut hit = mb3_ray_hit::default();
                let found = mb3_world_cast_ray(
                    world,
                    [x, 5.0, 0.0].as_ptr(),
                    [0.0, -10.0, 0.0].as_ptr(),
                    None,
                    core::ptr::null_mut(),
                    &mut hit,
                );
                found.then_some(hit.user)
            };
            assert_eq!((cast(-2.0), cast(2.0), cast(0.0)), (Some(7), Some(1), None));
            mb3_world_destroy(world);
        }
    }

    /// Bounciness mixes by weight: a ball with restitution 1 and all the weight bounces off a dead floor.
    #[test]
    fn restitution_mixes_by_weight() {
        let _worlds = WORLDS
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let bounce = |weight: f32| unsafe {
            let world = mb3_world_create([0.0, -9.81, 0.0].as_ptr(), 1);
            let floor = mb3_body_create(world, MB3_STATIC, &at(0.0, 0.0), 1);
            mb3_shape_box(
                floor,
                core::ptr::null(),
                [10.0, 0.5, 10.0].as_ptr(),
                &MATERIAL,
                SOLID,
            );
            let ball = mb3_body_create(world, MB3_DYNAMIC, &at(0.0, 4.0), 2);
            let springy = mb3_material {
                restitution: 1.0,
                restitution_weight: weight,
                ..MATERIAL
            };
            mb3_shape_sphere(ball, core::ptr::null(), 0.5, &springy, SOLID);
            let mut highest_after = 0.0f32;
            let mut landed = false;
            for _ in 0..120 {
                mb3_world_step(world, 1.0 / 60.0, 4);
                let y = height(ball);
                landed |= y < 1.2;
                if landed {
                    highest_after = highest_after.max(y);
                }
            }
            mb3_world_destroy(world);
            highest_after
        };
        assert!(bounce(100.0) > 3.0, "{}", bounce(100.0));
        assert!(bounce(0.0) < 1.6, "{}", bounce(0.0));
    }

    #[test]
    fn a_hinge_holds_a_body_up_and_lets_it_swing() {
        let _worlds = WORLDS
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        // SAFETY: a world of the test's own, destroyed at the end; every id comes from it.
        unsafe {
            let world = mb3_world_create([0.0, -10.0, 0.0].as_ptr(), 1);
            let anchor = mb3_body_create(world, MB3_STATIC, &at(0.0, 5.0), 1);
            let bob = mb3_body_create(world, MB3_DYNAMIC, &at(2.0, 5.0), 2);
            mb3_shape_box(
                bob,
                core::ptr::null(),
                [0.25, 0.25, 0.25].as_ptr(),
                &MATERIAL,
                SOLID,
            );
            let hinge = mb3_joint {
                kind: MB3_JOINT_REVOLUTE,
                body_a: anchor,
                body_b: bob,
                frame_a: at(0.0, 0.0),
                frame_b: at(-2.0, 0.0),
                ..mb3_joint::default()
            };
            let joint = mb3_joint_create(world, &hinge);
            assert_ne!(joint, 0);
            for _ in 0..30 {
                mb3_world_step(world, 1.0 / 60.0, 4);
            }
            // It swung down about the hinge, still 2 from it.
            let mut t = mb3_transform::default();
            mb3_body_transform(bob, &mut t);
            let reach = ((t.p[0]).powi(2) + (t.p[1] - 5.0).powi(2)).sqrt();
            assert!((reach - 2.0).abs() < 0.05, "{reach}");
            assert!(t.p[1] < 4.5, "{:?}", t.p);
            assert!(mb3_joint_measure(joint) != 0.0);
            // A force pushes a free body.
            let free = mb3_body_create(world, MB3_DYNAMIC, &at(10.0, 5.0), 3);
            mb3_shape_box(
                free,
                core::ptr::null(),
                [0.5, 0.5, 0.5].as_ptr(),
                &MATERIAL,
                SOLID,
            );
            let (mut center, mut inertia) = ([0.0f32; 3], [0.0f32; 3]);
            mb3_body_mass_data(free, center.as_mut_ptr(), inertia.as_mut_ptr());
            assert!(
                (center[0] - 10.0).abs() < 1e-4 && inertia[0] > 0.0,
                "{center:?} {inertia:?}"
            );
            // It turns as something heavier until told otherwise, and weighs the same.
            let (own, mass) = (inertia, mb3_body_mass(free));
            for (least, expected) in [(own[0] * 3.0, own[0] * 3.0), (0.0, own[0])] {
                mb3_body_steady(free, least);
                mb3_body_mass_data(free, center.as_mut_ptr(), inertia.as_mut_ptr());
                assert!(
                    (inertia[1] / expected - 1.0).abs() < 1e-3,
                    "{inertia:?} for {expected}"
                );
                assert_eq!(mb3_body_mass(free), mass);
            }
            mb3_body_apply(
                free,
                [0.0, 50_000.0, 0.0].as_ptr(),
                core::ptr::null(),
                core::ptr::null(),
            );
            mb3_world_step(world, 1.0 / 60.0, 4);
            assert!(height(free) > 5.0, "{}", height(free));
            mb3_joint_destroy(joint);
            mb3_world_destroy(world);
        }
    }

    /// A static triangle mesh (a cube, scaled to a 4 by 1 by 4 slab) holds a box and a ball dropped on it, at its top.
    #[test]
    fn a_static_mesh_holds_what_falls_on_it() {
        let _worlds = WORLDS
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let mut points = std::vec::Vec::new();
        for i in 0..8 {
            let pick = |bit: i32| if i & bit == 0 { -0.5f32 } else { 0.5 };
            points.extend([pick(1), pick(2), pick(4)]);
        }
        let mut indices: std::vec::Vec<i32> = std::vec::Vec::new();
        // Each face as two triangles, wound counter-clockwise seen from outside.
        for face in [
            [1, 3, 7, 5],
            [0, 4, 6, 2],
            [2, 6, 7, 3],
            [0, 1, 5, 4],
            [4, 5, 7, 6],
            [0, 2, 3, 1],
        ] {
            indices.extend([face[0], face[1], face[2], face[0], face[2], face[3]]);
        }
        unsafe {
            let mesh = mb3_mesh_create(points.as_ptr(), 8, indices.as_ptr(), 12, 0.0);
            assert!(!mesh.is_null());
            let world = mb3_world_create([0.0, -9.81, 0.0].as_ptr(), 1);
            let slab = mb3_body_create(world, MB3_STATIC, &at(0.0, 0.0), 1);
            assert_ne!(
                mb3_shape_mesh(slab, mesh, [4.0, 1.0, 4.0].as_ptr(), &MATERIAL, SOLID),
                0
            );
            let block = mb3_body_create(world, MB3_DYNAMIC, &at(-1.0, 3.0), 2);
            mb3_shape_box(
                block,
                core::ptr::null(),
                [0.5, 0.5, 0.5].as_ptr(),
                &MATERIAL,
                SOLID,
            );
            let ball = mb3_body_create(world, MB3_DYNAMIC, &at(1.0, 3.0), 3);
            mb3_shape_sphere(ball, core::ptr::null(), 0.5, &MATERIAL, SOLID);
            settle(world);
            // The slab's top is at 0.5; each rests half a unit above it.
            assert!((height(block) - 1.0).abs() < 0.05, "{}", height(block));
            assert!((height(ball) - 1.0).abs() < 0.05, "{}", height(ball));
            mb3_world_destroy(world);
            mb3_mesh_destroy(mesh);
        }
    }
}
