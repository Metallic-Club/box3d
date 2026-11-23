//! Box3D, the 3D physics engine, compiled from this fork's C sources, behind the flat C interface in
//! `shim/metallic_box3d.h`.
//!
//! The shim fills Box3D's own definitions from their defaults in C, so these bindings never mirror Box3D's large
//! structs: every function takes scalars, ids stored as integers (0 is none), and the small `#[repr(C)]` structs below.
//! Everything is `unsafe` to call; a safe wrapper (Metallic's `metallic_physics`) keeps ids valid and calls from one
//! thread at a time per world.

#![no_std]
#![allow(non_camel_case_types)]

use core::ffi::{c_int, c_void};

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

/// A body that never moves.
pub const MB3_STATIC: c_int = 0;
/// A body moved by setting its velocity, unmoved by forces.
pub const MB3_KINEMATIC: c_int = 1;
/// A body moved by forces and collisions.
pub const MB3_DYNAMIC: c_int = 2;

unsafe extern "C" {
    /// A world with `gravity`, stepped on `workers` threads (1: the caller's alone). 0 when it could not be made.
    pub fn mb3_world_create(gravity: *const f32, workers: u32) -> u32;
    /// Destroys `world` and everything in it.
    pub fn mb3_world_destroy(world: u32);
    /// Sets `world`'s gravity.
    pub fn mb3_world_set_gravity(world: u32, gravity: *const f32);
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
    /// Gives `shape` user data of its own (not 0), which rays report in place of its body's.
    pub fn mb3_shape_set_user(shape: u64, user: u64);
    /// Destroys `shape`, updating its body's mass.
    pub fn mb3_shape_destroy(shape: u64);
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

    /// A box dropped onto a static floor comes to rest on it, and a ray from above finds it.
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
}
