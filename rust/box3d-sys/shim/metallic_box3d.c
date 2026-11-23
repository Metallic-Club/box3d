// SPDX-License-Identifier: MIT

#include "metallic_box3d.h"

#include "box3d/box3d.h"
#include "box3d/collision.h"

#include <stddef.h>
#include <string.h>

// A shape's friction and restitution weights travel in its user material id, which Box3D hands the mixing callbacks:
// the friction weight's bits in the high half, the restitution weight's in the low.
static uint64_t mb3_weights( float friction_weight, float restitution_weight )
{
	uint32_t f, r;
	memcpy( &f, &friction_weight, sizeof f );
	memcpy( &r, &restitution_weight, sizeof r );
	return ( (uint64_t)f << 32 ) | r;
}

static float mb3_weight( uint64_t id, int high )
{
	uint32_t bits = high ? (uint32_t)( id >> 32 ) : (uint32_t)id;
	float weight;
	memcpy( &weight, &bits, sizeof weight );
	return weight;
}

static float mb3_mix( float a, float weight_a, float b, float weight_b )
{
	float total = weight_a + weight_b;
	return total > 0.0f ? ( a * weight_a + b * weight_b ) / total : 0.5f * ( a + b );
}

static float mb3_mix_friction( float friction_a, uint64_t id_a, float friction_b, uint64_t id_b )
{
	return mb3_mix( friction_a, mb3_weight( id_a, 1 ), friction_b, mb3_weight( id_b, 1 ) );
}

static float mb3_mix_restitution( float restitution_a, uint64_t id_a, float restitution_b, uint64_t id_b )
{
	return mb3_mix( restitution_a, mb3_weight( id_a, 0 ), restitution_b, mb3_weight( id_b, 0 ) );
}

static b3Vec3 mb3_vec( const float v[3] )
{
	b3Vec3 out = { v[0], v[1], v[2] };
	return out;
}

static b3Quat mb3_quat( const float q[4] )
{
	b3Quat out = { { q[0], q[1], q[2] }, q[3] };
	return out;
}

static void mb3_store_transform( b3WorldTransform t, mb3_transform* out )
{
	out->p[0] = (float)t.p.x;
	out->p[1] = (float)t.p.y;
	out->p[2] = (float)t.p.z;
	out->q[0] = t.q.v.x;
	out->q[1] = t.q.v.y;
	out->q[2] = t.q.v.z;
	out->q[3] = t.q.s;
}

uint32_t mb3_world_create( const float gravity[3], uint32_t workers )
{
	b3WorldDef def = b3DefaultWorldDef();
	def.gravity = mb3_vec( gravity );
	def.workerCount = workers < 1 ? 1 : workers;
	def.frictionCallback = mb3_mix_friction;
	def.restitutionCallback = mb3_mix_restitution;
	return b3StoreWorldId( b3CreateWorld( &def ) );
}

void mb3_world_destroy( uint32_t world )
{
	b3DestroyWorld( b3LoadWorldId( world ) );
}

void mb3_world_set_gravity( uint32_t world, const float gravity[3] )
{
	b3World_SetGravity( b3LoadWorldId( world ), mb3_vec( gravity ) );
}

void mb3_world_step( uint32_t world, float dt, int sub_steps )
{
	b3World_Step( b3LoadWorldId( world ), dt, sub_steps );
}

int mb3_world_moves( uint32_t world, mb3_move* out, int capacity )
{
	b3BodyEvents events = b3World_GetBodyEvents( b3LoadWorldId( world ) );
	int count = events.moveCount < capacity ? events.moveCount : capacity;
	for ( int i = 0; i < count; ++i )
	{
		const b3BodyMoveEvent* event = events.moveEvents + i;
		out[i].user = (uint64_t)(uintptr_t)event->userData;
		mb3_store_transform( event->transform, &out[i].transform );
		out[i].fell_asleep = event->fellAsleep ? 1 : 0;
	}
	return events.moveCount;
}

int mb3_world_awake_count( uint32_t world )
{
	return b3World_GetAwakeBodyCount( b3LoadWorldId( world ) );
}

typedef struct mb3_ray_context
{
	mb3_accept_fn* accept;
	void* context;
	mb3_ray_hit* hit;
	bool found;
} mb3_ray_context;

static float mb3_ray_callback( b3ShapeId shapeId, b3Pos point, b3Vec3 normal, float fraction, uint64_t userMaterialId,
							   int triangleIndex, int childIndex, void* context )
{
	(void)userMaterialId;
	(void)triangleIndex;
	(void)childIndex;
	mb3_ray_context* ray = context;
	// The shape's own user data when it has some (one of several on a body), else its body's.
	uint64_t user = (uint64_t)(uintptr_t)b3Shape_GetUserData( shapeId );
	if ( user == 0 )
	{
		user = (uint64_t)(uintptr_t)b3Body_GetUserData( b3Shape_GetBody( shapeId ) );
	}
	if ( ray->accept != NULL && ray->accept( ray->context, user ) == false )
	{
		// Filtered: the ray goes on as if it were not there.
		return -1.0f;
	}
	ray->found = true;
	ray->hit->user = user;
	ray->hit->point[0] = (float)point.x;
	ray->hit->point[1] = (float)point.y;
	ray->hit->point[2] = (float)point.z;
	ray->hit->normal[0] = normal.x;
	ray->hit->normal[1] = normal.y;
	ray->hit->normal[2] = normal.z;
	ray->hit->fraction = fraction;
	// Clipped to this hit: only nearer ones are reported after it.
	return fraction;
}

bool mb3_world_cast_ray( uint32_t world, const float origin[3], const float translation[3], mb3_accept_fn* accept,
						 void* context, mb3_ray_hit* hit )
{
	b3QueryFilter filter = b3DefaultQueryFilter();
	filter.categoryBits = MB3_QUERY_BIT;
	filter.maskBits = ~MB3_QUERY_BIT;
	mb3_ray_context ray = { accept, context, hit, false };
	b3World_CastRay( b3LoadWorldId( world ), mb3_vec( origin ), mb3_vec( translation ), filter, mb3_ray_callback,
					 &ray );
	return ray.found;
}

uint64_t mb3_body_create( uint32_t world, int type, const mb3_transform* at, uint64_t user )
{
	b3BodyDef def = b3DefaultBodyDef();
	def.type = (b3BodyType)type;
	def.position = mb3_vec( at->p );
	def.rotation = mb3_quat( at->q );
	def.userData = (void*)(uintptr_t)user;
	return b3StoreBodyId( b3CreateBody( b3LoadWorldId( world ), &def ) );
}

void mb3_body_destroy( uint64_t body )
{
	b3DestroyBody( b3LoadBodyId( body ) );
}

void mb3_body_set_type( uint64_t body, int type )
{
	b3Body_SetType( b3LoadBodyId( body ), (b3BodyType)type );
}

void mb3_body_set_transform( uint64_t body, const mb3_transform* at )
{
	b3Body_SetTransform( b3LoadBodyId( body ), mb3_vec( at->p ), mb3_quat( at->q ) );
}

void mb3_body_transform( uint64_t body, mb3_transform* out )
{
	mb3_store_transform( b3Body_GetTransform( b3LoadBodyId( body ) ), out );
}

void mb3_body_set_velocity( uint64_t body, const float linear[3], const float angular[3] )
{
	b3BodyId id = b3LoadBodyId( body );
	b3Body_SetLinearVelocity( id, mb3_vec( linear ) );
	b3Body_SetAngularVelocity( id, mb3_vec( angular ) );
}

void mb3_body_velocity( uint64_t body, float linear[3], float angular[3] )
{
	b3BodyId id = b3LoadBodyId( body );
	b3Vec3 v = b3Body_GetLinearVelocity( id );
	b3Vec3 w = b3Body_GetAngularVelocity( id );
	linear[0] = v.x;
	linear[1] = v.y;
	linear[2] = v.z;
	angular[0] = w.x;
	angular[1] = w.y;
	angular[2] = w.z;
}

bool mb3_body_is_awake( uint64_t body )
{
	return b3Body_IsAwake( b3LoadBodyId( body ) );
}

void mb3_body_set_awake( uint64_t body, bool awake )
{
	b3Body_SetAwake( b3LoadBodyId( body ), awake );
}

float mb3_body_mass( uint64_t body )
{
	return b3Body_GetMass( b3LoadBodyId( body ) );
}

static b3ShapeDef mb3_shape_def( const mb3_material* material, mb3_filter filter )
{
	b3ShapeDef def = b3DefaultShapeDef();
	def.density = material->density;
	def.baseMaterial.friction = material->friction;
	def.baseMaterial.restitution = material->restitution;
	def.baseMaterial.userMaterialId = mb3_weights( material->friction_weight, material->restitution_weight );
	def.filter.categoryBits = filter.category;
	def.filter.maskBits = filter.mask;
	return def;
}

static b3Transform mb3_local( const mb3_transform* local )
{
	if ( local == NULL )
	{
		return b3Transform_identity;
	}
	b3Transform t = { mb3_vec( local->p ), mb3_quat( local->q ) };
	return t;
}

uint64_t mb3_shape_box( uint64_t body, const mb3_transform* local, const float half[3], const mb3_material* material,
						mb3_filter filter )
{
	b3ShapeDef def = mb3_shape_def( material, filter );
	// Box3D copies the hull into its database, shared by every box of the same size and place.
	b3BoxHull box = b3MakeTransformedBoxHull( half[0], half[1], half[2], mb3_local( local ) );
	return b3StoreShapeId( b3CreateHullShape( b3LoadBodyId( body ), &def, &box.base ) );
}

uint64_t mb3_shape_sphere( uint64_t body, const mb3_transform* local, float radius, const mb3_material* material,
						   mb3_filter filter )
{
	b3ShapeDef def = mb3_shape_def( material, filter );
	b3Sphere sphere = { mb3_local( local ).p, radius };
	return b3StoreShapeId( b3CreateSphereShape( b3LoadBodyId( body ), &def, &sphere ) );
}

uint64_t mb3_shape_hull( uint64_t body, const mb3_transform* local, const float* points, int count,
						 const mb3_material* material, mb3_filter filter )
{
	if ( points == NULL || count < 4 || count > B3_MAX_HULL_VERTICES )
	{
		return 0;
	}
	b3Transform at = mb3_local( local );
	b3Vec3 placed[B3_MAX_HULL_VERTICES];
	for ( int i = 0; i < count; ++i )
	{
		b3Vec3 point = { points[3 * i], points[3 * i + 1], points[3 * i + 2] };
		placed[i] = b3TransformPoint( at, point );
	}
	b3HullData* hull = b3CreateHull( placed, count, count );
	if ( hull == NULL )
	{
		return 0;
	}
	b3ShapeDef def = mb3_shape_def( material, filter );
	uint64_t shape = b3StoreShapeId( b3CreateHullShape( b3LoadBodyId( body ), &def, hull ) );
	// The shape keeps a copy of its own.
	b3DestroyHull( hull );
	return shape;
}

void mb3_shape_set_user( uint64_t shape, uint64_t user )
{
	b3Shape_SetUserData( b3LoadShapeId( shape ), (void*)(uintptr_t)user );
}

void mb3_shape_destroy( uint64_t shape )
{
	b3DestroyShape( b3LoadShapeId( shape ), true );
}