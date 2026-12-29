// SPDX-License-Identifier: MIT

#include "metallic_box3d.h"

#include "box3d/box3d.h"
#include "box3d/collision.h"
#include "shape.h"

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

void mb3_set_handlers( mb3_assert_fcn* assert_fcn, mb3_log_fcn* log_fcn )
{
	b3SetAssertFcn( assert_fcn );
	b3SetLogFcn( log_fcn );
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

void mb3_world_set_contact_tuning( uint32_t world, float hertz, float damping_ratio, float push_speed )
{
	b3World_SetContactTuning( b3LoadWorldId( world ), hertz, damping_ratio, push_speed );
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

/// The user data a query reports for `shapeId`: the shape's own when it has some, else its body's.
static uint64_t mb3_user_of( b3ShapeId shapeId )
{
	uint64_t user = (uint64_t)(uintptr_t)b3Shape_GetUserData( shapeId );
	if ( user == 0 )
	{
		user = (uint64_t)(uintptr_t)b3Body_GetUserData( b3Shape_GetBody( shapeId ) );
	}
	return user;
}

/// The filter of the mover queries: the ray filter (the shapes rays may hit).
static b3QueryFilter mb3_query_filter( void )
{
	b3QueryFilter filter = b3DefaultQueryFilter();
	filter.categoryBits = MB3_QUERY_BIT;
	filter.maskBits = ~MB3_QUERY_BIT;
	return filter;
}

static b3Capsule mb3_load_capsule( const mb3_capsule* capsule )
{
	b3Capsule out = { 0 };
	out.center1 = mb3_vec( capsule->center1 );
	out.center2 = mb3_vec( capsule->center2 );
	out.radius = capsule->radius;
	return out;
}

typedef struct mb3_query_context
{
	mb3_accept_fn* accept;
	void* context;
	mb3_mover_plane* out;
	int capacity;
	int count;
	bool found;
} mb3_query_context;

static bool mb3_query_accepts( mb3_query_context* query, b3ShapeId shapeId )
{
	return query->accept == NULL || query->accept( query->context, mb3_user_of( shapeId ) );
}

static bool mb3_mover_filter( b3ShapeId shapeId, void* context )
{
	return mb3_query_accepts( context, shapeId );
}

static bool mb3_plane_callback( b3ShapeId shapeId, const b3PlaneResult* planes, int planeCount, void* context )
{
	mb3_query_context* query = context;
	if ( mb3_query_accepts( query, shapeId ) == false )
	{
		// Skipped: the query goes on to the other shapes.
		return true;
	}
	uint64_t user = mb3_user_of( shapeId );
	for ( int i = 0; i < planeCount; ++i )
	{
		if ( query->count < query->capacity )
		{
			mb3_mover_plane* plane = query->out + query->count;
			plane->user = user;
			plane->normal[0] = planes[i].plane.normal.x;
			plane->normal[1] = planes[i].plane.normal.y;
			plane->normal[2] = planes[i].plane.normal.z;
			plane->offset = planes[i].plane.offset;
			plane->point[0] = planes[i].point.x;
			plane->point[1] = planes[i].point.y;
			plane->point[2] = planes[i].point.z;
		}
		query->count += 1;
	}
	return true;
}

int mb3_world_collide_mover( uint32_t world, const float origin[3], const mb3_capsule* capsule, mb3_accept_fn* accept,
							 void* context, mb3_mover_plane* out, int capacity )
{
	b3Capsule mover = mb3_load_capsule( capsule );
	mb3_query_context query = { accept, context, out, capacity, 0, false };
	b3World_CollideMover( b3LoadWorldId( world ), mb3_vec( origin ), &mover, mb3_query_filter(), mb3_plane_callback,
						  &query );
	return query.count;
}

float mb3_world_cast_mover( uint32_t world, const float origin[3], const mb3_capsule* capsule,
							const float translation[3], mb3_accept_fn* accept, void* context )
{
	b3Capsule mover = mb3_load_capsule( capsule );
	mb3_query_context query = { accept, context, NULL, 0, 0, false };
	return b3World_CastMover( b3LoadWorldId( world ), mb3_vec( origin ), &mover, mb3_vec( translation ),
							  mb3_query_filter(), mb3_mover_filter, &query );
}

static bool mb3_overlap_callback( b3ShapeId shapeId, void* context )
{
	mb3_query_context* query = context;
	if ( mb3_query_accepts( query, shapeId ) == false )
	{
		return true;
	}
	query->found = true;
	// One is enough.
	return false;
}

bool mb3_world_overlap_capsule( uint32_t world, const float origin[3], const mb3_capsule* capsule,
								mb3_accept_fn* accept, void* context )
{
	b3Vec3 points[2] = { mb3_vec( capsule->center1 ), mb3_vec( capsule->center2 ) };
	b3ShapeProxy proxy = { points, 2, capsule->radius };
	mb3_query_context query = { accept, context, NULL, 0, 0, false };
	b3World_OverlapShape( b3LoadWorldId( world ), mb3_vec( origin ), &proxy, mb3_query_filter(), mb3_overlap_callback,
						  &query );
	return query.found;
}

static b3QueryFilter mb3_load_filter( mb3_filter filter )
{
	b3QueryFilter out = b3DefaultQueryFilter();
	out.categoryBits = filter.category;
	out.maskBits = filter.mask;
	return out;
}

/// Loads `count` packed points into `out` (B3_MAX_SHAPE_CAST_POINTS long) as a proxy, or returns false when they
/// cannot make one.
static bool mb3_load_proxy( const float* points, int count, float radius, b3Vec3* out, b3ShapeProxy* proxy )
{
	if ( points == NULL || count < 1 || count > B3_MAX_SHAPE_CAST_POINTS || radius < 0.0f )
	{
		return false;
	}
	for ( int i = 0; i < count; ++i )
	{
		out[i] = mb3_vec( points + 3 * i );
	}
	proxy->points = out;
	proxy->count = count;
	proxy->radius = radius;
	return true;
}

static float mb3_shape_cast_callback( b3ShapeId shapeId, b3Pos point, b3Vec3 normal, float fraction,
									  uint64_t userMaterialId, int triangleIndex, int childIndex, void* context )
{
	// A shape the cast starts in: passed over, as if it were not there.
	if ( fraction <= 0.0f )
	{
		return -1.0f;
	}
	return mb3_ray_callback( shapeId, point, normal, fraction, userMaterialId, triangleIndex, childIndex, context );
}

bool mb3_world_cast_shape( uint32_t world, const float origin[3], const float* points, int count, float radius,
						   const float translation[3], mb3_filter filter, mb3_accept_fn* accept, void* context,
						   mb3_ray_hit* hit )
{
	b3Vec3 loaded[B3_MAX_SHAPE_CAST_POINTS];
	b3ShapeProxy proxy;
	if ( mb3_load_proxy( points, count, radius, loaded, &proxy ) == false )
	{
		return false;
	}
	mb3_ray_context cast = { accept, context, hit, false };
	b3World_CastShape( b3LoadWorldId( world ), mb3_vec( origin ), &proxy, mb3_vec( translation ),
					   mb3_load_filter( filter ), mb3_shape_cast_callback, &cast );
	return cast.found;
}

typedef struct mb3_collect_context
{
	mb3_accept_fn* accept;
	void* context;
	uint64_t* out;
	int capacity;
	int count;
} mb3_collect_context;

static bool mb3_collect_callback( b3ShapeId shapeId, void* context )
{
	mb3_collect_context* collect = context;
	uint64_t user = mb3_user_of( shapeId );
	if ( collect->accept != NULL && collect->accept( collect->context, user ) == false )
	{
		return true;
	}
	if ( collect->count < collect->capacity )
	{
		collect->out[collect->count] = user;
	}
	collect->count += 1;
	return true;
}

int mb3_world_overlap_shape( uint32_t world, const float origin[3], const float* points, int count, float radius,
							 mb3_filter filter, mb3_accept_fn* accept, void* context, uint64_t* out, int capacity )
{
	b3Vec3 loaded[B3_MAX_SHAPE_CAST_POINTS];
	b3ShapeProxy proxy;
	if ( mb3_load_proxy( points, count, radius, loaded, &proxy ) == false )
	{
		return 0;
	}
	mb3_collect_context collect = { accept, context, out, capacity, 0 };
	b3World_OverlapShape( b3LoadWorldId( world ), mb3_vec( origin ), &proxy, mb3_load_filter( filter ),
						  mb3_collect_callback, &collect );
	return collect.count;
}

int mb3_world_overlap_aabb( uint32_t world, const float lower[3], const float upper[3], mb3_filter filter,
							mb3_accept_fn* accept, void* context, uint64_t* out, int capacity )
{
	b3AABB box = { mb3_vec( lower ), mb3_vec( upper ) };
	mb3_collect_context collect = { accept, context, out, capacity, 0 };
	b3World_OverlapAABB( b3LoadWorldId( world ), box, mb3_load_filter( filter ), mb3_collect_callback, &collect );
	return collect.count;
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
	b3BodyId id = b3LoadBodyId( body );
	// A round thing may spin as fast as it rolls: Box3D's limit, a quarter turn a step, is for what has corners.
	b3Body_AllowFastRotation( id, true );
	return b3StoreShapeId( b3CreateSphereShape( id, &def, &sphere ) );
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

void mb3_shape_set_round( uint64_t shape, const mb3_transform* local, float half_length, float radius )
{
	b3Transform at = mb3_local( local );
	b3Capsule round = { b3TransformPoint( at, (b3Vec3){ -half_length, 0.0f, 0.0f } ),
						b3TransformPoint( at, (b3Vec3){ half_length, 0.0f, 0.0f } ), radius };
	b3ShapeId id = b3LoadShapeId( shape );
	b3Shape_SetRound( id, round );
	b3Body_AllowFastRotation( b3Shape_GetBody( id ), true );
}

void* mb3_mesh_create( const float* points, int point_count, const int32_t* indices, int triangle_count, float weld )
{
	if ( points == NULL || indices == NULL || point_count < 3 || triangle_count < 1 )
	{
		return NULL;
	}
	b3MeshDef def = { 0 };
	// b3Vec3 is three floats, as the points are given.
	def.vertices = (b3Vec3*)points;
	def.indices = (int32_t*)indices;
	def.vertexCount = point_count;
	def.triangleCount = triangle_count;
	def.weldVertices = weld > 0.0f;
	def.weldTolerance = weld;
	def.identifyEdges = true;
	return b3CreateMesh( &def, NULL, 0 );
}

void mb3_mesh_destroy( void* mesh )
{
	if ( mesh != NULL )
	{
		b3DestroyMesh( (b3MeshData*)mesh );
	}
}

uint64_t mb3_shape_mesh( uint64_t body, const void* mesh, const float scale[3], const mb3_material* material,
						 mb3_filter filter )
{
	if ( mesh == NULL )
	{
		return 0;
	}
	b3ShapeDef def = mb3_shape_def( material, filter );
	b3Vec3 s = { scale[0], scale[1], scale[2] };
	return b3StoreShapeId( b3CreateMeshShape( b3LoadBodyId( body ), &def, (const b3MeshData*)mesh, s ) );
}

void mb3_shape_set_user( uint64_t shape, uint64_t user )
{
	b3Shape_SetUserData( b3LoadShapeId( shape ), (void*)(uintptr_t)user );
}

void mb3_shape_destroy( uint64_t shape )
{
	b3DestroyShape( b3LoadShapeId( shape ), true );
}
static void mb3_joint_base( b3JointDef* base, const mb3_joint* def )
{
	base->bodyIdA = b3LoadBodyId( def->body_a );
	base->bodyIdB = b3LoadBodyId( def->body_b );
	base->localFrameA = mb3_local( &def->frame_a );
	base->localFrameB = mb3_local( &def->frame_b );
	base->collideConnected = def->collide;
}

uint64_t mb3_joint_create( uint32_t world, const mb3_joint* def )
{
	b3WorldId id = b3LoadWorldId( world );
	b3JointId joint = b3_nullJointId;
	switch ( def->kind )
	{
		case MB3_JOINT_WELD:
		{
			b3WeldJointDef d = b3DefaultWeldJointDef();
			mb3_joint_base( &d.base, def );
			joint = b3CreateWeldJoint( id, &d );
			break;
		}
		case MB3_JOINT_SPHERICAL:
		{
			b3SphericalJointDef d = b3DefaultSphericalJointDef();
			mb3_joint_base( &d.base, def );
			d.enableConeLimit = def->limit;
			d.coneAngle = def->upper;
			d.enableTwistLimit = def->twist_limit;
			d.lowerTwistAngle = def->twist_lower;
			d.upperTwistAngle = def->twist_upper;
			d.enableMotor = def->motor;
			d.maxMotorTorque = def->motor_max;
			joint = b3CreateSphericalJoint( id, &d );
			break;
		}
		case MB3_JOINT_REVOLUTE:
		{
			b3RevoluteJointDef d = b3DefaultRevoluteJointDef();
			mb3_joint_base( &d.base, def );
			d.enableLimit = def->limit;
			d.lowerAngle = def->lower;
			d.upperAngle = def->upper;
			d.enableSpring = def->spring;
			d.hertz = def->hertz;
			d.dampingRatio = def->damping;
			d.targetAngle = def->target;
			d.enableMotor = def->motor;
			d.motorSpeed = def->motor_speed;
			d.maxMotorTorque = def->motor_max;
			joint = b3CreateRevoluteJoint( id, &d );
			break;
		}
		case MB3_JOINT_PRISMATIC:
		{
			b3PrismaticJointDef d = b3DefaultPrismaticJointDef();
			mb3_joint_base( &d.base, def );
			d.enableLimit = def->limit;
			d.lowerTranslation = def->lower;
			d.upperTranslation = def->upper;
			d.enableSpring = def->spring;
			d.hertz = def->hertz;
			d.dampingRatio = def->damping;
			d.targetTranslation = def->target;
			d.enableMotor = def->motor;
			d.motorSpeed = def->motor_speed;
			d.maxMotorForce = def->motor_max;
			joint = b3CreatePrismaticJoint( id, &d );
			break;
		}
		case MB3_JOINT_DISTANCE:
		{
			b3DistanceJointDef d = b3DefaultDistanceJointDef();
			mb3_joint_base( &d.base, def );
			d.length = def->length;
			d.enableSpring = def->spring;
			d.hertz = def->hertz;
			d.dampingRatio = def->damping;
			d.enableLimit = def->limit;
			d.minLength = def->lower;
			d.maxLength = def->upper;
			d.enableMotor = def->motor;
			d.motorSpeed = def->motor_speed;
			d.maxMotorForce = def->motor_max;
			joint = b3CreateDistanceJoint( id, &d );
			break;
		}
		case MB3_JOINT_LOCK:
		{
			b3MotionLockJointDef d = b3DefaultMotionLockJointDef();
			mb3_joint_base( &d.base, def );
			d.lockLinearX = def->lock[0];
			d.lockLinearY = def->lock[1];
			d.lockLinearZ = def->lock[2];
			d.lockAngularXY = def->lock[3];
			joint = b3CreateMotionLockJoint( id, &d );
			break;
		}
		case MB3_JOINT_FILTER:
		{
			b3FilterJointDef d = b3DefaultFilterJointDef();
			mb3_joint_base( &d.base, def );
			joint = b3CreateFilterJoint( id, &d );
			break;
		}
		default:
			return 0;
	}
	return b3Joint_IsValid( joint ) ? b3StoreJointId( joint ) : 0;
}

void mb3_joint_destroy( uint64_t joint )
{
	b3JointId id = b3LoadJointId( joint );
	if ( b3Joint_IsValid( id ) )
	{
		b3DestroyJoint( id, true );
	}
}

void mb3_joint_set_motor( uint64_t joint, float speed, float max )
{
	b3JointId id = b3LoadJointId( joint );
	switch ( b3Joint_GetType( id ) )
	{
		case b3_revoluteJoint:
			b3RevoluteJoint_EnableMotor( id, true );
			b3RevoluteJoint_SetMotorSpeed( id, speed );
			b3RevoluteJoint_SetMaxMotorTorque( id, max );
			break;
		case b3_prismaticJoint:
			b3PrismaticJoint_EnableMotor( id, true );
			b3PrismaticJoint_SetMotorSpeed( id, speed );
			b3PrismaticJoint_SetMaxMotorForce( id, max );
			break;
		case b3_distanceJoint:
			b3DistanceJoint_EnableMotor( id, true );
			b3DistanceJoint_SetMotorSpeed( id, speed );
			b3DistanceJoint_SetMaxMotorForce( id, max );
			break;
		default:
			return;
	}
	b3Joint_WakeBodies( id );
}

float mb3_joint_measure( uint64_t joint )
{
	b3JointId id = b3LoadJointId( joint );
	switch ( b3Joint_GetType( id ) )
	{
		case b3_revoluteJoint:
			return b3RevoluteJoint_GetAngle( id );
		case b3_prismaticJoint:
			return b3PrismaticJoint_GetTranslation( id );
		case b3_distanceJoint:
			return b3DistanceJoint_GetCurrentLength( id );
		default:
			return 0.0f;
	}
}

void mb3_body_apply( uint64_t body, const float force[3], const float point[3], const float torque[3] )
{
	b3BodyId id = b3LoadBodyId( body );
	if ( force != NULL )
	{
		if ( point != NULL )
		{
			b3Body_ApplyForce( id, mb3_vec( force ), mb3_vec( point ), true );
		}
		else
		{
			b3Body_ApplyForceToCenter( id, mb3_vec( force ), true );
		}
	}
	if ( torque != NULL )
	{
		b3Body_ApplyTorque( id, mb3_vec( torque ), true );
	}
}

void mb3_body_apply_impulse( uint64_t body, const float impulse[3] )
{
	b3Body_ApplyLinearImpulseToCenter( b3LoadBodyId( body ), mb3_vec( impulse ), true );
}

void mb3_body_steady( uint64_t body, float inertia )
{
	b3BodyId id = b3LoadBodyId( body );
	if ( b3Body_IsValid( id ) == false )
	{
		return;
	}
	b3Body_ApplyMassFromShapes( id );
	b3MassData data = b3Body_GetMassData( id );
	float least = b3MinFloat( data.inertia.cx.x, b3MinFloat( data.inertia.cy.y, data.inertia.cz.z ) );
	if ( data.mass <= 0.0f || inertia <= least )
	{
		return;
	}
	// The same about every axis more, which leaves its axes as they are.
	float more = inertia - least;
	data.inertia.cx.x += more;
	data.inertia.cy.y += more;
	data.inertia.cz.z += more;
	b3Body_SetMassData( id, data );
}

void mb3_body_mass_data( uint64_t body, float center[3], float inertia[3] )
{
	b3BodyId id = b3LoadBodyId( body );
	b3MassData data = b3Body_GetMassData( id );
	b3Pos world = b3Body_GetWorldPoint( id, data.center );
	center[0] = (float)world.x;
	center[1] = (float)world.y;
	center[2] = (float)world.z;
	inertia[0] = data.inertia.cx.x;
	inertia[1] = data.inertia.cy.y;
	inertia[2] = data.inertia.cz.z;
}

void mb3_body_inverse_inertia( uint64_t body, float out[9] )
{
	b3Matrix3 inverse = b3Body_GetWorldInverseRotationalInertia( b3LoadBodyId( body ) );
	memcpy( out + 0, &inverse.cx, 3 * sizeof( float ) );
	memcpy( out + 3, &inverse.cy, 3 * sizeof( float ) );
	memcpy( out + 6, &inverse.cz, 3 * sizeof( float ) );
}
