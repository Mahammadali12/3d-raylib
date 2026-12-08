#ifndef COLLISION_H
#define COLLISION_H

#include "body.h"

#define CORRECTION_PERCENTAGE 0.8f
#define POSITIONAL_SLOP 0.01f
#define RESTITUTION_VELOCITY_THRESHOLD 0.5f
#define RESTITUTION_COEFFICIENT 0.8f /* Legacy default; pair response uses body restitution. */

typedef struct {
    Vector3 normal;       // Direction from A to B
    float penetration;    // Minimum translation distance
    Vector3 contactPoint; // Representative point in the overlap region

    float restitutionVelocity;
    float accumulatedNormalImpulse;
    float accumulatedTangentImpulse;
} Contact;

typedef struct {
    Body *a;
    Body *b;

    // The current AABB detector generates one contact.
    // Additional slots are reserved for future manifold clipping.
    Contact contacts[4];
    int contactCount;
} CollisionManifold;

CollisionManifold Collision_Overlap(Body *a, Body *b);
void Collision_CorrectPosition(CollisionManifold *manifold);
void Collision_Solve(CollisionManifold *manifold);
void Collision_Resolve(CollisionManifold *manifold);
static Vector3 GetSupportCorner(Vector3 center, const Vector3 axes[3], Vector3 halfExtents, Vector3 dir);


#endif
