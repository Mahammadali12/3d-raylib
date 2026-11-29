#ifndef COLLISION_H
#define COLLISION_H

#include "body.h"
#include <stdbool.h>

#define CORRECTION_PERCENTAGE 0.8
#define POSITIONAL_SLOP 0.01
#define RESTITUTION_VELOCITY_THRESHOLD 0.5
#define RESTITUTION_COEFFICIENT 0.8

typedef struct {
    Vector3 normal;       // Direction from A to B
    float penetration;    // How deeply they intersect
    Vector3 contactPoint; // Where they touch
} Contact;

typedef struct {
    Body *a;
    Body *b;

    Contact contacts[4];
    int contactCount;
} CollisionManifold;

CollisionManifold Collision_Overlap(Body *a,Body *b);
void Collision_Resolve(const CollisionManifold *manifold);
Vector3 Collision_Normal(float p_x,float p_y,float p_z);
float Collision_MinPenetration (float p_x,float p_y,float p_z);

#endif