#include "physics.h"
#include "collision.h"
#include <stdio.h>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <raymath.h>
#include "debug_print.h"

#define GROUND_Y 0.0f
#define SOLVER_ITERATIONS 8
static void Body_Step(Body *b, float dt)
{
    Physics_ApplyGravity(b,dt);
    b->velocity = Vector3Add(b->velocity,Vector3Scale(b->force,dt/b->mass));

    // 1. Transform local inverse inertia into world space using current orientation
    Matrix R = QuaternionToMatrix(b->quaternion);
    Matrix RT = MatrixTranspose(R);

    Matrix invInertiaLocal = {
        b->invInertia.x, 0, 0, 0,
        0, b->invInertia.y, 0, 0,
        0, 0, b->invInertia.z, 0,
        0, 0, 0, 1
    };

        // I_world^-1 = R * I_local^-1 * R^T
    Matrix invInertiaWorld = MatrixMultiply(MatrixMultiply(R, invInertiaLocal), RT);

    // 2. Calculate angular acceleration (alpha = I_world^-1 * torque) and update angularVelocity
    Vector3 angularAccel = Vector3Transform(b->torque, invInertiaWorld);
    b->angularVelocity = Vector3Add(b->angularVelocity, Vector3Scale(angularAccel, dt));


    // b->angularVelocity = Vector3Add(b->angularVelocity,(Vector3){0.9f,0.9f,0.9f});
    // printf("angularVel %d %d %d\n",b->angularVelocity.x,b->angularVelocity.y,b->angularVelocity.z);
    // b->angularVelocity = Vector3Add(b->angularVelocity,Vector3Scale(b->torque,b->invInertia.x*dt));
    // printf("angularVel %f %f %f\n",b->angularVelocity.x,b->angularVelocity.y,b->angularVelocity.z);

    
    Physics_ApplyDrag(b,dt);

    //Integration
    b->position = Vector3Add(b->position, Vector3Scale(b->velocity, dt));

    // AngularIntegration 
    Quaternion w_q = (Quaternion){b->angularVelocity.x,b->angularVelocity.y,b->angularVelocity.z,0};
    Quaternion q_prime = QuaternionScale(QuaternionMultiply(w_q,b->quaternion),0.5);
    // printf("w_q %f %f %f %f\n",w_q.w,w_q.x,w_q.y,w_q.z);
    // printf("w_q %f %f %f %f\n",q_prime.w,q_prime.x,q_prime.y,q_prime.z);
    
    b->quaternion = QuaternionNormalize(QuaternionAdd(b->quaternion,QuaternionScale(q_prime,dt)));

    // printf(" quarterion %f %f %f %f\n",b->quaternion.w,b->quaternion.x,b->quaternion.y,b->quaternion.z);
    if(b->invMass != 0)
    Debug_PrintVector3("OBJ",b->position);
    
}

void Physics_ApplyImpulse(Body *body, Vector3 impulse)
{
    if(body->mass > 0.0f) //Safeguard for division by zero
    {
        body->velocity = Vector3Add(body->velocity,Vector3Scale(impulse,body->invMass));
    }
}


void Physics_ApplyGravity(Body *body, float dt)
{
    // Semi-implicit Euler: velocity first, then position using the NEW velocity.
    body->velocity.y -= PHYSICS_GRAVITY * dt;
}


void Physics_ApplyDrag(Body *body, float dt)
{
    float speed = Vector3Length(body->velocity);
    if (speed < EPSILON) return; // nothing to do

    // Projected area of cube
    float area = body->halfExtents.y*2*body->halfExtents.y*2;
    float rho = 1.225f;

    float dragMag = 0.5f * rho * DRAG_COEFFICIENT * area * speed * speed; // Newtons

    // Direction opposite velocity
    Vector3 dir = Vector3Scale(Vector3Normalize(body->velocity), -1.0f);
    Vector3 dragForce = Vector3Scale(dir, dragMag);

    body->velocity = Vector3Add(body->velocity,Vector3Scale(dragForce,dt/body->mass));

}

void Physics_Step(World *world, float dt)
{
    if (world == NULL)
        return;

    for (int i = 0; i < world->count; i++)
    {
        if(world->bodies[i].invMass != 0)
        Body_Step(&world->bodies[i], dt);

    }

    CollisionManifold *manifolds = NULL;
    size_t manifold_count = 0;
    size_t manifold_capacity = 0;

    for (int i = 0; i < world->count; i++)
    {
        for (int j = i+1; j < world->count; j++)
        {
            CollisionManifold manifold =
                Collision_Overlap(&world->bodies[i], &world->bodies[j]);

            if (manifold.contactCount > 0)
            {
                if (manifold_count == manifold_capacity)
                {
                    if (manifold_capacity > SIZE_MAX / 2 / sizeof *manifolds)
                    {
                        fprintf(stderr, "Physics_Step: collision manifold capacity overflow\n");
                        free(manifolds);
                        return;
                    }

                    const size_t new_capacity = manifold_capacity == 0
                        ? 16
                        : manifold_capacity * 2;
                    CollisionManifold *resized =
                        realloc(manifolds, new_capacity * sizeof *manifolds);
                    if (resized == NULL)
                    {
                        fprintf(stderr, "Physics_Step: unable to allocate collision manifolds\n");
                        free(manifolds);
                        return;
                    }
                    manifolds = resized;
                    manifold_capacity = new_capacity;
                }
                manifolds[manifold_count++] = manifold;
            }
        }
    }
    // printf("angularVel %d %d %d\n",world->bodies[0].angularVelocity.x,world->bodies[0].angularVelocity.y,world->bodies[0].angularVelocity.z);
    for (size_t i = 0; i < manifold_count; i++)
        Collision_CorrectPosition(&manifolds[i]);

    for (int iteration = 0; iteration < SOLVER_ITERATIONS; iteration++)
    {
        for (size_t i = 0; i < manifold_count; i++)
            Collision_Solve(&manifolds[i]);
    }

    free(manifolds);
}
