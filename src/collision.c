#include "collision.h"
#include <stdio.h>
#include <raymath.h>
#include <math.h>

CollisionManifold Collision_Overlap (Body *a, Body *b)
{
    CollisionManifold manifold;
    manifold.a = a;
    manifold.b = b;
    manifold.contactCount = 0;

    float overlap_x = fabsf(a->position.x - b->position.x);
    float sum_x = a->halfExtents.x + b->halfExtents.x;
    
    float overlap_y = fabsf(a->position.y - b->position.y);
    float sum_y = a->halfExtents.y + b->halfExtents.y;

    float overlap_z = fabsf(a->position.z - b->position.z);
    float sum_z = a->halfExtents.z + b->halfExtents.z;

    //Penetration
    float p_x = sum_x - overlap_x;
    float p_y = sum_y - overlap_y;
    float p_z = sum_z - overlap_z;

    if (p_x < 0 || p_y < 0 ||p_z < 0 )
    {
        return manifold;
    }
    
    Vector3 normal = Collision_Normal(p_x, p_y, p_z);
    if (normal.x != 0.0f)
        normal.x = (b->position.x - a->position.x) > 0.0f ? 1.0f : -1.0f;
    else if (normal.y != 0.0f)
        normal.y = (b->position.y - a->position.y) > 0.0f ? 1.0f : -1.0f;
    else
        normal.z = (b->position.z - a->position.z) > 0.0f ? 1.0f : -1.0f;

    
    // printf("Collission\n");
    manifold.contacts[0].normal = normal;
    manifold.contacts[0].penetration = Collision_MinPenetration(p_x,p_y,p_z);
    manifold.contacts[0].contactPoint = (Vector3){0.0,0.0,0.0}; 
    manifold.contactCount = 1;


    return manifold;

}

void Collision_Resolve(const CollisionManifold *manifold)
{
    Body a = *manifold->a;
    Body b = *manifold->b;

    for (int i = 0; i < manifold->contactCount; i++)
    {
        float correction_magnitude = fmaxf(manifold->contacts[i].penetration - POSITIONAL_SLOP,0) 
                                    * CORRECTION_PERCENTAGE / (a.invMass + b.invMass);
           
        manifold->a->position = Vector3Add(manifold->a->position,
            Vector3Scale(manifold->contacts[i].normal,-correction_magnitude*a.invMass));

        manifold->b->position = Vector3Add(manifold->b->position,
            Vector3Scale(manifold->contacts[i].normal,correction_magnitude*b.invMass));

        Vector3 relative_velocity = Vector3Subtract(b.velocity,a.velocity);
        float normalVelocity = Vector3DotProduct(relative_velocity,manifold->contacts[0].normal);

        if (normalVelocity > 0) //Objects are moving away from each other, no need for impulse
            return;

        float restitution = fabsf(normalVelocity) < RESTITUTION_VELOCITY_THRESHOLD
          ? 0 : RESTITUTION_COEFFICIENT;

        float impulseMagnitude = -(1+ restitution)*normalVelocity/(a.invMass+b.invMass);
        Vector3 impulse = Vector3Scale(manifold->contacts[0].normal,impulseMagnitude);

        manifold->a->velocity = Vector3Subtract(manifold->a->velocity,Vector3Scale(impulse,a.invMass));
        manifold->b->velocity = Vector3Add(manifold->b->velocity,Vector3Scale(impulse,b.invMass));
    }
}

Vector3 Collision_Normal (float p_x,float p_y,float p_z)
{
    if (p_x < p_y && p_x < p_z)
        return (Vector3){1.0f,0.0f,0.0f};
    else if (p_y < p_x && p_y < p_z)
        return (Vector3){0.0f,1.0f,0.0f};
    else 
        return (Vector3){0.0f,0.0f,1.0f};
}

float Collision_MinPenetration (float p_x,float p_y,float p_z)
{
    // if (p_x <= p_y && p_x <= p_z)
    //     return p_x;

    // if (p_y <= p_x && p_y <= p_z)
    //     return p_y;

    // if (p_z <= p_x && p_z <= p_y)
    //     return p_z;

    return fminf ( p_x, fminf(p_y,p_z));
}