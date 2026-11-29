#include "collision.h"
#include <stdio.h>
#include <raymath.h>
#include <math.h>

CollisionManifold Collision_Overlap (Body a, Body b)
{
    float overlap_x = fabsf(a.position.x - b.position.x);
    float sum_x = a.halfExtents.x + b.halfExtents.x;
    
    float overlap_y = fabsf(a.position.y - b.position.y);
    float sum_y = a.halfExtents.y + b.halfExtents.y;

    float overlap_z = fabsf(a.position.z - b.position.z);
    float sum_z = a.halfExtents.z + b.halfExtents.z;

    if((sum_x >= overlap_x) && (sum_y >= overlap_y) && (sum_z >= overlap_z))
    {
        printf("Collission\n");
        // return true;
    }

    

    float penetration_x = sum_x - overlap_x;
    float penetration_y = sum_y - overlap_y;
    float penetration_z = sum_z - overlap_z;
    

    // return false;
}

void Collisison_Resolve(CollisionManifold manifold)
{
    const Body a = *manifold.a;
    const Body b = *manifold.b;

    for (int i = 0; i < manifold.contactCount; i++)
    {
        float correction_magnitude = max(manifold.contacts[i].penetration - POSITIONAL_SLOP) 
                                    * CORRECTION_PERCENTAGE / (a.invMass + b.invMass);
           
        manifold.a->position = Vector3Add(manifold.a->position,
            Vector3Scale(manifold.contacts[i].normal,correction_magnitude*a.invMass));

        manifold.b->position = Vector3Add(manifold.b->position,
            Vector3Scale(manifold.contacts[i].normal,correction_magnitude*b.invMass));
    }
}