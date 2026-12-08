#include "world.h"
#include <stdio.h>

void World_Init(World *w)
{
    w->bodies[0] = (Body){
        .position    = { -1.0f, 1.0f, 0.0f }, 
        .velocity    = { 0.0f, 0.0f, 0.0f },
        .halfExtents = {1.0f,1.0f,1.0f},
        .restitution = 0.6f,
        .mass        = 100.0f,
        .invMass     = 1/100.0f,
        .angularVelocity = { 0.0f, 0.0f, 0.0f },
        .quaternion  = { 0.0f, 0.0f, 0.0f, 1.0f },
        .torque      = { 0.0f, 0.0f, 0.0f }, 
    };
    w->bodies[1] = (Body){
        .position    = { 2.0f, 1.0f, 0.0f }, 
        .velocity    = { 0.0f, 0.0f, 0.0f },
        .halfExtents = {1.0f,1.0f,1.0f},
        .restitution = 0.6f,
        .mass        = 1000.0f,
        .invMass     = 1/1000.f,
        .angularVelocity = { 0.0f, 0.0f, 0.0f },
        .quaternion  = { 0.0f, 0.0f, 0.0f, 1.0f },
        .torque      = { 0.0f, 0.0f, 0.0f }, 
    };
    w->bodies[2] = (Body){
        .position    = { 0.0f, -0.5f, 0.0f }, 
        .velocity    = { 0.0f, 0.0f, 0.0f },
        .halfExtents = {100.0f,0.5f,100.0f},
        .restitution = 0.6f,
        .mass        = 0.0f,
        .invMass     = 0.0f,
        .angularVelocity = { 0.0f, 0.0f, 0.0f },
        .quaternion  = { 0.0f, 0.0f, 0.0f, 1.0f },
        .torque      = { 0.0f, 0.0f, 0.0f }, 
    };
    w->count = 3;
    World_SetInvIntertia(w);
}


void World_SetInvIntertia(World *w)
{

    for (int i = 0; i < w->count; i++)
    {
        if (w->bodies[i].mass == 0)
        {
            w->bodies[i].invInertia = (Vector3){0.0,0.0,0.0}; continue;
        }

        //! temporary formule for cubes
        float edge = w->bodies[i].halfExtents.x*2;
        float inertia = w->bodies[i].mass*(edge*edge + edge*edge)/12;
        // printf("%f\n",inertia);
        
        w->bodies[i].invInertia = (Vector3){1/inertia,1/inertia,1/inertia};
    }
}
