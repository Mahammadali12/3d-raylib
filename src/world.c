#include "world.h"

void World_Init(World *w)
{
    w->bodies[0] = (Body){
        .position    = { -1.0f, 1.0f, 0.0f }, 
        .velocity    = { 0.0f, 0.0f, 0.0f },
        .halfExtents = {1.0f,1.0f,1.0f},
        .restitution = 0.6f,
        .mass        = 100.0f,
        .invMass     = 1/100.0f,
    };
    w->bodies[1] = (Body){
        .position    = { 2.0f, 1.0f, 0.0f }, 
        .velocity    = { 0.0f, 0.0f, 0.0f },
        .halfExtents = {1.0f,1.0f,1.0f},
        .restitution = 0.6f,
        .mass        = 1000.0f,
        .invMass     = 1/1000.f,
    };
    w->bodies[2] = (Body){
        .position    = { 0.0f, -0.5f, 0.0f }, 
        .velocity    = { 0.0f, 0.0f, 0.0f },
        .halfExtents = {100.0f,0.5f,100.0f},
        .restitution = 0.6f,
        .mass        = 0.0f,
        .invMass     = 0.0f,
    };
    w->count = 3;
}
