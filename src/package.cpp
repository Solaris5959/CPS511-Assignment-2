#include <raylib.h>
#include <raymath.h>
#include <cmath>

#include "package.h"
#include "config.h"
#include "renderer.h"

using namespace Config;

package::package(Vector3 startingPos, Vector3 boxSize, Color boxColor, float startingYaw)
    : position(startingPos), size(boxSize), yawAngle(startingYaw), color(boxColor)
{
}

BoundingBox package::getBoundingBox() const
{
    float rad = yawAngle * DEG2RAD;
    float c = fabsf(cosf(rad));
    float s = fabsf(sinf(rad));
    float halfX = (size.x * 0.5f) * c + (size.z * 0.5f) * s;
    float halfZ = (size.x * 0.5f) * s + (size.z * 0.5f) * c;
    float halfY = size.y * 0.5f;

    return {
        {position.x - halfX, position.y - halfY, position.z - halfZ},
        {position.x + halfX, position.y + halfY, position.z + halfZ}
    };
}

void package::followDrone(Vector3 dronePos, float droneYaw)
{
    // Seat package top flush beneath the drone's chassis struts
    position.x = dronePos.x;
    position.y = dronePos.y - DRONE_BELLY_EXT - (size.y * 0.5f);
    position.z = dronePos.z;
    yawAngle = droneYaw;
}

void package::updateFall(float dt, const std::vector<Collider> &colliders, int selfId)
{
    if (!falling)
        return;

    float halfY = size.y * 0.5f;
    float oldY = position.y;
    float targetY = oldY - PACKAGE_FALL_SPEED * dt;
    position.y = targetY;

    // Swept vertical box so the falling package never tunnels through a roof surface
    BoundingBox swept = getBoundingBox();
    swept.min.y = targetY - halfY;
    swept.max.y = oldY + halfY;

    bool landed = false;
    for (const auto &c : colliders)
    {
        if (c.type == ColliderType::Package && c.id == selfId)
            continue;
        if (AABBOverlap(swept, c.box))
        {
            float landY = c.box.max.y + halfY;
            if (landY <= oldY + 0.01f)
            {
                position.y = (position.y < landY) ? landY : position.y;
                landed = true;
            }
        }
    }

    // Ground / tarmac plane check (y = 0)
    if (position.y - halfY <= 0.0f)
    {
        position.y = halfY;
        landed = true;
    }

    if (landed)
        falling = false;
}

void package::Draw(const Matrix &worldRoot) const
{
    Matrix pkgLocal = TRS(position, Vector3UnitY, yawAngle * DEG2RAD, size);
    DrawModelWithWorldMatrix(cubeModel, ParentChild(worldRoot, pkgLocal), lighting, color);
}