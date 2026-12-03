#pragma once
#include <raylib.h>
#include <vector>
#include "collision.h"

class package
{
private:
    Vector3 position; // Center of box in world space
    Vector3 size;     // Width (X), Height (Y), Depth (Z)
    float yawAngle = 0.0f;
    Color color;
    bool attached = false;
    bool falling = false;

public:
    package(Vector3 startingPos, Vector3 boxSize, Color boxColor, float startingYaw = 0.0f);

    Vector3 getPosition() const { return position; }
    Vector3 getSize() const { return size; }
    float getYawAngle() const { return yawAngle; }
    bool isAttached() const { return attached; }
    bool isFalling() const { return falling; }

    void setAttached(bool state)
    {
        attached = state;
        if (state)
            falling = false;
    }
    void startFall()
    {
        attached = false;
        falling = true;
    }

    // Yaw-aware world AABB (matches exact box when yaw == 0)
    BoundingBox getBoundingBox() const;

    // Keeps package seated directly under the drone chassis while carried
    void followDrone(Vector3 dronePos, float droneYaw);

    // Constant-speed vertical drop until bottom hits a roof, ground, or another package
    void updateFall(float dt, const std::vector<Collider> &colliders, int selfId);

    void Draw(const Matrix &worldRoot) const;
};