#pragma once
#include <raylib.h>
#include <vector>
#include "collision.h"

class package
{
private:
    Vector3 position;
    Vector3 size;
    float yawAngle = 0.0f;
    float pitchAngle = 0.0f;
    float rollAngle = 0.0f;
    Color color;
    bool attached = false;
    bool falling = false;

public:
    package(Vector3 startingPos, Vector3 boxSize, Color boxColor, float startingYaw = 0.0f);

    Vector3 getPosition() const { return position; }
    Vector3 getSize() const { return size; }
    float getYawAngle() const { return yawAngle; }
    float getPitchAngle() const { return pitchAngle; }
    float getRollAngle() const { return rollAngle; }
    bool isAttached() const { return attached; }
    bool isFalling() const { return falling; }

    void setAttached(bool state)
    {
        attached = state;
        if (state) falling = false;
    }
    void startFall()
    {
        attached = false;
        falling = true;
    }

    Matrix getRotationMatrix() const;
    Vector3 getWorldHalfExtents() const;
    OBB getOBB() const;

    void followDrone(Vector3 dronePos, float dronePitch, float droneRoll, float droneYaw, float yOffset);
    void updateFall(float dt, const std::vector<Collider> &colliders, int selfId);
    void Draw(const Matrix &worldRoot) const;
};