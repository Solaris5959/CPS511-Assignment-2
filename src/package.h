#pragma once
#include <raylib.h>
#include <vector>
#include "collision.h"

/**
 * \class package
 * \brief Represents a deliverable rectangular package in the 3D scene.
 *
 * Tracks the package's position, size, orientation, texture, and whether it is
 * resting, carried by the drone, or falling onto a surface.
 */
class package
{
private:
    Vector3 position;
    Vector3 size;
    float yawAngle = 0.0f;
    float pitchAngle = 0.0f;
    float rollAngle = 0.0f;
    Texture2D texture;
    bool attached = false;
    bool falling = false;

public:
    /**
     * \brief Creates a package at a starting spot with a given size, texture, and heading.
     *
     * \param startingPos World-space center of the package
     * \param boxSize Width (X), height (Y), and depth (Z) of the box
     * \param boxTexture Texture drawn on the faces of the box
     * \param startingYaw Initial rotation around the Y axis in degrees
     */
    package(Vector3 startingPos, Vector3 boxSize, Texture2D boxTexture, float startingYaw = 0.0f);

    /**
     * \brief Returns the package's current center position in world coordinates.
     *
     * \returns 3D world position
     */
    Vector3 getPosition() const { return position; }

    /**
     * \brief Returns the package's width, height, and depth.
     *
     * \returns 3D size vector
     */
    Vector3 getSize() const { return size; }

    /**
     * \brief Returns the package's current yaw angle in degrees.
     *
     * \returns Yaw angle in degrees
     */
    float getYawAngle() const { return yawAngle; }

    /**
     * \brief Returns true if the package is currently held by the drone.
     */
    bool isAttached() const { return attached; }

    /**
     * \brief Returns true if the package is currently dropping after being released.
     */
    bool isFalling() const { return falling; }

    /**
     * \brief Marks the package as attached or detached from the drone.
     *
     * \param state True when grabbed, false when detached
     */
    void setAttached(bool state)
    {
        attached = state;
        if (state) falling = false;
    }

    /**
     * \brief Detaches the package and starts its vertical drop animation.
     */
    void startFall()
    {
        attached = false;
        falling = true;
    }

    /**
     * \brief Builds the package's combined roll, pitch, and yaw rotation matrix.
     *
     * \returns 4x4 rotation matrix
     */
    Matrix getRotationMatrix() const;

    /**
     * \brief Calculates how far the rotated box reaches along world X, Y, and Z.
     *
     * \returns Half-extents of the package in world axes
     */
    Vector3 getWorldHalfExtents() const;

    /**
     * \brief Builds an upright OBB around the package for collision tests.
     *
     * \returns OBB matching the package's position, size, and yaw
     */
    OBB getOBB() const;

    /**
     * \brief Moves and tilts the package so it stays locked inside the drone's claws.
     *
     * \param dronePos Drone center position in world coordinates
     * \param dronePitch Drone pitch angle in degrees
     * \param droneRoll Drone roll angle in degrees
     * \param droneYaw Drone yaw angle in degrees
     * \param yOffset Vertical offset captured between package and drone when grabbed
     */
    void followDrone(Vector3 dronePos, float dronePitch, float droneRoll, float droneYaw, float yOffset);

    /**
     * \brief Drops the package straight down at constant speed until it lands on a roof or ground.
     *
     * \param dt Frame delta time in seconds
     * \param colliders Active scene colliders to land on
     * \param selfId This package's index so it does not collide with itself
     */
    void updateFall(float dt, const std::vector<Collider> &colliders, int selfId);

    /**
     * \brief Draws the textured package in the 3D scene.
     *
     * \param worldRoot Root world transform matrix
     */
    void Draw(const Matrix &worldRoot) const;
};