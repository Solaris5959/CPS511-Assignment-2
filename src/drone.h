#pragma once
#include <raylib.h>
#include <vector>
#include "collision.h"
#include "package.h"

enum class GrabState
{
    Idle,
    Aligning,
    Descending,
    Closing
};

enum class DropStatus
{
    NotCarrying,
    NotOverRoof,
    TooLow,
    Ready
};

/**
 * \class Drone
 * \brief Holds the drone's flight state, collision logic, gripper controls, and drawing routines.
 *
 * Tracks the drone's position, velocity, tilt angles, rotor spin, and gripper opening.
 * Reads user flight and gripper inputs, prevents collisions with buildings and packages,
 * runs the automatic package grab sequence, and draws the full hierarchical drone model.
 */
class Drone
{
private:
    Vector3 position;
    Vector3 velocity;
    float yawAngle = 0.0f;
    float pitchAngle = 0.0f;
    float rollAngle = 0.0f;
    float rotorAngle = 0.0f;
    float grabberExtension = 0.2f;

    float rotorSpeed;
    bool onState;

    // State for package detection, auto-grab, carrying, and dropping
    GrabState grabState = GrabState::Idle;
    int detectedPackageId = -1;
    int targetPackageId = -1;
    int heldPackageId = -1;
    int justReleasedPackageId = -1;
    float heldOffsetY = 0.0f;

    float grabTargetX = 0.0f;
    float grabTargetY = 0.0f;
    float grabTargetZ = 0.0f;
    float grabTargetYaw = 0.0f;
    float grabTargetExt = 0.2f;

    /**
     * \brief Checks if a package should be ignored in drone collision checks.
     *
     * \param pkgId Index of the package in the packages list
     * \returns True if the package is being carried or was just dropped
     */
    bool shouldIgnorePackage(int pkgId) const;

    /**
     * \brief Builds a collision box for the carried package at a test drone position.
     *
     * \param pos Test drone position
     * \param yawDeg Test drone yaw angle in degrees
     * \param packages Scene packages list
     * \param outOBB Output collision box for the carried package
     * \returns True if the drone is carrying a package and outOBB was filled
     */
    bool getCarriedOBBAt(Vector3 pos, float yawDeg, const std::vector<package> &packages, OBB &outOBB) const;

    /**
     * \brief Checks whether the drone or its carried package hits anything in the scene.
     *
     * \param pos Test drone position
     * \param yawDeg Test drone yaw angle in degrees
     * \param grabberExt Test gripper opening amount
     * \param colliders Active world colliders
     * \param packages Scene packages list
     * \returns True if there is a collision
     */
    bool collidesWithWorld(Vector3 pos, float yawDeg, float grabberExt,
                           const std::vector<Collider> &colliders,
                           const std::vector<package> &packages) const;

    /**
     * \brief Looks for the closest grounded package sitting inside the open grippers.
     *
     * \param packages Scene packages list
     * \returns Index of the detected package, or -1 if none is inside the grippers
     */
    int findDetectedPackage(const std::vector<package> &packages) const;

    /**
     * \brief Sets up target coordinates and starts the auto-grab sequence on a package.
     *
     * \param pkgId Index of the package to pick up
     * \param packages Scene packages list
     */
    void beginAutoGrab(int pkgId, const std::vector<package> &packages);

    /**
     * \brief Moves the drone step-by-step through centering, descending, and closing on a package.
     *
     * \param dt Frame delta time in seconds
     * \param packages Scene packages list
     * \param colliders Active world colliders
     */
    void updateAutoGrab(float dt, std::vector<package> &packages, const std::vector<Collider> &colliders);

    /**
     * \brief Moves the drone using its current velocity, resolves collisions, and updates tilt.
     *
     * Steps rotor rotation, caps speed, leans the drone into movement, resolves vertical
     * and horizontal collisions against buildings and packages, and slows velocity down.
     *
     * \param colliders Active world colliders
     * \param packages Scene packages list
     */
    void updatePosition(const std::vector<Collider> &colliders, const std::vector<package> &packages);

    /**
     * \brief Draws the drone's main body (including textured top/rear faces) and nose.
     *
     * \param droneWorld Parent drone world transform matrix
     */
    void DrawChassis(const Matrix &droneWorld);

    /**
     * \brief Draws the outer roll-cage frame around the drone body.
     *
     * \param droneWorld Parent drone world transform matrix
     */
    void DrawExoFrame(const Matrix &droneWorld);

    /**
     * \brief Draws the sliding struts, legs, skids, and inward grabber teeth.
     *
     * \param droneWorld Parent drone world transform matrix
     * \param grabberExtension Current outward slide distance of the claws
     */
    void DrawGrabbers(const Matrix &droneWorld, float grabberExtension);

    /**
     * \brief Draws the 4 arms, motor housings, spinning shafts, and rotor blades.
     *
     * \param droneWorld Parent drone world transform matrix
     */
    void DrawArmsAndRotors(const Matrix &droneWorld);

    /**
     * \brief Draws a set of 3 angled blades around a single rotor shaft.
     * \see DrawArmsAndRotors
     *
     * \param parentShaftWorld World transform of the spinning rotor shaft
     * \param yOffset Height offset along the shaft
     */
    void DrawRotorSet(Matrix parentShaftWorld, float yOffset);

public:
    /**
     * \brief Creates the drone at a starting ground position with rotors turned off.
     *
     * \param startPosition Starting X/Y/Z location on the ground
     */
    Drone(Vector3 startPosition);

    /**
     * \brief Returns the drone's current yaw angle in degrees.
     */
    float getYawAngle();

    /**
     * \brief Returns the drone's current pitch angle in degrees.
     */
    float getPitchAngle();

    /**
     * \brief Returns the drone's current roll angle in degrees.
     */
    float getRollAngle();

    /**
     * \brief Returns the drone's current world position.
     */
    Vector3 getPosition();

    /**
     * \brief Returns how far the gripper skids are currently slid open.
     */
    float getGrabberExtension() const { return grabberExtension; }

    /**
     * \brief Returns the index of the currently detected package, or -1 if none.
     */
    int getDetectedPackageId() const { return detectedPackageId; }

    /**
     * \brief Returns the index of the package being auto-grabbed, or -1 if idle.
     */
    int getTargetPackageId() const { return targetPackageId; }

    /**
     * \brief Returns the index of the package currently carried, or -1 if empty.
     */
    int getHeldPackageId() const { return heldPackageId; }

    /**
     * \brief Returns true while the automatic grab animation is running.
     */
    bool isGrabbing() const { return grabState != GrabState::Idle; }

    /**
     * \brief Checks whether the carried package is over a house roof and high enough to drop.
     *
     * \param packages Scene packages list
     * \param colliders Colliders containing the house delivery roofs
     * \returns DropStatus describing whether a drop is allowed
     */
    DropStatus getDropStatus(const std::vector<package> &packages, const std::vector<Collider> &colliders) const;

    /**
     * \brief Adds local thrust acceleration rotated by the drone's current yaw.
     *
     * \param acceleration Local thrust vector to add to velocity
     */
    void addVelocity(Vector3 acceleration);

    /**
     * \brief Turns the drone left or right around the Y axis.
     *
     * \param deltaAngle Change in yaw angle in degrees
     */
    void yaw(float deltaAngle);

    /**
     * \brief Resets the drone back to the tarmac pad with rotors off and zero speed.
     *
     * If a package is being carried, it is released to drop before resetting.
     *
     * \param packages Scene packages list
     */
    void resetToOrigin(std::vector<package> &packages);

    /**
     * \brief Reads user input each frame and updates flight, gripper, grab, and drop state.
     *
     * \param packages Scene packages list
     * \param colliders Active world colliders
     */
    void update(std::vector<package> &packages, const std::vector<Collider> &colliders);

    /**
     * \brief Draws the drone hierarchy in the 3D scene.
     *
     * \see DrawChassis
     * \see DrawExoFrame
     * \see DrawGrabbers
     * \see DrawArmsAndRotors
     *
     * \param grabbersOnly When true, draws only the skids/claws so the upper body doesn't block the pickup camera
     */
    void Draw(bool grabbersOnly = false);
};