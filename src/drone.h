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
 * \brief Class to draw, hold the state of, and perform user input operations on a drone.
 *
 * The Drone class contains information on the drone's world position, relative yaw/pitch/roll,
 * and velocity. Reads user input controls to influence the velocity, which in turn drives changes
 * in world position, collision resolution, and package pickup/release.
 *
 * Additionally holds drawing functions for the drone, which apply the local transformations within
 * the context of their parent coordinate systems. Some of these transformations are driven by the
 * state of the drone (the rotor spin and gripper opening, for example).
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

    // Pickup / carry / drop state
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
     * \brief Checks whether a package ID should be skipped in drone collision tests.
     *
     * \param pkgId Index of the package in the scene package list
     * \returns True if the package is currently held or clearing the drone right after release
     */
    bool shouldIgnorePackage(int pkgId) const;

    /**
     * \brief Builds the world-space OBB for the currently carried package at a candidate drone pose.
     *
     * \param pos Candidate drone world position
     * \param yawDeg Candidate drone yaw in degrees
     * \param packages Scene packages list
     * \param outOBB Output OBB if a package is currently held
     * \returns True if a package is held and outOBB was populated
     */
    bool getCarriedOBBAt(Vector3 pos, float yawDeg, const std::vector<package> &packages, OBB &outOBB) const;

    /**
     * \brief Tests whether the drone (and any carried package) overlaps any active scene collider.
     *
     * \param pos Candidate drone world position
     * \param yawDeg Candidate drone yaw in degrees
     * \param grabberExt Candidate gripper extension
     * \param colliders Active frame colliders
     * \param packages Scene packages list
     * \returns True if an overlap is detected
     */
    bool collidesWithWorld(Vector3 pos, float yawDeg, float grabberExt,
                           const std::vector<Collider> &colliders,
                           const std::vector<package> &packages) const;

    /**
     * \brief Finds the closest grounded package encompassed by the open grippers.
     *
     * \param packages Scene packages list
     * \returns Index of the detected package, or -1 if none qualifies
     */
    int findDetectedPackage(const std::vector<package> &packages) const;

    /**
     * \brief Initializes targets and enters the automatic grab sequence for a detected package.
     *
     * \param pkgId Index of the detected package
     * \param packages Scene packages list
     */
    void beginAutoGrab(int pkgId, const std::vector<package> &packages);

    /**
     * \brief Steps the automatic centering, alignment, descent, and gripper closure sequence.
     *
     * \param dt Clamped frame delta time
     * \param packages Scene packages list
     * \param colliders Active frame colliders
     */
    void updateAutoGrab(float dt, std::vector<package> &packages, const std::vector<Collider> &colliders);

    /**
     * \brief Helper to apply velocity to current position, resolve OBB collisions, and step tilt.
     *
     * Handles framerate-independent stepping of rotor rotation, vertical and sub-stepped horizontal
     * collision resolution against static geometry and packages, ground/perimeter clamping, tilt
     * updates, and velocity decay.
     */
    void updatePosition(const std::vector<Collider> &colliders, const std::vector<package> &packages);

    /**
     * \brief Helper to draw drone chassis in context of drone coordinates.
     *
     * \param droneWorld Parent Drone rotation and translation matrix
     */
    void DrawChassis(const Matrix &droneWorld);

    /**
     * \brief Helper to draw drone roll-cage/exo-frame in context of drone coordinates.
     *
     * \param droneWorld Parent Drone rotation and translation matrix
     */
    void DrawExoFrame(const Matrix &droneWorld);

    /**
     * \brief Helper to draw drone skids and grabbers in context of drone coordinates.
     *
     * Draws the skids/legs of the drone, as well as the dynamic grabber arms
     * attached to them. Opening amount is driven by parameter, which is clamped
     * by globally configured values so as to not break the model.
     *
     * \param droneWorld Parent Drone rotation and translation matrix
     * \param grabberExtension Current offset of grabbers
     */
    void DrawGrabbers(const Matrix &droneWorld, float grabberExtension);

    /**
     * \brief Helper to draw drone arms and rotors in context of drone coordinates.
     *
     * Draws 4 arms and 2 sets of rotors per arm. Rotors rotate with their parent
     * shaft, in opposite directions to their neighbours (both laterally and
     * vertically).
     *
     * \param droneWorld Parent Drone rotation and translation matrix
     */
    void DrawArmsAndRotors(const Matrix &droneWorld);

    /**
     * \brief Helper to draw a set of 3 rotor blades at a given offset in Y.
     *
     * Draws the rotor blades given a parent world matrix and y offset. Applies
     * the scaling to create rotor shape, twists/rotates them about Z so they are
     * 'lifting' air in realistic ways, then offsets about the shaft and rotates
     * them 0, 120, 240 degrees.
     * \see DrawArmsAndRotors
     *
     * \param parentShaftWorld World coordinate system of parent rotor shaft
     * \param yOffset Offset to draw rotors relative to base of shaft cylModel
     */
    void DrawRotorSet(Matrix parentShaftWorld, float yOffset);

public:
    /**
     * \brief Drone object constructor
     *
     * Initializes drone world position, rotor spinning speed, velocity, and on-state.
     *
     * \param startPosition 3D Vector of starting position
     */
    Drone(Vector3 startPosition);

    /**
     * \brief Returns current drone yaw angle in degrees.
     */
    float getYawAngle();

    /**
     * \brief Returns current drone pitch angle in degrees.
     */
    float getPitchAngle();

    /**
     * \brief Returns current drone roll angle in degrees.
     */
    float getRollAngle();

    /**
     * \brief Returns current drone position in world coordinates.
     */
    Vector3 getPosition();

    /**
     * \brief Returns current lateral extension of the gripper skids.
     */
    float getGrabberExtension() const { return grabberExtension; }

    /**
     * \brief Returns index of the currently detected package, or -1 if none.
     */
    int getDetectedPackageId() const { return detectedPackageId; }

    /**
     * \brief Returns index of the package currently being auto-grabbed, or -1 if idle.
     */
    int getTargetPackageId() const { return targetPackageId; }

    /**
     * \brief Returns index of the currently secured package, or -1 if empty-handed.
     */
    int getHeldPackageId() const { return heldPackageId; }

    /**
     * \brief Returns true while an automatic grab sequence is running.
     */
    bool isGrabbing() const { return grabState != GrabState::Idle; }

    /**
     * \brief Evaluates whether the carried package is over a delivery roof and high enough to drop.
     *
     * \param packages Scene packages list
     * \param colliders Static or active colliders containing delivery roofs
     * \returns Current drop readiness state
     */
    DropStatus getDropStatus(const std::vector<package> &packages, const std::vector<Collider> &colliders) const;

    /**
     * \brief Applies acceleration to the drone's current velocity relative to current yaw.
     *
     * \param acceleration 3D acceleration vector to be applied to the velocity
     */
    void addVelocity(Vector3 acceleration);

    /**
     * \brief Increments drone's yaw angle by deltaAngle.
     *
     * \param deltaAngle The change in yaw angle, positive or negative
     */
    void yaw(float deltaAngle);

    /**
     * \brief Resets drone to the tarmac spawn pad with zero velocity and rotors off.
     *
     * Releases any carried package before resetting position, orientation, gripper state,
     * and flight state. Triggered by F1 or Home.
     *
     * \param packages Scene packages list
     */
    void resetToOrigin(std::vector<package> &packages);

    /**
     * \brief Update function called every frame to handle user input, pickup/drop, and movement.
     *
     * \param packages Scene packages list
     * \param colliders Active frame colliders
     */
    void update(std::vector<package> &packages, const std::vector<Collider> &colliders);

    /**
     * \brief Creates coordinate system for drone and calls helper draw functions to draw the drone.
     *
     * \see DrawChassis(const Matrix &droneWorld)
     * \see DrawExoFrame(const Matrix &droneWorld)
     * \see DrawGrabbers(const Matrix &droneWorld, float grabberExtension)
     * \see DrawArmsAndRotors(const Matrix &droneWorld)
     * 
     * \param grabbersOnly Flag for self-culling in orthographic camera
     */
    void Draw(bool grabbersOnly = false);
};