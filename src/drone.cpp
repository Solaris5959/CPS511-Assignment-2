#include <raylib.h>
#include <raymath.h>
#include <rlgl.h>
#include <algorithm>
#include <cmath>

#include "drone.h"
#include "config.h"
#include "renderer.h"
#include "collision.h"

using namespace Config;

// Unified OBB overlap test:
// - Outer OBB against static world (houses, walls, warehouse, treeline)
// - 3-part U-shaped OBBs against unattached packages
static bool DroneCollidesWithWorld(Vector3 pos, float yawDeg, float grabberExt,
                                   const std::vector<Collider> &colliders, int ignorePackageId)
{
    OBB outer = MakeDroneOuterOBB(pos, yawDeg);
    auto parts = MakeDronePackageOBBs(pos, yawDeg, grabberExt);

    for (const auto &c : colliders)
    {
        if (c.type == ColliderType::Package)
        {
            if (c.id == ignorePackageId) continue;
            // Broad phase: all 3 sub-parts lie strictly inside outer
            if (!OBBOverlap(outer, c.obb)) continue;
            for (const auto &p : parts)
            {
                if (OBBOverlap(p, c.obb)) return true;
            }
        }
        else
        {
            if (OBBOverlap(outer, c.obb)) return true;
        }
    }
    return false;
}

Drone::Drone(Vector3 startPosition) // Constructor, handles drone and primitives
{
    position = startPosition;
    position.y += DRONE_FLOOR;
    rotorSpeed = ROTOR_OFF_SPEED;
    velocity = Vector3Zero();

    onState = false;
}

float Drone::getYawAngle()
{
    return yawAngle;
}

float Drone::getPitchAngle()
{
    return pitchAngle;
}

float Drone::getRollAngle()
{
    return rollAngle;
}

Vector3 Drone::getPosition()
{
    return position;
}

void Drone::addVelocity(Vector3 acceleration) // Add velocity derived from user input to drone velocity
{
    // Get current yaw rotation in radians
    float rotateAngleRadians = yawAngle * DEG2RAD;

    // Create rotation matrix for the incoming acceleration from the yaw
    Matrix rotation = MatrixRotateY(rotateAngleRadians);

    //
    Vector3 worldAcceleration = Vector3Transform(acceleration, rotation);

    velocity = Vector3Add(velocity, worldAcceleration);
}

void Drone::yaw(float deltaAngle) // Rotate the drone about the Y axis, clamped to [0,359]
{
    yawAngle += deltaAngle;

    if (yawAngle >= 360)
        yawAngle -= 360;
    if (yawAngle < 0)
        yawAngle += 360;
}

void Drone::resetToOrigin() // Return drone to origin with 0 velocity
{
    position = { DRONE_SPAWN_POS.x, DRONE_FLOOR, DRONE_SPAWN_POS.z };
    velocity = Vector3Zero();
    yawAngle = 0.0f;
    pitchAngle = 0.0f;
    rollAngle = 0.0f;
    grabberExtension = 0.2f;
    rotorSpeed = ROTOR_OFF_SPEED;
    onState = false;
}

void Drone::update(const std::vector<Collider> &colliders, int ignorePackageId)
{
    float dt = std::min(GetFrameTime(), 0.05f);

    if (IsKeyPressed(KEY_SPACE))
        onState = !onState;
    if (IsKeyPressed(KEY_F1) || IsKeyPressed(KEY_HOME))
        resetToOrigin();

    // Widen / narrow gripper (Z widens, X narrows) with contact check
    float prevExt = grabberExtension;
    if (IsKeyDown(KEY_Z)) grabberExtension += GRABBER_SPEED * dt;
    if (IsKeyDown(KEY_X)) grabberExtension -= GRABBER_SPEED * dt;
    grabberExtension = std::clamp(grabberExtension, GRABBER_MIN_EXT, GRABBER_MAX_EXT);

    if (grabberExtension != prevExt &&
        DroneCollidesWithWorld(position, yawAngle, grabberExtension, colliders, ignorePackageId))
    {
        grabberExtension = prevExt; // Stop jaws at package contact
    }

    float targetRotorSpeed = ROTOR_OFF_SPEED;

    if (onState)
    {
        Vector3 inputDir = { 0.0f, 0.0f, 0.0f };
        targetRotorSpeed = ROTOR_NORMAL_SPEED;

        if (IsKeyDown(KEY_W)) inputDir.z += 1.0f;
        if (IsKeyDown(KEY_S)) inputDir.z -= 1.0f;
        if (IsKeyDown(KEY_A)) inputDir.x += 1.0f;
        if (IsKeyDown(KEY_D)) inputDir.x -= 1.0f;

        if (IsKeyDown(KEY_R))
        {
            inputDir.y += 1.0f;
            targetRotorSpeed = ROTOR_FAST_SPEED;
        }
        if (IsKeyDown(KEY_F))
        {
            inputDir.y -= 1.0f;
            targetRotorSpeed = ROTOR_SLOW_SPEED;
        }

        if (Vector3Length(inputDir) > 0.0f)
        {
            inputDir = Vector3Scale(inputDir, SPEED_INCREMENT * dt);
            addVelocity(inputDir);
        }

        // Yaw left or right (guarded against world bounds & all OBB colliders)
        float prevYaw = yawAngle;
        if (IsKeyDown(KEY_Q)) yaw(YAW_SPEED * dt);
        if (IsKeyDown(KEY_E)) yaw(-YAW_SPEED * dt);

        if (yawAngle != prevYaw)
        {
            OBB rotatedOuter = MakeDroneOuterOBB(position, yawAngle);
            if (OBBOutOfWorldBounds(rotatedOuter) ||
                DroneCollidesWithWorld(position, yawAngle, grabberExtension, colliders, ignorePackageId))
            {
                yawAngle = prevYaw;
            }
        }
    }
    else
    {
        velocity.y -= G * dt;
    }

    rotorSpeed += (targetRotorSpeed - rotorSpeed) * 3.0f * dt;

    updatePosition(colliders, ignorePackageId);
}

void Drone::updatePosition(const std::vector<Collider> &colliders, int ignorePackageId)
{
    float dt = std::min(GetFrameTime(), 0.05f);
    constexpr float SKIN_EPS    = 0.001f;
    constexpr float MAX_SUBSTEP = 0.07f; // < half of 0.20 wall thickness (prevents thin-wall tunneling)

    // Spin rotors
    rotorAngle += rotorSpeed * dt;
    if (rotorAngle >= 360.0f) rotorAngle -= 360.0f;
    if (rotorAngle < 0.0f)    rotorAngle += 360.0f;

    float currentSpeed = Vector3Length(velocity);
    if (onState && currentSpeed > MAX_SPEED)
        velocity = Vector3Scale(velocity, MAX_SPEED / currentSpeed);
    if (currentSpeed < 0.05f)
        velocity = Vector3Zero();

    // Update pitch and roll based on local horizontal velocity
    Matrix invYaw = MatrixRotateY(-yawAngle * DEG2RAD);
    Vector3 localVelocity = Vector3Transform(velocity, invYaw);

    float targetPitch = (localVelocity.z / MAX_SPEED) * MAX_PITCH;
    float targetRoll  = -(localVelocity.x / MAX_SPEED) * MAX_ROLL;
    pitchAngle = std::clamp(targetPitch, -MAX_PITCH, MAX_PITCH);
    rollAngle  = std::clamp(targetRoll, -MAX_ROLL, MAX_ROLL);

    // =========================================================================
    // PASS 1: Vertical (Y) Resolution — Ground, Roofs, Warehouse, Package Tops
    // =========================================================================
    float dy = velocity.y * dt;
    if (dy != 0.0f)
    {
        float oldY = position.y;
        float targetY = oldY + dy;
        position.y = targetY;

        bool hit = false;
        auto snapYInterval = [&](float relMinY, float relMaxY, float boxMinY, float boxMaxY)
        {
            float sweptMinY = std::min(oldY, targetY) + relMinY;
            float sweptMaxY = std::max(oldY, targetY) + relMaxY;
            if (sweptMinY < boxMaxY && sweptMaxY > boxMinY)
            {
                hit = true;
                float snapY = (dy > 0.0f)
                    ? (boxMinY - relMaxY - SKIN_EPS)
                    : (boxMaxY - relMinY + SKIN_EPS);
                if (dy > 0.0f) position.y = std::min(position.y, std::max(oldY, snapY));
                else           position.y = std::max(position.y, std::min(oldY, snapY));
            }
        };

        OBB outer = MakeDroneOuterOBB(position, yawAngle);
        auto pkgParts = MakeDronePackageOBBs(position, yawAngle, grabberExtension);

        for (const auto &c : colliders)
        {
            float cMinY = c.obb.center.y - c.obb.halfSize.y;
            float cMaxY = c.obb.center.y + c.obb.halfSize.y;

            if (c.type == ColliderType::Package)
            {
                if (c.id == ignorePackageId) continue;
                if (!OBBOverlapXZ(outer, c.obb)) continue;
                for (const auto &part : pkgParts)
                {
                    if (OBBOverlapXZ(part, c.obb))
                    {
                        float relMinY = (part.center.y - position.y) - part.halfSize.y;
                        float relMaxY = (part.center.y - position.y) + part.halfSize.y;
                        snapYInterval(relMinY, relMaxY, cMinY, cMaxY);
                    }
                }
            }
            else if (OBBOverlapXZ(outer, c.obb))
            {
                snapYInterval(-DRONE_BOTTOM_EXT, DRONE_TOP_EXT, cMinY, cMaxY);
            }
        }

        // Explicit ground-plane collision (y = 0)
        if (position.y < DRONE_BOTTOM_EXT)
        {
            position.y = DRONE_BOTTOM_EXT;
            hit = true;
        }

        if (DroneCollidesWithWorld(position, yawAngle, grabberExtension, colliders, ignorePackageId))
        {
            position.y = oldY;
            hit = true;
        }
        if (hit) velocity.y = 0.0f;
    }

    // Hard floor guard even when dy == 0
    if (position.y < DRONE_BOTTOM_EXT)
    {
        position.y = DRONE_BOTTOM_EXT;
        velocity.y = 0.0f;
    }

    // =========================================================================
    // PASS 2: Horizontal (XZ) Resolution — Sub-Stepped 2D SAT MTV for All OBBs
    // =========================================================================
    float totalDistXZ = sqrtf(velocity.x * velocity.x + velocity.z * velocity.z) * dt;
    if (totalDistXZ > 0.0f)
    {
        int subSteps = std::max(1, (int)ceilf(totalDistXZ / MAX_SUBSTEP));
        float subDt = dt / (float)subSteps;

        for (int step = 0; step < subSteps; ++step)
        {
            float stepStartX = position.x;
            float stepStartZ = position.z;

            position.x += velocity.x * subDt;
            position.z += velocity.z * subDt;

            // Iterative MTV pushout resolves walls, corners, roofs, and angled packages smoothly
            for (int iter = 0; iter < 4; ++iter)
            {
                bool anyPush = false;
                OBB outer = MakeDroneOuterOBB(position, yawAngle);
                auto pkgParts = MakeDronePackageOBBs(position, yawAngle, grabberExtension);

                auto applyPush = [&](Vector2 pushDir, float depth)
                {
                    position.x += pushDir.x * (depth + SKIN_EPS);
                    position.z += pushDir.y * (depth + SKIN_EPS);

                    // Strip only the velocity component pushing into the face (preserves sliding)
                    float vDotN = velocity.x * pushDir.x + velocity.z * pushDir.y;
                    if (vDotN < 0.0f)
                    {
                        velocity.x -= vDotN * pushDir.x;
                        velocity.z -= vDotN * pushDir.y;
                    }
                    anyPush = true;
                };

                for (const auto &c : colliders)
                {
                    if (c.type == ColliderType::Package)
                    {
                        if (c.id == ignorePackageId) continue;
                        if (!OBBOverlap(outer, c.obb)) continue;
                        for (const auto &part : pkgParts)
                        {
                            Vector2 pushDir = { 0.0f, 0.0f };
                            float depth = 0.0f;
                            if (OBBOverlap(part, c.obb, &pushDir, &depth))
                            {
                                applyPush(pushDir, depth);
                                outer = MakeDroneOuterOBB(position, yawAngle);
                                pkgParts = MakeDronePackageOBBs(position, yawAngle, grabberExtension);
                            }
                        }
                    }
                    else
                    {
                        Vector2 pushDir = { 0.0f, 0.0f };
                        float depth = 0.0f;
                        if (OBBOverlap(outer, c.obb, &pushDir, &depth))
                        {
                            applyPush(pushDir, depth);
                            outer = MakeDroneOuterOBB(position, yawAngle);
                            pkgParts = MakeDronePackageOBBs(position, yawAngle, grabberExtension);
                        }
                    }
                }

                // Clamp drone OBB inside the 64x64 map perimeter
                Vector2 halfXZ = GetOBBHalfExtentsXZ(outer);
                float minX = -WORLD_HALF_BOUND + halfXZ.x + SKIN_EPS;
                float maxX =  WORLD_HALF_BOUND - halfXZ.x - SKIN_EPS;
                float minZ = -WORLD_HALF_BOUND + halfXZ.y + SKIN_EPS;
                float maxZ =  WORLD_HALF_BOUND - halfXZ.y - SKIN_EPS;

                if (position.x < minX) { position.x = minX; if (velocity.x < 0.0f) velocity.x = 0.0f; anyPush = true; }
                if (position.x > maxX) { position.x = maxX; if (velocity.x > 0.0f) velocity.x = 0.0f; anyPush = true; }
                if (position.z < minZ) { position.z = minZ; if (velocity.z < 0.0f) velocity.z = 0.0f; anyPush = true; }
                if (position.z > maxZ) { position.z = maxZ; if (velocity.z > 0.0f) velocity.z = 0.0f; anyPush = true; }

                if (!anyPush) break;
            }

            // Safety net: if wedged tightly between two obstacles, revert this substep cleanly
            OBB finalOuter = MakeDroneOuterOBB(position, yawAngle);
            if (OBBOutOfWorldBounds(finalOuter) ||
                DroneCollidesWithWorld(position, yawAngle, grabberExtension, colliders, ignorePackageId))
            {
                position.x = stepStartX;
                position.z = stepStartZ;
                velocity.x = 0.0f;
                velocity.z = 0.0f;
                break;
            }
        }
    }

    // Decay velocity, independent of framerate
    float decayMultiplier = powf(PRESERVED_VELOCITY, dt);
    velocity = Vector3Scale(velocity, decayMultiplier);

    // If rotors are off, do not damp falling gravity
    if (!onState)
        velocity.y = (velocity.y / decayMultiplier);
}

void Drone::Draw()
{
    // Rotation matrices for the 3 axis of movement driven rotation
    Matrix rotPitch = MatrixRotateX(pitchAngle * DEG2RAD);
    Matrix rotRoll = MatrixRotateZ(rollAngle * DEG2RAD);
    Matrix rotYaw = MatrixRotateY(yawAngle * DEG2RAD);

    // Combine all 3 rotations into a single matrix
    Matrix combinedRotation = MatrixMultiply(MatrixMultiply(rotRoll, rotPitch), rotYaw);

    // Create translation matrix of drone in world coordinates
    Matrix translation = MatrixTranslate(position.x, position.y, position.z);

    // Create `drone world` coordinates by applying the combined rotation, then the translation.
    // `drone world` is the parent transformation for all components of the drone.
    Matrix droneWorld = MatrixMultiply(combinedRotation, translation);

    // Call the segmented draw routines
    DrawChassis(droneWorld);
    DrawExoFrame(droneWorld);
    DrawGrabbers(droneWorld, grabberExtension);
    DrawArmsAndRotors(droneWorld);
}

void Drone::DrawChassis(const Matrix &droneWorld)
{
    Matrix droneBodyLocal = TRS(
        Vector3Zero(),
        Vector3UnitY, 0,
        {BODY_WIDTH, BODY_HEIGHT, BODY_LENGTH});
    DrawModelWithWorldMatrix(cubeModel, ParentChild(droneWorld, droneBodyLocal), lighting, COLOUR_CHASSIS);

    Matrix droneHeadLocal = TRS(
        {0, 0, BODY_LENGTH / 2 + 0.15f},
        Vector3UnitY, 0,
        {0.65f, 0.5f, 0.3f});

    DrawModelWithWorldMatrix(cubeModel, ParentChild(droneWorld, droneHeadLocal), lighting, COLOUR_ACCENT);
}

void Drone::DrawExoFrame(const Matrix &droneWorld)
{
    float cx = (BODY_WIDTH / 2.0f) + EXO_MARGIN;
    float cy = (BODY_HEIGHT / 2.0f) + EXO_MARGIN;
    float cz = (BODY_LENGTH / 2.0f) + EXO_MARGIN;

    float pipeRad = EXO_PIPE_THICK / 2.0f;

    // Corner Boxes/Junctions
    for (int x : {-1, 1})
    {
        for (int y : {-1, 1})
        {
            for (int z : {-1, 1})
            {
                Matrix cornerLocal = TRS({cx * x, cy * y, cz * z}, Vector3UnitY, 0, {EXO_CORNER_SIZE, EXO_CORNER_SIZE, EXO_CORNER_SIZE});
                DrawModelWithWorldMatrix(cubeModel, ParentChild(droneWorld, cornerLocal), lighting, COLOUR_MECHANICAL);
            }
        }
    }

    // Longitudinal Pipes (Z-axis)
    for (int x : {-1, 1})
    {
        for (int y : {-1, 1})
        {
            Matrix pipeLocal = TRS(
                {cx * x, cy * y, -cz},
                {1.0f, 0.0f, 0.0f}, 90.0f * DEG2RAD,
                {pipeRad, cz * 2.0f, pipeRad});
            DrawModelWithWorldMatrix(cylModel, ParentChild(droneWorld, pipeLocal), lighting, COLOUR_FRAME);
        }
    }

    // Lateral Pipes (X-axis)
    for (int y : {-1, 1})
    {
        for (int z : {-1, 1})
        {
            Matrix pipeLocal = TRS(
                {cx, cy * y, cz * z},
                {0.0f, 0.0f, 1.0f}, 90.0f * DEG2RAD,
                {pipeRad, cx * 2.0f, pipeRad});
            DrawModelWithWorldMatrix(cylModel, ParentChild(droneWorld, pipeLocal), lighting, COLOUR_FRAME);
        }
    }

    // Vertical Pipes (Y-axis)
    for (int x : {-1, 1})
    {
        for (int z : {-1, 1})
        {
            Matrix pipeLocal = TRS(
                {cx * x, -cy, cz * z},
                Vector3UnitY, 0.0f,
                {pipeRad, cy * 2.0f, pipeRad});
            DrawModelWithWorldMatrix(cylModel, ParentChild(droneWorld, pipeLocal), lighting, COLOUR_FRAME);
        }
    }
}

void Drone::DrawGrabbers(const Matrix &droneWorld, float grabberExt)
{
    // Calculate offsets for legs and grabber based on grabber extension
    float legXBase = (BODY_WIDTH / 2.0f) + grabberExt;
    float strutWidth = grabberExt;
    float strutCenterX = (BODY_WIDTH / 2.0f) + (grabberExt / 2.0f) - 0.05f;

    // Horizontal sliding struts (Mechanical)
    Matrix leftStrutLocal = TRS({strutCenterX, -(BODY_HEIGHT / 2.0f), 0.0f}, Vector3UnitY, 0, {strutWidth, 0.08f, BODY_LENGTH * 0.4f});
    DrawModelWithWorldMatrix(cubeModel, ParentChild(droneWorld, leftStrutLocal), lighting, COLOUR_MECHANICAL);
    Matrix rightStrutLocal = TRS({-strutCenterX, -(BODY_HEIGHT / 2.0f), 0.0f}, Vector3UnitY, 0, {strutWidth, 0.08f, BODY_LENGTH * 0.4f});
    DrawModelWithWorldMatrix(cubeModel, ParentChild(droneWorld, rightStrutLocal), lighting, COLOUR_MECHANICAL);

    // Top Rails, Legs, and Skids (Frame)
    Matrix leftTopRailLocal = TRS({legXBase - 0.05f, -(BODY_HEIGHT / 2.0f), 0.0f}, Vector3UnitY, 0, {0.1f, 0.1f, BODY_LENGTH});
    DrawModelWithWorldMatrix(cubeModel, ParentChild(droneWorld, leftTopRailLocal), lighting, COLOUR_FRAME);
    Matrix rightTopRailLocal = TRS({-(legXBase - 0.05f), -(BODY_HEIGHT / 2.0f), 0.0f}, Vector3UnitY, 0, {0.1f, 0.1f, BODY_LENGTH});
    DrawModelWithWorldMatrix(cubeModel, ParentChild(droneWorld, rightTopRailLocal), lighting, COLOUR_FRAME);

    Matrix leftFrontLegLocal = TRS({legXBase - 0.05f, -(BODY_HEIGHT / 2.0f) - 0.3f, (BODY_LENGTH / 2.0) - 0.05f}, Vector3UnitY, 0, {0.1f, 0.6f, 0.1f});
    DrawModelWithWorldMatrix(cubeModel, ParentChild(droneWorld, leftFrontLegLocal), lighting, COLOUR_FRAME);
    Matrix rightFrontLegLocal = TRS({-(legXBase - 0.05f), -(BODY_HEIGHT / 2.0f) - 0.3f, (BODY_LENGTH / 2.0f) - 0.05f}, Vector3UnitY, 0, {0.1f, 0.6f, 0.1f});
    DrawModelWithWorldMatrix(cubeModel, ParentChild(droneWorld, rightFrontLegLocal), lighting, COLOUR_FRAME);

    Matrix leftBackLegLocal = TRS({legXBase - 0.05f, -(BODY_HEIGHT / 2.0f) - 0.3f, -(BODY_LENGTH / 2.0f) + 0.05f}, Vector3UnitY, 0, {0.1f, 0.6f, 0.1f});
    DrawModelWithWorldMatrix(cubeModel, ParentChild(droneWorld, leftBackLegLocal), lighting, COLOUR_FRAME);
    Matrix rightBackLegLocal = TRS({-(legXBase - 0.05f), -(BODY_HEIGHT / 2.0f) - 0.3f, -(BODY_LENGTH / 2.0f) + 0.05f}, Vector3UnitY, 0, {0.1f, 0.6f, 0.1f});
    DrawModelWithWorldMatrix(cubeModel, ParentChild(droneWorld, rightBackLegLocal), lighting, COLOUR_FRAME);

    Matrix leftSkidLocal = TRS({legXBase - 0.05f, -(BODY_HEIGHT / 2.0f) - 0.55f, 0.0f}, Vector3UnitY, 0, {0.1f, 0.1f, BODY_LENGTH});
    DrawModelWithWorldMatrix(cubeModel, ParentChild(droneWorld, leftSkidLocal), lighting, COLOUR_FRAME);
    Matrix rightSkidLocal = TRS({-(legXBase - 0.05f), -(BODY_HEIGHT / 2.0f) - 0.55f, 0.0f}, Vector3UnitY, 0, {0.1f, 0.1f, BODY_LENGTH});
    DrawModelWithWorldMatrix(cubeModel, ParentChild(droneWorld, rightSkidLocal), lighting, COLOUR_FRAME);

    // Inward-facing grabber teeth (Accent)
    Matrix leftToothLocal = TRS({legXBase - 0.2f, -(BODY_HEIGHT / 2.0f) - 0.55f, 0.0f}, Vector3UnitY, 0, {0.2f, 0.05f, BODY_LENGTH * 0.4f});
    DrawModelWithWorldMatrix(cubeModel, ParentChild(droneWorld, leftToothLocal), lighting, COLOUR_ACCENT);
    Matrix rightToothLocal = TRS({-(legXBase - 0.2f), -(BODY_HEIGHT / 2.0f) - 0.55f, 0.0f}, Vector3UnitY, 0, {0.2f, 0.05f, BODY_LENGTH * 0.4f});
    DrawModelWithWorldMatrix(cubeModel, ParentChild(droneWorld, rightToothLocal), lighting, COLOUR_ACCENT);
}

void Drone::DrawArmsAndRotors(const Matrix &droneWorld)
{
    // Draw 4 arms about chassis
    for (int i = 0; i < 4; i++)
    {
        // Stretch and offset arms before rotating them by globally
        // configured rotation angles
        Matrix armScale = MatrixScale(ARM_WIDTH, ARM_HEIGHT, ARM_LENGTH);
        Matrix armOutwardOffset = MatrixTranslate(0.0f, 0.0f, ARM_OFFSET);
        Matrix armYawRotation = MatrixRotateY(ARM_ANGLES[i] * DEG2RAD);

        Matrix armLocal = MatrixMultiply(MatrixMultiply(armScale, armOutwardOffset), armYawRotation);
        Matrix armWorld = ParentChild(droneWorld, armLocal);
        DrawModelWithWorldMatrix(cylModel, armWorld, lighting, COLOUR_FRAME); // Matching arms to frame ties the design together

        // Reverse scaling of arms
        Matrix unscaledRotorMountLocal = TRS({0, 0, 0.95f}, Vector3UnitY, 0, {1.0f / ARM_WIDTH, 1.0f / ARM_HEIGHT, 1.0f / ARM_LENGTH});
        Matrix rotorAnchorWorld = ParentChild(armWorld, unscaledRotorMountLocal);

        // Motor Housing
        Matrix motorHousingLocal = TRS({0, -0.05f, 0}, Vector3UnitY, 0.0f, {0.1f, 0.2f, 0.1f});
        DrawModelWithWorldMatrix(cylModel, ParentChild(rotorAnchorWorld, motorHousingLocal), lighting, COLOUR_FRAME);

        // Rotor
        float spinDirection = (i % 2 == 0) ? 1.0f : -1.0f;
        float currentShaftAngle = rotorAngle * spinDirection;

        // Set shaft scale, then apply offsets and rotation for bottom and top segments
        Matrix motorShaftScale = MatrixScale(0.05, 0.25f, 0.05);
        Matrix motorShaftTopLocal = TRS({0, 0.05, 0}, Vector3UnitY, currentShaftAngle * DEG2RAD, UNIT_VECTOR);
        Matrix motorShaftBottomLocal = TRS({0, -0.2f, 0}, Vector3UnitY, -currentShaftAngle * DEG2RAD, UNIT_VECTOR); // Spin opposite

        // Create shaft world coordinate system for rotors
        Matrix motorShaftTopWorld = ParentChild(rotorAnchorWorld, motorShaftTopLocal);
        Matrix motorShaftBottomWorld = ParentChild(rotorAnchorWorld, motorShaftBottomLocal);

        DrawModelWithWorldMatrix(cylModel, MatrixMultiply(motorShaftScale, motorShaftTopWorld), lighting, COLOUR_MECHANICAL);
        DrawModelWithWorldMatrix(cylModel, MatrixMultiply(motorShaftScale, motorShaftBottomWorld), lighting, COLOUR_MECHANICAL);

        // Upper Rotors
        DrawRotorSet(motorShaftTopWorld, 0.2f);

        // Lower Rotors
        DrawRotorSet(motorShaftBottomWorld, 0.05f);
    }
}

void Drone::DrawRotorSet(Matrix parentShaftWorld, float yOffset)
{
    for (int j = 0; j < 3; j++)
    {
        // Scale, then twist (rotate about Z), then offset, then rotate about shaft (Y)
        Matrix bladeScale = MatrixScale(0.1f, 0.02f, 0.7f);
        Matrix bladeTwist = MatrixRotateZ(30.0f * DEG2RAD);
        Matrix bladeOffset = MatrixTranslate(0.0f, yOffset, 0.35f);
        Matrix bladeSpin = MatrixRotateY(120.0f * j * DEG2RAD);
        Matrix bladeLocal = MatrixMultiply(MatrixMultiply(MatrixMultiply(bladeScale, bladeTwist), bladeOffset), bladeSpin);

        DrawModelWithWorldMatrix(cubeModel, ParentChild(parentShaftWorld, bladeLocal), lighting, COLOUR_ROTORS);
    }
}
