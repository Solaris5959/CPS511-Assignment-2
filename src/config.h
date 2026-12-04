#pragma once
#include "raylib.h"

namespace Config
{
    // Drone Movement (all per unit time)
    inline constexpr float YAW_SPEED = 50.0f;           // Speed of drone yaw
    inline constexpr float SPEED_INCREMENT = 5.0f;      // Acceleration of movement
    inline constexpr float PRESERVED_VELOCITY = 0.15f;  // Percentage of current velocity to maintain in next movement
    inline constexpr float MAX_SPEED = 10.0f;           // Maximum velocity vector len

    inline constexpr float MAX_PITCH = 30.0f;   // In local Z (degrees)
    inline constexpr float MAX_ROLL = 30.0f;    // In local X (degrees)

    inline constexpr float G = 9.81f; // Gravity constant for when drone is off

    // Screen/UI
    inline constexpr int SCREEN_WIDTH = 1600;
    inline constexpr int SCREEN_HEIGHT = 900;
    inline constexpr int ORTHO_VIEW_SIZE = 380;

    // Rendering
    inline const float AMBIENT_STRENGTH = 0.25f;     // Baseline ambient light
    inline const float SPECULAR_STRENGTH = 0.60f;    // Strength of specular highlights
    inline const float SHININESS = 200.0f;           // Baseline shininess of all materials
    inline const float SPOTLIGHT_INNER_CUTOFF = cos(12.5f * DEG2RAD);
    inline const float SPOTLIGHT_OUTER_CUTOFF = cos(17.5f * DEG2RAD);

    // Scene
    // -- Tarmac
    inline constexpr Vector3 TARMAC_POS   = {-8.0f, 0.0f, -22.0f};
    inline constexpr float TARMAC_WIDTH   = 26.0f;  // X span: [-21.0, +5.0]
    inline constexpr float TARMAC_DEPTH   = 14.0f;  // Z span: [-29.0, -15.0]
    inline constexpr int TARMAC_COLS      = 13;     // Subdivisions along X (2.0 units/cell)
    inline constexpr int TARMAC_ROWS      = 7;      // Subdivisions along Z (2.0 units/cell)
    inline constexpr float TARMAC_TILE_U  = 6.5f;   // Horizontal UV tiling
    inline constexpr float TARMAC_TILE_V  = 3.5f;   // Vertical UV tiling (matches 26:14 aspect)

    // Light Colours
    inline constexpr Vector3 LIGHT_COLOUR_DAY = {1.0f, 1.0f, 1.0f};      // Bright white sun
    inline constexpr Vector3 LIGHT_COLOUR_NIGHT = {0.1f, 0.15f, 0.3f};   // Dim, moody blue moonlight
    inline constexpr Vector3 SPOTLIGHT_COLOUR = {1.0f, 0.95f, 0.8f};

    // Drone Rendering
    inline const Color COLOUR_GROUND = (Color){0, 117, 44, 255};        // Dark Green
    inline const Color COLOUR_CHASSIS = (Color){210, 200, 180, 255};    // Pale Sand / Bone
    inline const Color COLOUR_FRAME = (Color){40, 45, 35, 255};         // Deep Olive
    inline const Color COLOUR_MECHANICAL = (Color){120, 110, 100, 255}; // Muddy Steel
    inline const Color COLOUR_ROTORS = (Color){20, 18, 15, 255};        // Very Dark Brown/Black
    inline const Color COLOUR_ACCENT = (Color){160, 70, 60, 255};       // Faded Brick Red

    inline constexpr float DRONE_FLOOR = 0.9f;  // Derived from leg height + half body height

    // All in degrees per unit time
    inline constexpr float ROTOR_FAST_SPEED = 3240.0f;      // When ascending
    inline constexpr float ROTOR_NORMAL_SPEED = 2160.0f;    // When no vertical change
    inline constexpr float ROTOR_SLOW_SPEED = 1440.0f;      // When descending
    inline constexpr float ROTOR_OFF_SPEED = 0.0f;          // When drone off

    inline constexpr float BODY_WIDTH = 0.75f;      // Main drone chassis width  (Local X)
    inline constexpr float BODY_LENGTH = 1.15f;     // Main drone chassis length (Local Z)
    inline constexpr float BODY_HEIGHT = 0.6f;      // Main drone chassis height (Local Y)
    inline constexpr float EXO_MARGIN = 0.0f;       // Clearance between chassis and roll cage
    inline constexpr float EXO_PIPE_THICK = 0.08f;  // Thickness of the cage pipes
    inline constexpr float EXO_CORNER_SIZE = 0.1f;  // Size of corner junction boxes
    inline constexpr float ARM_WIDTH = 0.1f;        // Drone arm width  (Local X)
    inline constexpr float ARM_HEIGHT = 0.1f;       // Drone arm height (Local Y)
    inline constexpr float ARM_LENGTH = 1.2f;       // Drone arm length (Local Z)

    inline const float armAngularOffset = atan(BODY_LENGTH / BODY_WIDTH) * RAD2DEG; // Puts arms at corners of main body
    inline const float ARM_ANGLES[4] = {
        90.0f - armAngularOffset,
        90.0f + armAngularOffset,
        270.0f - armAngularOffset,
        270.0f + armAngularOffset};
    inline constexpr float ARM_OFFSET = 0.375f + (ARM_LENGTH / 2.0f);   // Offset of rotor block from arms (Local Z)

    inline constexpr Vector3 UNIT_VECTOR = {1.0f, 1.0f, 1.0f};  // Used for filling scaling transformations

    // Camera Control
    inline constexpr Vector3 THIRD_PERSON_OFFSET = {0.0f, 2.5f, -5.0f}; // Camera position relative to drone (behind, above)
    inline constexpr Vector3 THIRD_PERSON_TARGET = {0.0f, 0.0f, 0.0f};  // Point camera at drone (local origin)
    inline constexpr float THIRD_PERSON_FOV = 45.0f;

    inline constexpr Vector3 ORTHO_CAM_OFFSET = {0.0f, 1.2f, 0.0f};     // Above max tilted skid height
    inline constexpr Vector3 ORTHO_CAM_TARGET = {0.0f, 0.0f, 0.0f};     // Point straight down
    inline constexpr float ORTHO_CAM_FOVY = 4.2f;                       // World-unit span of the square ortho view

    // Collision
    inline constexpr float DRONE_LOCAL_HALF_X = 1.85f;  // 3.70 total width across rotors
    inline constexpr float DRONE_LOCAL_HALF_Z = 2.50f;  // 5.00 total length across rotors
    inline constexpr float DRONE_BOTTOM_EXT   = DRONE_FLOOR; // 0.90 below chassis center (skid bottom)
    inline constexpr float DRONE_TOP_EXT      = 0.35f;  // 0.35 above chassis center (exoframe top)
    inline constexpr float WORLD_HALF_BOUND   = 32.0f;  // 64x64 map perimeter

    // Gripper & Packages
    inline constexpr float GRABBER_MIN_EXT    = 0.15f; // Inner jaw gap = 0.45
    inline constexpr float GRABBER_MAX_EXT    = 1.00f; // Inner jaw gap = 2.15
    inline constexpr float GRABBER_SPEED      = 1.2f;  // Units per second (Z/X)
    inline constexpr float DRONE_BELLY_EXT    = 0.34f; // Bottom of sliding struts below chassis center
    inline constexpr float PACKAGE_FALL_SPEED = 4.0f;  // Constant drop speed on V release
    inline constexpr Vector3 DRONE_SPAWN_POS  = {1.5f, 0.0f, -22.0f}; // Open pad on east side of tarmac

    // Auto-Grab & Delivery
    inline constexpr float AUTO_MOVE_SPEED    = 4.0f;  // Horizontal centering speed (units/sec)
    inline constexpr float AUTO_YAW_SPEED     = 90.0f; // Auto-rotation speed (deg/sec)
    inline constexpr float AUTO_DESCEND_SPEED = 2.5f;  // Auto-descent speed (units/sec)
    inline constexpr float DETECT_MAX_HEIGHT  = 6.0f;  // Max height above package top for detection
    inline constexpr float DETECT_Z_MARGIN    = 0.20f; // Extra Z forgiveness for coarse positioning
    inline constexpr float MIN_RELEASE_HEIGHT = 0.25f; // Min clearance above house roof to allow drop

    // Laser Scanner
    inline constexpr float LASER_SCAN_DURATION   = 2.5f;  // Duration of one left-to-right scan (seconds)
    inline constexpr float LASER_BAND_HALF_WIDTH = 0.14f; // Half-width of outer red glow (world units)

    // In-World Monitor
    inline constexpr Vector3 MONITOR_POS = {-8.2f, 0.0f, -13.2f}; // Right of road, tarmac side
    inline constexpr float MONITOR_YAW   = 155.0f;                // Angled toward drone spawn & tarmac
}