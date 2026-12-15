/*
 * Project: 3D Autonomous Spacecraft Docking Simulator
 * Language: C++ (OpenGL Fixed-Function Pipeline, GLU, FreeGLUT/GLUT)
 * Compatible with: Code::Blocks + MinGW + FreeGLUT (Windows / Linux)
 *
 * Demonstrates:
 *  - 3D coordinate transformations (translation, rotation, scaling)
 *  - Hierarchical 3D modeling (Space Station, Solar Arrays, Docking Port, Spacecraft)
 *  - State-based autonomous docking (Initialization -> Approach -> Alignment -> Final Approach -> Docked / Aborted)
 *  - Delta-time physics & proportional orientation/position control
 *  - Proximity & alignment-based docking/abort detection
 *  - Multi-camera system (Default, Spacecraft Follow, Docking Close-Up, Free Camera)
 *  - Smooth shading, dual-light illumination, material properties, and 2D HUD overlay
 */

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

#if defined(__APPLE__)
#include <GLUT/glut.h>
#elif defined(__has_include)
#if __has_include(<GL/freeglut.h>)
#include <GL/freeglut.h>
#else
#include <GL/glut.h>
#endif
#else
#include <GL/freeglut.h>
#endif

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <sstream>
#include <iomanip>
#include <string>
#include <vector>

// ============================================================================
// Constants & Mathematical Helpers
// ============================================================================

const float PI = 3.14159265358979323846f;
const float DEG2RAD = PI / 180.0f;
const float RAD2DEG = 180.0f / PI;

struct Vec3 {
    float x, y, z;

    Vec3() : x(0.0f), y(0.0f), z(0.0f) {}
    Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}

    Vec3 operator+(const Vec3& o) const { return Vec3(x + o.x, y + o.y, z + o.z); }
    Vec3 operator-(const Vec3& o) const { return Vec3(x - o.x, y - o.y, z - o.z); }
    Vec3 operator*(float s) const { return Vec3(x * s, y * s, z * s); }

    float lengthSq() const { return x * x + y * y + z * z; }
    float length() const { return std::sqrt(lengthSq()); }

    Vec3 normalized() const {
        float len = length();
        if (len < 1e-6f) return Vec3(0.0f, 0.0f, 0.0f);
        return Vec3(x / len, y / len, z / len);
    }

    static float dot(const Vec3& a, const Vec3& b) {
        return a.x * b.x + a.y * b.y + a.z * b.z;
    }

    static Vec3 cross(const Vec3& a, const Vec3& b) {
        return Vec3(
            a.y * b.z - a.z * b.y,
            a.z * b.x - a.x * b.z,
            a.x * b.y - a.y * b.x
        );
    }
};

static float clampFloat(float v, float lo, float hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static float wrapAngleDeg(float angle) {
    while (angle > 180.0f) angle -= 360.0f;
    while (angle < -180.0f) angle += 360.0f;
    return angle;
}

static float moveToward(float current, float target, float maxDelta) {
    float diff = target - current;
    if (std::fabs(diff) <= maxDelta) return target;
    return current + ((diff > 0.0f) ? maxDelta : -maxDelta);
}

// ============================================================================
// Simulation Types & Global State
// ============================================================================

enum DockingState {
    STATE_INITIALIZATION = 0,
    STATE_APPROACH,
    STATE_ALIGNMENT,
    STATE_FINAL_APPROACH,
    STATE_DOCKED,
    STATE_ABORTED
};

enum CameraMode {
    CAM_DEFAULT = 1,
    CAM_SPACECRAFT = 2,
    CAM_DOCKING = 3,
    CAM_FREE = 4
};

struct Star {
    float x, y, z;
    float r, g, b;
    float size;
};

struct AlignmentInfo {
    float distanceToPort;     // Distance from spacecraft docking collar to station port
    float lateralOffset;      // Radial offset (XY) from docking corridor centerline
    float forwardDot;         // Dot product between spacecraft forward and target direction (-Z)
    float angleErrorDeg;      // Angular mismatch in degrees
    float rollErrorDeg;       // Roll mismatch in degrees
    bool isAligned;           // True if within alignment corridor & attitude tolerance
    bool isDangerouslyClose;  // True if too close without proper alignment
};

// Window & Timing
int gWinWidth = 900;
int gWinHeight = 560;
int gLastTimeMs = 0;
float gSimTime = 0.0f;
float gSimSpeed = 1.0f;
bool gIsPaused = true;       // Starts paused in STATE_INITIALIZATION; SPACE begins approach
bool gShowHelp = true;
bool gShowGuides = true;

// Quadric handle for GLU cylinders/spheres/disks
GLUquadric* gQuadric = nullptr;

// Starfield
std::vector<Star> gStars;

// Station & Docking Port Constants
// Station is centered at (0,0,0). Docking port extends along +Z to z = +6.5.
const Vec3 DOCK_PORT_POS(0.0f, 0.0f, 6.5f);
const Vec3 DOCK_APPROACH_DIR(0.0f, 0.0f, -1.0f);  // Spacecraft forward vector when docked
const float CRAFT_NOSE_OFFSET = 3.15f;            // Distance from craft center to nose docking collar
const Vec3 STAGING_POINT(0.0f, 0.0f, 20.5f);      // Corridor entry point in front of docking port

// Spacecraft State (local forward is -Z)
Vec3 gCraftPos(15.0f, 8.5f, 40.0f);
Vec3 gCraftVel(0.0f, 0.0f, 0.0f);
float gCraftYaw = 32.0f;       // Degrees around Y
float gCraftPitch = -14.0f;    // Degrees around X
float gCraftRoll = 22.0f;      // Degrees around Z
float gCraftSpeed = 0.0f;
float gEngineThrottle = 0.0f;  // 0.0 .. 1.0 for exhaust glow

// RCS Thruster Visual Indicators (firing intensity 0..1)
bool gRcsLeftActive = false;
bool gRcsRightActive = false;
bool gRcsUpActive = false;
bool gRcsDownActive = false;
bool gRcsRetroActive = false;

// Docking State & Fault Simulation
DockingState gDockState = STATE_INITIALIZATION;
AlignmentInfo gAlignment = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, false, false };
std::string gAbortReason = "";
bool gFaultInjected = false;

// Camera State
CameraMode gCameraMode = CAM_DEFAULT;
Vec3 gFreeCamPos(22.0f, 11.0f, 36.0f);
float gFreeCamYaw = -28.0f;    // 0 deg looks toward -Z
float gFreeCamPitch = -12.0f;
Vec3 gChaseCamPos(19.0f, 9.5f, 54.0f);

// ============================================================================
// Forward Declarations
// ============================================================================

void initOpenGL();
void initStars();
void resetSimulation();
Vec3 getSpacecraftForward();
Vec3 getSpacecraftDockingTip();
AlignmentInfo calculateAlignment();
void detectDocking();
void updateSimulation(float dt);
void updateCamera(float dt);
void drawStars();
void drawSpaceEnvironment();
void drawSolidCylinderCapped(float baseRadius, float topRadius, float height, int slices);
void drawSolarPanelWing(float sideSign);
void drawDockingPort();
void drawSpaceStation();
void drawSpacecraft();
void drawHUD();
void display();
void reshape(int w, int h);
void idle();
void keyboard(unsigned char key, int x, int y);
void specialKeyboard(int key, int x, int y);

// ============================================================================
// Kinematics & Alignment Math
// ============================================================================

/*
 * Computes the spacecraft's world-space forward unit vector.
 * In spacecraft local space, forward is (0, 0, -1).
 * The rendering transform applies:
 *   glRotatef(gCraftYaw,   0, 1, 0);
 *   glRotatef(gCraftPitch, 1, 0, 0);
 *   glRotatef(gCraftRoll,  0, 0, 1);
 * Applying Ry(yaw) * Rx(pitch) * Rz(roll) to (0, 0, -1):
 *   Rz(roll) * (0, 0, -1) = (0, 0, -1)
 *   Rx(pitch) * (0, 0, -1) = (0, sin(pitch), -cos(pitch))
 *   Ry(yaw) * (...) = (-sin(yaw)*cos(pitch), sin(pitch), -cos(yaw)*cos(pitch))
 */
Vec3 getSpacecraftForward() {
    float yRad = gCraftYaw * DEG2RAD;
    float pRad = gCraftPitch * DEG2RAD;
    return Vec3(
        -std::sin(yRad) * std::cos(pRad),
        std::sin(pRad),
        -std::cos(yRad) * std::cos(pRad)
    ).normalized();
}

Vec3 getSpacecraftDockingTip() {
    return gCraftPos + getSpacecraftForward() * CRAFT_NOSE_OFFSET;
}

AlignmentInfo calculateAlignment() {
    AlignmentInfo info;
    Vec3 tipPos = getSpacecraftDockingTip();
    Vec3 forward = getSpacecraftForward();

    // Vector from tip to docking port
    Vec3 delta = DOCK_PORT_POS - tipPos;
    info.distanceToPort = delta.length();

    // Lateral offset perpendicular to the Z docking corridor
    info.lateralOffset = std::sqrt(tipPos.x * tipPos.x + tipPos.y * tipPos.y);

    // Alignment of spacecraft forward axis with target docking direction (0, 0, -1)
    info.forwardDot = clampFloat(Vec3::dot(forward, DOCK_APPROACH_DIR), -1.0f, 1.0f);
    info.angleErrorDeg = std::acos(info.forwardDot) * RAD2DEG;
    info.rollErrorDeg = std::fabs(wrapAngleDeg(gCraftRoll));

    // Strict alignment criteria required before final approach / docking
    info.isAligned = (info.lateralOffset < 0.25f) &&
                     (info.angleErrorDeg < 2.2f) &&
                     (info.rollErrorDeg < 2.5f);

    // Safety / abort check if spacecraft enters close proximity while badly misaligned
    info.isDangerouslyClose = (info.distanceToPort < 4.2f) &&
                              ((info.lateralOffset > 1.05f) ||
                               (info.angleErrorDeg > 10.0f) ||
                               (info.rollErrorDeg > 14.0f));

    return info;
}

// ============================================================================
// Simulation State Machine & Proximity Detection
// ============================================================================

void detectDocking() {
    gAlignment = calculateAlignment();

    if (gDockState == STATE_DOCKED || gDockState == STATE_ABORTED) {
        return;
    }

    // 1. Check collision with station outer envelope (solar wings / central body)
    // Station central module occupies roughly |x| <= 2.4, |y| <= 2.4, z in [-6.5, 6.4]
    // Solar trusses span |x| in [2.4, 20.0], |y| <= 2.8, |z| <= 2.5
    Vec3 tip = getSpacecraftDockingTip();
    bool hitStationHull = (std::fabs(tip.x) < 2.1f && std::fabs(tip.y) < 2.1f && tip.z < 6.25f && tip.z > -6.5f) &&
                          (gAlignment.lateralOffset > 0.60f || gAlignment.angleErrorDeg > 7.0f);
    bool hitSolarArray = (std::fabs(gCraftPos.x) > 4.2f && std::fabs(gCraftPos.x) < 20.5f &&
                          std::fabs(gCraftPos.y) < 3.2f && std::fabs(gCraftPos.z) < 3.6f);

    if (hitStationHull || hitSolarArray) {
        gDockState = STATE_ABORTED;
        gAbortReason = hitSolarArray ? "COLLISION RISK WITH SOLAR ARRAY" : "HULL COLLISION RISK AT STATION";
        gCraftVel = Vec3(0.0f, 0.0f, 0.0f);
        gCraftSpeed = 0.0f;
        gEngineThrottle = 0.0f;
        return;
    }

    // 2. Abort if spacecraft gets too close to the port without proper alignment
    if (gAlignment.isDangerouslyClose) {
        gDockState = STATE_ABORTED;
        gAbortReason = "PROXIMITY ABORT: EXCESSIVE MISALIGNMENT";
        gCraftVel = Vec3(0.0f, 0.0f, 0.0f);
        gCraftSpeed = 0.0f;
        gEngineThrottle = 0.0f;
        return;
    }

    // 3. Successful proximity-based docking capture
    bool captureAlignmentOK = (gAlignment.lateralOffset < 0.35f) &&
                              (gAlignment.angleErrorDeg < 3.5f) &&
                              (gAlignment.rollErrorDeg < 4.0f);

    if (gDockState == STATE_FINAL_APPROACH && gAlignment.distanceToPort <= 0.22f && captureAlignmentOK) {
        gDockState = STATE_DOCKED;
        gCraftPos = Vec3(0.0f, 0.0f, DOCK_PORT_POS.z + CRAFT_NOSE_OFFSET);
        gCraftVel = Vec3(0.0f, 0.0f, 0.0f);
        gCraftSpeed = 0.0f;
        gCraftYaw = 0.0f;
        gCraftPitch = 0.0f;
        gCraftRoll = 0.0f;
        gEngineThrottle = 0.0f;
        gRcsLeftActive = gRcsRightActive = gRcsUpActive = gRcsDownActive = gRcsRetroActive = false;
        gAlignment = calculateAlignment();
    }
}

void updateSimulation(float dt) {
    if (gIsPaused || gDockState == STATE_INITIALIZATION ||
        gDockState == STATE_DOCKED || gDockState == STATE_ABORTED) {
        gEngineThrottle = moveToward(gEngineThrottle, 0.0f, 3.0f * dt);
        return;
    }

    gRcsLeftActive = gRcsRightActive = gRcsUpActive = gRcsDownActive = gRcsRetroActive = false;
    gAlignment = calculateAlignment();

    // If misalignment fault was injected, steer off-axis toward the port to trigger proximity abort
    if (gFaultInjected) {
        Vec3 offTarget(1.6f, 0.9f, DOCK_PORT_POS.z);
        Vec3 toOff = (offTarget - gCraftPos).normalized();
        Vec3 desiredVel = toOff * 3.2f;
        gCraftVel = gCraftVel + (desiredVel - gCraftVel) * clampFloat(3.0f * dt, 0.0f, 1.0f);
        gCraftPos = gCraftPos + gCraftVel * dt;

        gCraftYaw = moveToward(wrapAngleDeg(gCraftYaw), 26.0f, 18.0f * dt);
        gCraftPitch = moveToward(gCraftPitch, 14.0f, 14.0f * dt);
        gCraftSpeed = gCraftVel.length();
        gEngineThrottle = 0.55f;
        gRcsRightActive = true;
        gRcsUpActive = true;
        detectDocking();
        return;
    }

    if (gDockState == STATE_APPROACH) {
        // Move smoothly toward the staging point along the docking corridor
        Vec3 toStaging = STAGING_POINT - gCraftPos;
        float distToStaging = toStaging.length();

        float targetSpeed = clampFloat(distToStaging * 0.55f, 3.0f, 7.2f);
        Vec3 desiredVel = (distToStaging > 0.01f) ? (toStaging.normalized() * targetSpeed) : Vec3(0.0f, 0.0f, 0.0f);

        // Smooth acceleration (avoids sudden jumps)
        float accelBlend = clampFloat(2.8f * dt, 0.0f, 1.0f);
        gCraftVel = gCraftVel + (desiredVel - gCraftVel) * accelBlend;
        gCraftPos = gCraftPos + gCraftVel * dt;

        // Coarse attitude convergence while approaching corridor
        gCraftYaw = moveToward(wrapAngleDeg(gCraftYaw), 12.0f, 8.5f * dt);
        gCraftPitch = moveToward(gCraftPitch, -4.0f, 5.0f * dt);
        gCraftRoll = moveToward(wrapAngleDeg(gCraftRoll), 8.0f, 6.5f * dt);

        gCraftSpeed = gCraftVel.length();
        gEngineThrottle = clampFloat(gCraftSpeed / 7.2f, 0.25f, 1.0f);

        // Transition to ALIGNMENT once near the corridor entry staging area
        if (distToStaging < 3.5f || gCraftPos.z <= 22.0f) {
            gDockState = STATE_ALIGNMENT;
        }
    }
    else if (gDockState == STATE_ALIGNMENT) {
        // Hold axial staging distance around z = 19.2 while centering XY and aligning orientation
        Vec3 targetHoldPos(0.0f, 0.0f, 19.2f);
        Vec3 errPos = targetHoldPos - gCraftPos;

        Vec3 desiredVel(
            clampFloat(errPos.x * 1.8f, -3.2f, 3.2f),
            clampFloat(errPos.y * 1.8f, -3.2f, 3.2f),
            clampFloat(errPos.z * 1.4f, -3.2f, 1.2f)
        );

        float blend = clampFloat(3.8f * dt, 0.0f, 1.0f);
        gCraftVel = gCraftVel + (desiredVel - gCraftVel) * blend;
        gCraftPos = gCraftPos + gCraftVel * dt;

        // Track previous angles to visualize active RCS thrusters
        float prevYaw = gCraftYaw;
        float prevPitch = gCraftPitch;

        gCraftYaw = moveToward(wrapAngleDeg(gCraftYaw), 0.0f, 20.0f * dt);
        gCraftPitch = moveToward(gCraftPitch, 0.0f, 15.0f * dt);
        gCraftRoll = moveToward(wrapAngleDeg(gCraftRoll), 0.0f, 18.0f * dt);

        if (gCraftYaw - prevYaw > 0.001f || errPos.x < -0.15f) gRcsRightActive = true;
        if (gCraftYaw - prevYaw < -0.001f || errPos.x > 0.15f) gRcsLeftActive = true;
        if (gCraftPitch - prevPitch > 0.001f || errPos.y > 0.15f) gRcsDownActive = true;
        if (gCraftPitch - prevPitch < -0.001f || errPos.y < -0.15f) gRcsUpActive = true;

        gCraftSpeed = gCraftVel.length();
        gEngineThrottle = 0.22f;

        gAlignment = calculateAlignment();
        if (gAlignment.isAligned && std::fabs(errPos.z) < 2.0f) {
            gDockState = STATE_FINAL_APPROACH;
        }
    }
    else if (gDockState == STATE_FINAL_APPROACH) {
        // Slow, precision-controlled closing maneuver down the -Z centerline
        float remainingZ = gCraftPos.z - (DOCK_PORT_POS.z + CRAFT_NOSE_OFFSET);
        float closingSpeed = clampFloat(remainingZ * 0.42f, 0.75f, 2.8f);

        // Tight lateral & attitude station-keeping
        Vec3 desiredVel(
            clampFloat(-gCraftPos.x * 2.2f, -0.8f, 0.8f),
            clampFloat(-gCraftPos.y * 2.2f, -0.8f, 0.8f),
            -closingSpeed
        );

        float blend = clampFloat(4.5f * dt, 0.0f, 1.0f);
        gCraftVel = gCraftVel + (desiredVel - gCraftVel) * blend;
        gCraftPos = gCraftPos + gCraftVel * dt;

        gCraftYaw = moveToward(wrapAngleDeg(gCraftYaw), 0.0f, 20.0f * dt);
        gCraftPitch = moveToward(gCraftPitch, 0.0f, 18.0f * dt);
        gCraftRoll = moveToward(wrapAngleDeg(gCraftRoll), 0.0f, 18.0f * dt);

        if (std::fabs(gCraftPos.x) > 0.06f) {
            if (gCraftPos.x > 0.0f) gRcsRightActive = true; else gRcsLeftActive = true;
        }
        if (std::fabs(gCraftPos.y) > 0.06f) {
            if (gCraftPos.y > 0.0f) gRcsUpActive = true; else gRcsDownActive = true;
        }
        gRcsRetroActive = (remainingZ < 4.0f);

        gCraftSpeed = gCraftVel.length();
        gEngineThrottle = (remainingZ > 2.5f) ? 0.14f : 0.06f;
    }

    detectDocking();
}

// ============================================================================
// Reset & Initialization
// ============================================================================

void resetSimulation() {
    gDockState = STATE_INITIALIZATION;
    gIsPaused = true;
    gFaultInjected = false;
    gAbortReason = "";

    gCraftPos = Vec3(15.0f, 8.5f, 40.0f);
    gCraftVel = Vec3(0.0f, 0.0f, 0.0f);
    gCraftYaw = 32.0f;
    gCraftPitch = -14.0f;
    gCraftRoll = 22.0f;
    gCraftSpeed = 0.0f;
    gEngineThrottle = 0.0f;

    gRcsLeftActive = gRcsRightActive = gRcsUpActive = gRcsDownActive = gRcsRetroActive = false;

    gChaseCamPos = Vec3(20.0f, 12.0f, 50.0f);
    gAlignment = calculateAlignment();
}

void initStars() {
    gStars.clear();
    std::srand(42);
    const int NUM_STARS = 650;
    for (int i = 0; i < NUM_STARS; ++i) {
        float theta = ((float)std::rand() / RAND_MAX) * 2.0f * PI;
        float u = ((float)std::rand() / RAND_MAX) * 2.0f - 1.0f;
        float phi = std::acos(u);
        float radius = 160.0f + ((float)std::rand() / RAND_MAX) * 110.0f;

        Star s;
        s.x = radius * std::sin(phi) * std::cos(theta);
        s.y = radius * std::sin(phi) * std::sin(theta);
        s.z = radius * std::cos(phi);

        float brightness = 0.45f + ((float)std::rand() / RAND_MAX) * 0.55f;
        int tint = std::rand() % 10;
        if (tint < 2) {          // Cool blue star
            s.r = 0.72f * brightness;
            s.g = 0.85f * brightness;
            s.b = 1.00f * brightness;
        } else if (tint == 2) {  // Warm yellow-orange star
            s.r = 1.00f * brightness;
            s.g = 0.88f * brightness;
            s.b = 0.68f * brightness;
        } else {                 // Crisp white star
            s.r = brightness;
            s.g = brightness;
            s.b = brightness;
        }

        s.size = (i % 14 == 0) ? 2.6f : ((i % 4 == 0) ? 1.8f : 1.1f);
        gStars.push_back(s);
    }
}

void initOpenGL() {
    glClearColor(0.01f, 0.015f, 0.035f, 1.0f);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    glShadeModel(GL_SMOOTH);
    glEnable(GL_NORMALIZE);

    // Enable lighting with two light sources (sunlight + subtle planetary bounce fill)
    glEnable(GL_LIGHTING);
    glEnable(GL_LIGHT0);
    glEnable(GL_LIGHT1);

    glEnable(GL_COLOR_MATERIAL);
    glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);

    GLfloat globalAmbient[] = { 0.08f, 0.09f, 0.12f, 1.0f };
    glLightModelfv(GL_LIGHT_MODEL_AMBIENT, globalAmbient);

    // Light 0: Warm directional sunlight
    GLfloat light0Pos[] = { 85.0f, 55.0f, 70.0f, 0.0f };
    GLfloat light0Amb[] = { 0.14f, 0.15f, 0.19f, 1.0f };
    GLfloat light0Diff[] = { 1.00f, 0.97f, 0.92f, 1.0f };
    GLfloat light0Spec[] = { 0.90f, 0.90f, 0.88f, 1.0f };
    glLightfv(GL_LIGHT0, GL_POSITION, light0Pos);
    glLightfv(GL_LIGHT0, GL_AMBIENT, light0Amb);
    glLightfv(GL_LIGHT0, GL_DIFFUSE, light0Diff);
    glLightfv(GL_LIGHT0, GL_SPECULAR, light0Spec);

    // Light 1: Cool blue-teal planetary bounce fill light
    GLfloat light1Pos[] = { -70.0f, -35.0f, -60.0f, 0.0f };
    GLfloat light1Amb[] = { 0.02f, 0.03f, 0.05f, 1.0f };
    GLfloat light1Diff[] = { 0.18f, 0.27f, 0.42f, 1.0f };
    GLfloat light1Spec[] = { 0.10f, 0.15f, 0.25f, 1.0f };
    glLightfv(GL_LIGHT1, GL_POSITION, light1Pos);
    glLightfv(GL_LIGHT1, GL_AMBIENT, light1Amb);
    glLightfv(GL_LIGHT1, GL_DIFFUSE, light1Diff);
    glLightfv(GL_LIGHT1, GL_SPECULAR, light1Spec);

    GLfloat defaultSpec[] = { 0.55f, 0.55f, 0.60f, 1.0f };
    glMaterialfv(GL_FRONT_AND_BACK, GL_SPECULAR, defaultSpec);
    glMaterialf(GL_FRONT_AND_BACK, GL_SHININESS, 42.0f);

    gQuadric = gluNewQuadric();
    gluQuadricNormals(gQuadric, GLU_SMOOTH);

    initStars();
    resetSimulation();
}

// ============================================================================
// Space Environment Rendering
// ============================================================================

void drawStars() {
    glDisable(GL_LIGHTING);
    for (size_t i = 0; i < gStars.size(); ++i) {
        const Star& s = gStars[i];
        glPointSize(s.size);
        glBegin(GL_POINTS);
        glColor3f(s.r, s.g, s.b);
        glVertex3f(s.x, s.y, s.z);
        glEnd();
    }
    glPointSize(1.0f);
    glEnable(GL_LIGHTING);
}

void drawSpaceEnvironment() {
    drawStars();

    // Distant ringed planet for depth and scale
    glPushMatrix();
    glTranslatef(-88.0f, 26.0f, -125.0f);
    glRotatef(22.0f, 0.0f, 0.0f, 1.0f);
    glRotatef(18.0f, 1.0f, 0.0f, 0.0f);

    // Planet body (soft blue-teal gas/ocean world)
    GLfloat planetSpec[] = { 0.15f, 0.20f, 0.25f, 1.0f };
    glMaterialfv(GL_FRONT_AND_BACK, GL_SPECULAR, planetSpec);
    glMaterialf(GL_FRONT_AND_BACK, GL_SHININESS, 12.0f);
    glColor3f(0.18f, 0.42f, 0.68f);
    glutSolidSphere(24.0, 40, 32);

    // Subtle atmospheric rim halo
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    GLfloat atmEmissive[] = { 0.08f, 0.22f, 0.42f, 1.0f };
    glMaterialfv(GL_FRONT_AND_BACK, GL_EMISSION, atmEmissive);
    glColor4f(0.30f, 0.62f, 0.95f, 0.16f);
    glutSolidSphere(25.2, 32, 24);
    GLfloat zeroEmit[] = { 0.0f, 0.0f, 0.0f, 1.0f };
    glMaterialfv(GL_FRONT_AND_BACK, GL_EMISSION, zeroEmit);

    // Planetary ring
    glRotatef(76.0f, 1.0f, 0.0f, 0.0f);
    glColor4f(0.68f, 0.65f, 0.58f, 0.38f);
    gluDisk(gQuadric, 31.0, 44.0, 64, 1);
    glDisable(GL_BLEND);
    glPopMatrix();

    // Small orbiting moon near the planet
    glPushMatrix();
    glTranslatef(-52.0f, 38.0f, -95.0f);
    glColor3f(0.62f, 0.60f, 0.57f);
    glutSolidSphere(4.2, 24, 18);
    glPopMatrix();

    // Distant sun disk matching GL_LIGHT0 direction
    glPushMatrix();
    glDisable(GL_LIGHTING);
    glTranslatef(140.0f, 90.0f, 115.0f);
    glColor3f(1.0f, 0.96f, 0.82f);
    glutSolidSphere(5.0, 20, 16);
    glEnable(GL_LIGHTING);
    glPopMatrix();

    // Restore default material specular
    GLfloat defaultSpec[] = { 0.55f, 0.55f, 0.60f, 1.0f };
    glMaterialfv(GL_FRONT_AND_BACK, GL_SPECULAR, defaultSpec);
    glMaterialf(GL_FRONT_AND_BACK, GL_SHININESS, 42.0f);
}

// ============================================================================
// 3D Geometry Helpers & Space Station Modeling
// ============================================================================

void drawSolidCylinderCapped(float baseRadius, float topRadius, float height, int slices) {
    gluCylinder(gQuadric, baseRadius, topRadius, height, slices, 1);

    // Bottom cap at z = 0 facing -Z
    glPushMatrix();
    glRotatef(180.0f, 1.0f, 0.0f, 0.0f);
    gluDisk(gQuadric, 0.0, baseRadius, slices, 1);
    glPopMatrix();

    // Top cap at z = height facing +Z
    glPushMatrix();
    glTranslatef(0.0f, 0.0f, height);
    gluDisk(gQuadric, 0.0, topRadius, slices, 1);
    glPopMatrix();
}

void drawSolarPanelWing(float sideSign) {
    // sideSign: -1.0f for port (-X), +1.0f for starboard (+X)
    glPushMatrix();

    // Structural truss boom from central hub outward
    glColor3f(0.65f, 0.68f, 0.72f);
    glPushMatrix();
    glTranslatef(sideSign * 10.5f, 0.0f, 0.0f);
    glScalef(16.0f, 0.42f, 0.42f);
    glutSolidCube(1.0);
    glPopMatrix();

    // Cross-bracing struts along the truss
    glColor3f(0.42f, 0.45f, 0.50f);
    for (int i = 0; i < 6; ++i) {
        float xOff = sideSign * (3.5f + i * 2.6f);
        glPushMatrix();
        glTranslatef(xOff, 0.0f, 0.0f);
        glScalef(0.18f, 0.75f, 0.75f);
        glutSolidCube(1.0);
        glPopMatrix();
    }

    // Two paired solar array blankets per wing (upper +Y and lower -Y)
    float panelPositionsX[2] = { sideSign * 9.5f, sideSign * 15.8f };
    for (int p = 0; p < 2; ++p) {
        for (int dir = -1; dir <= 1; dir += 2) {
            glPushMatrix();
            glTranslatef(panelPositionsX[p], dir * 4.4f, 0.0f);
            glRotatef(18.0f, 1.0f, 0.0f, 0.0f); // Angled toward sunlight

            // Metallic outer frame / backing
            glColor3f(0.55f, 0.58f, 0.62f);
            glPushMatrix();
            glScalef(4.8f, 7.2f, 0.08f);
            glutSolidCube(1.0);
            glPopMatrix();

            // Photovoltaic blue cells (front & back faces)
            GLfloat solarSpec[] = { 0.35f, 0.55f, 0.90f, 1.0f };
            glMaterialfv(GL_FRONT_AND_BACK, GL_SPECULAR, solarSpec);
            glMaterialf(GL_FRONT_AND_BACK, GL_SHININESS, 64.0f);

            glColor3f(0.08f, 0.22f, 0.52f);
            glPushMatrix();
            glScalef(4.45f, 6.85f, 0.11f);
            glutSolidCube(1.0);
            glPopMatrix();

            // Gold busbar divider lines across solar cells
            glColor3f(0.85f, 0.68f, 0.20f);
            for (int r = -1; r <= 1; ++r) {
                glPushMatrix();
                glTranslatef(0.0f, r * 2.0f, 0.0f);
                glScalef(4.5f, 0.08f, 0.13f);
                glutSolidCube(1.0);
                glPopMatrix();
            }

            GLfloat defaultSpec[] = { 0.55f, 0.55f, 0.60f, 1.0f };
            glMaterialfv(GL_FRONT_AND_BACK, GL_SPECULAR, defaultSpec);
            glMaterialf(GL_FRONT_AND_BACK, GL_SHININESS, 42.0f);
            glPopMatrix();
        }
    }

    glPopMatrix();
}

void drawDockingPort() {
    // Extends from z = +4.0 to z = +6.5 along +Z
    glPushMatrix();
    glTranslatef(0.0f, 0.0f, 4.0f);

    // Conical adapter neck
    glColor3f(0.76f, 0.78f, 0.82f);
    drawSolidCylinderCapped(1.55f, 1.15f, 1.4f, 32);

    // Pressurized docking tunnel collar
    glTranslatef(0.0f, 0.0f, 1.4f);
    glColor3f(0.45f, 0.48f, 0.54f);
    drawSolidCylinderCapped(1.15f, 1.05f, 0.95f, 32);

    // Inner dark hatch recess at z = 2.35 (world z = 6.35)
    glPushMatrix();
    glTranslatef(0.0f, 0.0f, 0.96f);
    glColor3f(0.14f, 0.16f, 0.20f);
    gluDisk(gQuadric, 0.0, 0.85, 28, 1);
    glPopMatrix();

    // Outer capture docking ring at world z = 6.5
    glTranslatef(0.0f, 0.0f, 1.10f);
    glColor3f(0.85f, 0.87f, 0.90f);
    glutSolidTorus(0.11, 0.98, 16, 36);

    // Four angled docking alignment petals around the capture ring
    glColor3f(0.82f, 0.54f, 0.18f);
    for (int i = 0; i < 4; ++i) {
        glPushMatrix();
        glRotatef(45.0f + i * 90.0f, 0.0f, 0.0f, 1.0f);
        glTranslatef(0.98f, 0.0f, 0.12f);
        glRotatef(-25.0f, 0.0f, 1.0f, 0.0f);
        glScalef(0.14f, 0.36f, 0.42f);
        glutSolidCube(1.0);
        glPopMatrix();
    }

    // Status beacon LEDs around the docking ring (color reflects simulation state)
    float ledR = 0.15f, ledG = 0.80f, ledB = 1.0f;
    if (gDockState == STATE_DOCKED) {
        ledR = 0.10f; ledG = 1.00f; ledB = 0.25f;
    } else if (gDockState == STATE_ABORTED) {
        float flash = (std::sin(gSimTime * 12.0f) > 0.0f) ? 1.0f : 0.2f;
        ledR = flash; ledG = 0.08f; ledB = 0.08f;
    } else if (gDockState == STATE_ALIGNMENT || gDockState == STATE_FINAL_APPROACH) {
        ledR = 1.00f; ledG = 0.78f; ledB = 0.12f;
    }

    GLfloat ledEmit[] = { ledR * 0.9f, ledG * 0.9f, ledB * 0.9f, 1.0f };
    glMaterialfv(GL_FRONT_AND_BACK, GL_EMISSION, ledEmit);
    glColor3f(ledR, ledG, ledB);
    for (int i = 0; i < 8; ++i) {
        float a = i * (360.0f / 8.0f) * DEG2RAD;
        glPushMatrix();
        glTranslatef(std::cos(a) * 1.12f, std::sin(a) * 1.12f, 0.02f);
        glutSolidSphere(0.065, 10, 8);
        glPopMatrix();
    }
    GLfloat zeroEmit[] = { 0.0f, 0.0f, 0.0f, 1.0f };
    glMaterialfv(GL_FRONT_AND_BACK, GL_EMISSION, zeroEmit);

    // Subtle visual approach corridor guides extending toward +Z
    if (gShowGuides && gDockState != STATE_DOCKED) {
        glDisable(GL_LIGHTING);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

        if (gDockState == STATE_ABORTED) {
            glColor4f(1.0f, 0.25f, 0.25f, 0.45f);
        } else {
            glColor4f(0.25f, 0.85f, 1.0f, 0.30f);
        }

        // Centerline laser axis
        glBegin(GL_LINES);
        glVertex3f(0.0f, 0.0f, 0.0f);
        glVertex3f(0.0f, 0.0f, 18.0f);
        glEnd();

        // Guiding target brackets along approach path
        for (int ring = 1; ring <= 3; ++ring) {
            float zOff = ring * 5.0f;
            float rad = 1.0f + ring * 0.25f;
            glBegin(GL_LINE_LOOP);
            for (int k = 0; k < 24; ++k) {
                float a = k * (2.0f * PI / 24.0f);
                glVertex3f(std::cos(a) * rad, std::sin(a) * rad, zOff);
            }
            glEnd();
        }

        glDisable(GL_BLEND);
        glEnable(GL_LIGHTING);
    }

    glPopMatrix();
}

void drawSpaceStation() {
    glPushMatrix();

    // 1. Main Cylindrical Habitat Module along Z (-6.0 to +4.0)
    glPushMatrix();
    glTranslatef(0.0f, 0.0f, -6.0f);
    glColor3f(0.88f, 0.90f, 0.93f);
    drawSolidCylinderCapped(1.80f, 1.80f, 10.0f, 36);

    // Structural reinforcement rings along habitat hull
    glColor3f(0.40f, 0.43f, 0.48f);
    for (float zRing = 1.0f; zRing <= 9.0f; zRing += 2.0f) {
        glPushMatrix();
        glTranslatef(0.0f, 0.0f, zRing);
        glutSolidTorus(0.09, 1.83, 12, 32);
        glPopMatrix();
    }

    // Aft Service / Thruster Module (-6.0 to -8.5)
    glTranslatef(0.0f, 0.0f, -2.5f);
    glColor3f(0.32f, 0.35f, 0.40f);
    drawSolidCylinderCapped(1.35f, 1.65f, 2.5f, 28);
    glPopMatrix();

    // 2. Central Connecting Hub Sphere & Transverse Node
    glColor3f(0.75f, 0.78f, 0.82f);
    glutSolidSphere(2.25, 32, 24);

    // Transverse port/starboard connecting modules along X (-3.6 to +3.6)
    glPushMatrix();
    glRotatef(90.0f, 0.0f, 1.0f, 0.0f);
    glTranslatef(0.0f, 0.0f, -3.6f);
    glColor3f(0.84f, 0.86f, 0.90f);
    drawSolidCylinderCapped(1.25f, 1.25f, 7.2f, 28);
    glPopMatrix();

    // 3. Dorsal (+Y) Observation Cupola & Communications Antenna
    glPushMatrix();
    glRotatef(-90.0f, 1.0f, 0.0f, 0.0f);
    glTranslatef(0.0f, 0.0f, 1.6f);
    glColor3f(0.82f, 0.84f, 0.88f);
    drawSolidCylinderCapped(1.10f, 0.85f, 2.0f, 24);

    // Cupola windows (tinted cyan glass)
    glTranslatef(0.0f, 0.0f, 2.0f);
    GLfloat glassEmit[] = { 0.05f, 0.20f, 0.32f, 1.0f };
    glMaterialfv(GL_FRONT_AND_BACK, GL_EMISSION, glassEmit);
    glColor3f(0.15f, 0.48f, 0.68f);
    glutSolidSphere(0.82, 20, 16);
    GLfloat zeroEmit[] = { 0.0f, 0.0f, 0.0f, 1.0f };
    glMaterialfv(GL_FRONT_AND_BACK, GL_EMISSION, zeroEmit);

    // Communications mast + parabolic dish
    glTranslatef(0.0f, 0.0f, 0.7f);
    glColor3f(0.60f, 0.63f, 0.68f);
    drawSolidCylinderCapped(0.09f, 0.06f, 2.2f, 12);

    glTranslatef(0.0f, 0.0f, 1.8f);
    glRotatef(35.0f, 1.0f, 0.0f, 0.0f);
    glColor3f(0.92f, 0.92f, 0.95f);
    glutSolidCone(1.15, 0.45, 24, 8);

    // Blinking navigation strobe at mast tip
    float blink = (std::sin(gSimTime * 3.5f) > 0.65f) ? 1.0f : 0.15f;
    GLfloat strobeEmit[] = { blink, 0.1f, 0.1f, 1.0f };
    glMaterialfv(GL_FRONT_AND_BACK, GL_EMISSION, strobeEmit);
    glColor3f(blink, 0.15f, 0.15f);
    glTranslatef(0.0f, 0.0f, 0.55f);
    glutSolidSphere(0.12, 10, 8);
    glMaterialfv(GL_FRONT_AND_BACK, GL_EMISSION, zeroEmit);
    glPopMatrix();

    // 4. Ventral (-Y) Gold-Foil Power & Thermal Module
    glPushMatrix();
    glRotatef(90.0f, 1.0f, 0.0f, 0.0f);
    glTranslatef(0.0f, 0.0f, 1.6f);
    glColor3f(0.85f, 0.64f, 0.16f); // Gold MLI thermal foil
    drawSolidCylinderCapped(1.15f, 0.95f, 2.2f, 24);
    glPopMatrix();

    // Thermal radiator fins extending behind central module
    glColor3f(0.93f, 0.95f, 0.97f);
    for (int side = -1; side <= 1; side += 2) {
        glPushMatrix();
        glTranslatef(side * 2.8f, 2.2f, -3.8f);
        glScalef(0.08f, 3.2f, 2.8f);
        glutSolidCube(1.0);
        glPopMatrix();
    }

    // 5. Port (-X) and Starboard (+X) Solar Array Wings
    drawSolarPanelWing(-1.0f);
    drawSolarPanelWing(+1.0f);

    // 6. Forward Docking Port Assembly
    drawDockingPort();

    glPopMatrix();
}

// ============================================================================
// Spacecraft 3D Modeling
// ============================================================================

static void drawRcsPlume(float x, float y, float z, float dx, float dy, float dz) {
    glPushMatrix();
    glTranslatef(x, y, z);

    // Orient local +Z along (dx, dy, dz)
    Vec3 dir = Vec3(dx, dy, dz).normalized();
    Vec3 up(0.0f, 0.0f, 1.0f);
    Vec3 axis = Vec3::cross(up, dir);
    float angle = std::acos(clampFloat(Vec3::dot(up, dir), -1.0f, 1.0f)) * RAD2DEG;
    if (axis.lengthSq() > 1e-6f) {
        glRotatef(angle, axis.x, axis.y, axis.z);
    } else if (dir.z < 0.0f) {
        glRotatef(180.0f, 1.0f, 0.0f, 0.0f);
    }

    glDisable(GL_LIGHTING);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE);
    glDepthMask(GL_FALSE);

    float flicker = 0.85f + 0.15f * std::sin(gSimTime * 42.0f);
    glColor4f(0.55f, 0.88f, 1.0f, 0.65f);
    glutSolidCone(0.11, 0.65 * flicker, 10, 4);

    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
    glEnable(GL_LIGHTING);
    glPopMatrix();
}

void drawSpacecraft() {
    glPushMatrix();

    // World position and aerospace orientation (forward is -Z local)
    glTranslatef(gCraftPos.x, gCraftPos.y, gCraftPos.z);
    glRotatef(gCraftYaw,   0.0f, 1.0f, 0.0f);
    glRotatef(gCraftPitch, 1.0f, 0.0f, 0.0f);
    glRotatef(gCraftRoll,  0.0f, 0.0f, 1.0f);

    // 1. Main Cylindrical Fuselage (z = -1.6 to +1.7)
    glPushMatrix();
    glTranslatef(0.0f, 0.0f, -1.6f);
    glColor3f(0.92f, 0.93f, 0.95f);
    drawSolidCylinderCapped(0.92f, 0.92f, 3.3f, 28);

    // Dark dorsal accent stripe & heat-shield belly band
    glColor3f(0.22f, 0.25f, 0.30f);
    glPushMatrix();
    glTranslatef(0.0f, -0.52f, 1.65f);
    glScalef(1.35f, 0.72f, 3.1f);
    glutSolidCube(1.0);
    glPopMatrix();

    // Structural collar ring near nose
    glColor3f(0.35f, 0.38f, 0.44f);
    glutSolidTorus(0.07, 0.93, 12, 28);
    glPopMatrix();

    // 2. Pointed Nose / Crew Capsule Cone (z = -1.6 toward -3.05)
    glPushMatrix();
    glTranslatef(0.0f, 0.0f, -1.6f);
    glRotatef(180.0f, 1.0f, 0.0f, 0.0f); // Point cone toward -Z
    glColor3f(0.86f, 0.88f, 0.92f);
    glutSolidCone(0.92, 1.48, 28, 12);
    glPopMatrix();

    // Forward Cockpit Canopy Window (dark glossy cyan-tinted visor)
    glPushMatrix();
    glTranslatef(0.0f, 0.45f, -1.95f);
    glRotatef(-28.0f, 1.0f, 0.0f, 0.0f);
    glScalef(0.62f, 0.26f, 0.68f);
    GLfloat visorEmit[] = { 0.04f, 0.16f, 0.28f, 1.0f };
    glMaterialfv(GL_FRONT_AND_BACK, GL_EMISSION, visorEmit);
    glColor3f(0.10f, 0.32f, 0.52f);
    glutSolidSphere(1.0, 18, 14);
    GLfloat zeroEmit[] = { 0.0f, 0.0f, 0.0f, 1.0f };
    glMaterialfv(GL_FRONT_AND_BACK, GL_EMISSION, zeroEmit);
    glPopMatrix();

    // Forward Docking Collar Ring at nose tip (z = -3.15)
    glPushMatrix();
    glTranslatef(0.0f, 0.0f, -3.15f);
    glColor3f(0.75f, 0.78f, 0.82f);
    glutSolidTorus(0.07, 0.36, 12, 24);
    glColor3f(0.20f, 0.22f, 0.26f);
    gluDisk(gQuadric, 0.0, 0.32, 20, 1);
    glPopMatrix();

    // 3. Swept Delta Wings / Stabilizing Fins (Port -X and Starboard +X)
    for (int side = -1; side <= 1; side += 2) {
        glPushMatrix();
        glColor3f(0.78f, 0.80f, 0.84f);

        float xRoot = side * 0.82f;
        float xTip  = side * 2.75f;
        float zFrontRoot = -0.7f;
        float zBackRoot  =  1.45f;
        float zFrontTip  =  0.75f;
        float zBackTip   =  1.65f;
        float yTop = 0.07f;
        float yBot = -0.07f;

        // Top face
        glBegin(GL_QUADS);
        glNormal3f(0.0f, 1.0f, 0.0f);
        if (side > 0) {
            glVertex3f(xRoot, yTop, zFrontRoot);
            glVertex3f(xTip,  yTop, zFrontTip);
            glVertex3f(xTip,  yTop, zBackTip);
            glVertex3f(xRoot, yTop, zBackRoot);
        } else {
            glVertex3f(xRoot, yTop, zFrontRoot);
            glVertex3f(xRoot, yTop, zBackRoot);
            glVertex3f(xTip,  yTop, zBackTip);
            glVertex3f(xTip,  yTop, zFrontTip);
        }
        // Bottom face
        glNormal3f(0.0f, -1.0f, 0.0f);
        if (side > 0) {
            glVertex3f(xRoot, yBot, zFrontRoot);
            glVertex3f(xRoot, yBot, zBackRoot);
            glVertex3f(xTip,  yBot, zBackTip);
            glVertex3f(xTip,  yBot, zFrontTip);
        } else {
            glVertex3f(xRoot, yBot, zFrontRoot);
            glVertex3f(xTip,  yBot, zFrontTip);
            glVertex3f(xTip,  yBot, zBackTip);
            glVertex3f(xRoot, yBot, zBackRoot);
        }
        glEnd();

        // Leading edge bevel
        glColor3f(0.24f, 0.26f, 0.30f);
        glBegin(GL_QUADS);
        glNormal3f(side * 0.4f, 0.0f, -0.9f);
        glVertex3f(xRoot, yTop, zFrontRoot);
        glVertex3f(xRoot, yBot, zFrontRoot);
        glVertex3f(xTip,  yBot, zFrontTip);
        glVertex3f(xTip,  yTop, zFrontTip);
        glEnd();

        // Trailing edge
        glBegin(GL_QUADS);
        glNormal3f(0.0f, 0.0f, 1.0f);
        glVertex3f(xRoot, yTop, zBackRoot);
        glVertex3f(xTip,  yTop, zBackTip);
        glVertex3f(xTip,  yBot, zBackTip);
        glVertex3f(xRoot, yBot, zBackRoot);
        glEnd();

        // Wingtip pod & navigation strobe (red on port -X, green on starboard +X)
        glTranslatef(xTip, 0.0f, 1.15f);
        glColor3f(0.32f, 0.35f, 0.40f);
        glPushMatrix();
        glScalef(0.16f, 0.22f, 0.95f);
        glutSolidCube(1.0);
        glPopMatrix();

        GLfloat navEmit[] = { (side < 0) ? 0.9f : 0.1f, (side > 0) ? 0.9f : 0.1f, 0.1f, 1.0f };
        glMaterialfv(GL_FRONT_AND_BACK, GL_EMISSION, navEmit);
        glColor3f(navEmit[0], navEmit[1], navEmit[2]);
        glTranslatef(0.0f, 0.0f, -0.52f);
        glutSolidSphere(0.075, 10, 8);
        glMaterialfv(GL_FRONT_AND_BACK, GL_EMISSION, zeroEmit);

        glPopMatrix();
    }

    // Dorsal Vertical Stabilizer Fin (+Y)
    glPushMatrix();
    glColor3f(0.84f, 0.34f, 0.14f); // Aerospace orange-red accent fin
    glTranslatef(0.0f, 1.25f, 1.05f);
    glRotatef(-25.0f, 1.0f, 0.0f, 0.0f);
    glScalef(0.10f, 1.15f, 0.95f);
    glutSolidCube(1.0);
    glPopMatrix();

    // 4. Side RCS Thruster Pods (4 quadrants near nose & aft)
    glColor3f(0.36f, 0.39f, 0.44f);
    float rcsCoords[4][2] = { {-0.96f, 0.0f}, {0.96f, 0.0f}, {0.0f, 0.96f}, {0.0f, -0.96f} };
    for (int i = 0; i < 4; ++i) {
        glPushMatrix();
        glTranslatef(rcsCoords[i][0], rcsCoords[i][1], -1.15f);
        glScalef(0.24f, 0.24f, 0.45f);
        glutSolidCube(1.0);
        glPopMatrix();
    }

    // Visual RCS thruster puffs during alignment & maneuvers
    if (gRcsLeftActive)  drawRcsPlume(-1.08f, 0.0f, -1.15f, -1.0f, 0.0f, 0.0f);
    if (gRcsRightActive) drawRcsPlume( 1.08f, 0.0f, -1.15f,  1.0f, 0.0f, 0.0f);
    if (gRcsUpActive)    drawRcsPlume( 0.0f,  1.08f, -1.15f, 0.0f, 1.0f, 0.0f);
    if (gRcsDownActive)  drawRcsPlume( 0.0f, -1.08f, -1.15f, 0.0f,-1.0f, 0.0f);
    if (gRcsRetroActive) {
        drawRcsPlume(-0.96f, 0.0f, -1.42f, 0.0f, 0.0f, -1.0f);
        drawRcsPlume( 0.96f, 0.0f, -1.42f, 0.0f, 0.0f, -1.0f);
    }

    // 5. Rear Engine Section & Glowing Exhaust Plume (+Z end)
    glPushMatrix();
    glTranslatef(0.0f, 0.0f, 1.7f);
    glColor3f(0.30f, 0.32f, 0.36f);
    drawSolidCylinderCapped(0.88f, 0.62f, 0.48f, 24);

    // Main Engine Bell Nozzle
    glTranslatef(0.0f, 0.0f, 0.48f);
    glColor3f(0.18f, 0.20f, 0.24f);
    gluCylinder(gQuadric, 0.36f, 0.56f, 0.62f, 24, 1);

    // Engine Exhaust Glow (scales with throttle)
    if (gEngineThrottle > 0.02f) {
        float pulse = 0.90f + 0.10f * std::sin(gSimTime * 30.0f);
        float plumeLen = (0.8f + 2.4f * gEngineThrottle) * pulse;

        glDisable(GL_LIGHTING);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE);
        glDepthMask(GL_FALSE);

        // Inner bright white-cyan core
        glPushMatrix();
        glTranslatef(0.0f, 0.0f, 0.55f);
        glColor4f(0.70f, 0.95f, 1.0f, 0.88f);
        glutSolidCone(0.28, plumeLen * 0.65, 16, 4);

        // Outer soft ion-blue plasma halo
        glColor4f(0.20f, 0.62f, 1.0f, 0.42f);
        glutSolidCone(0.48, plumeLen, 16, 4);
        glPopMatrix();

        glDepthMask(GL_TRUE);
        glDisable(GL_BLEND);
        glEnable(GL_LIGHTING);
    }
    glPopMatrix();

    glPopMatrix();
}

// ============================================================================
// Camera System
// ============================================================================

void updateCamera(float dt) {
    Vec3 eye, center, up(0.0f, 1.0f, 0.0f);

    if (gCameraMode == CAM_DEFAULT) {
        // Overview showing both space station and approaching spacecraft
        eye = Vec3(34.0f, 18.0f, 56.0f);
        center = Vec3(3.0f, 3.0f, 16.0f);
    }
    else if (gCameraMode == CAM_SPACECRAFT) {
        // Chase camera smoothly following behind and slightly above spacecraft
        Vec3 forward = getSpacecraftForward();
        Vec3 desiredEye = gCraftPos - forward * 11.5f + Vec3(0.0f, 3.8f, 0.0f);
        float smooth = clampFloat(5.0f * dt, 0.0f, 1.0f);
        if (dt <= 0.0f) smooth = 1.0f;
        gChaseCamPos = gChaseCamPos + (desiredEye - gChaseCamPos) * smooth;

        eye = gChaseCamPos;
        center = gCraftPos + forward * 5.0f;
    }
    else if (gCameraMode == CAM_DOCKING) {
        // Close-up camera overlooking the station docking collar and incoming craft
        eye = Vec3(7.5f, 3.5f, 17.5f);
        center = Vec3(0.0f, 0.2f, 8.2f);
    }
    else { // CAM_FREE
        float yawRad = gFreeCamYaw * DEG2RAD;
        float pitchRad = gFreeCamPitch * DEG2RAD;
        Vec3 lookDir(
            std::sin(yawRad) * std::cos(pitchRad),
            std::sin(pitchRad),
            -std::cos(yawRad) * std::cos(pitchRad)
        );
        eye = gFreeCamPos;
        center = gFreeCamPos + lookDir * 10.0f;
    }

    gluLookAt(eye.x, eye.y, eye.z,
              center.x, center.y, center.z,
              up.x, up.y, up.z);
}

// ============================================================================
// 2D HUD & Bitmap Text Rendering
// ============================================================================

static void drawBitmapText(float x, float y, void* font, const std::string& text) {
    glRasterPos2f(x, y);
    for (size_t i = 0; i < text.size(); ++i) {
        glutBitmapCharacter(font, text[i]);
    }
}

static void drawHudRect(float x, float y, float w, float h, float r, float g, float b, float a) {
    glColor4f(r, g, b, a);
    glBegin(GL_QUADS);
    glVertex2f(x, y);
    glVertex2f(x + w, y);
    glVertex2f(x + w, y + h);
    glVertex2f(x, y + h);
    glEnd();
}

static const char* getStateName(DockingState s) {
    switch (s) {
        case STATE_INITIALIZATION: return "INITIALIZATION";
        case STATE_APPROACH:       return "APPROACHING";
        case STATE_ALIGNMENT:      return "ALIGNING";
        case STATE_FINAL_APPROACH: return "FINAL APPROACH";
        case STATE_DOCKED:         return "DOCKED";
        case STATE_ABORTED:        return "ABORTED";
        default:                   return "UNKNOWN";
    }
}

static const char* getCameraName(CameraMode c) {
    switch (c) {
        case CAM_DEFAULT:    return "1: DEFAULT OVERVIEW";
        case CAM_SPACECRAFT: return "2: SPACECRAFT FOLLOW";
        case CAM_DOCKING:    return "3: DOCKING CLOSE-UP";
        case CAM_FREE:       return "4: FREE CAMERA";
        default:             return "UNKNOWN";
    }
}

void drawHUD() {
    glDisable(GL_LIGHTING);
    glDisable(GL_DEPTH_TEST);

    glMatrixMode(GL_PROJECTION);
    glPushMatrix();
    glLoadIdentity();
    gluOrtho2D(0.0, (double)gWinWidth, 0.0, (double)gWinHeight);

    glMatrixMode(GL_MODELVIEW);
    glPushMatrix();
    glLoadIdentity();

    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

    // 1. Top-Left Telemetry Panel
    float panelW = 365.0f;
    float panelH = 190.0f;
    float panelX = 14.0f;
    float panelY = (float)gWinHeight - panelH - 14.0f;

    drawHudRect(panelX, panelY, panelW, panelH, 0.03f, 0.06f, 0.12f, 0.78f);

    // Panel border
    glColor4f(0.25f, 0.65f, 0.95f, 0.65f);
    glBegin(GL_LINE_LOOP);
    glVertex2f(panelX, panelY);
    glVertex2f(panelX + panelW, panelY);
    glVertex2f(panelX + panelW, panelY + panelH);
    glVertex2f(panelX, panelY + panelH);
    glEnd();

    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2);

    float tx = panelX + 12.0f;
    float ty = panelY + panelH - 22.0f;
    float lineStep = 19.0f;

    glColor3f(0.45f, 0.85f, 1.0f);
    drawBitmapText(tx, ty, GLUT_BITMAP_9_BY_15, "PROJECT: AUTONOMOUS SPACECRAFT DOCKING");
    ty -= lineStep + 4.0f;

    // Status line with semantic color
    if (gDockState == STATE_DOCKED) {
        glColor3f(0.25f, 1.0f, 0.45f);
    } else if (gDockState == STATE_ABORTED) {
        glColor3f(1.0f, 0.30f, 0.30f);
    } else if (gIsPaused) {
        glColor3f(1.0f, 0.85f, 0.35f);
    } else {
        glColor3f(0.95f, 0.97f, 1.0f);
    }
    oss.str("");
    oss << "STATUS: " << getStateName(gDockState) << (gIsPaused && gDockState != STATE_DOCKED && gDockState != STATE_ABORTED ? " (PAUSED)" : "");
    drawBitmapText(tx, ty, GLUT_BITMAP_9_BY_15, oss.str());
    ty -= lineStep;

    glColor3f(0.90f, 0.94f, 0.98f);
    oss.str("");
    oss << "SPEED: " << gCraftSpeed << " UNITS/SEC  [x" << gSimSpeed << "]";
    drawBitmapText(tx, ty, GLUT_BITMAP_9_BY_15, oss.str());
    ty -= lineStep;

    oss.str("");
    oss << "DISTANCE: " << gAlignment.distanceToPort << " UNITS";
    drawBitmapText(tx, ty, GLUT_BITMAP_9_BY_15, oss.str());
    ty -= lineStep;

    // Alignment status
    std::string alignText = "PENDING";
    if (gDockState == STATE_DOCKED || gAlignment.isAligned) {
        alignText = "ALIGNED";
        glColor3f(0.30f, 1.0f, 0.45f);
    } else if (gDockState == STATE_ABORTED) {
        alignText = "MISALIGNED";
        glColor3f(1.0f, 0.35f, 0.35f);
    } else if (gDockState != STATE_INITIALIZATION) {
        alignText = "IN PROGRESS";
        glColor3f(1.0f, 0.82f, 0.30f);
    } else {
        glColor3f(0.80f, 0.84f, 0.90f);
    }
    oss.str("");
    oss << "ALIGNMENT: " << alignText << " (" << std::setprecision(1) << gAlignment.angleErrorDeg << " deg)";
    drawBitmapText(tx, ty, GLUT_BITMAP_9_BY_15, oss.str());
    ty -= lineStep;

    // Docking status
    std::string dockText = "NOT COMPLETED";
    if (gDockState == STATE_DOCKED) {
        dockText = "SUCCESSFUL DOCKING";
        glColor3f(0.25f, 1.0f, 0.45f);
    } else if (gDockState == STATE_ABORTED) {
        dockText = "ABORTED";
        glColor3f(1.0f, 0.30f, 0.30f);
    } else {
        glColor3f(0.85f, 0.88f, 0.94f);
    }
    drawBitmapText(tx, ty, GLUT_BITMAP_9_BY_15, "DOCKING: " + dockText);
    ty -= lineStep;

    glColor3f(0.62f, 0.82f, 1.0f);
    drawBitmapText(tx, ty, GLUT_BITMAP_9_BY_15, std::string("CAMERA: ") + getCameraName(gCameraMode));
    ty -= lineStep;

    oss.str("");
    oss << std::setprecision(1)
        << "OFFSET XY: " << gAlignment.lateralOffset << "u | ROLL: " << gAlignment.rollErrorDeg << " deg";
    glColor3f(0.75f, 0.80f, 0.88f);
    drawBitmapText(tx, ty, GLUT_BITMAP_8_BY_13, oss.str());

    // 2. Status Banner (positioned cleanly to the right of the telemetry panel)
    float bannerAreaLeft = panelX + panelW + 14.0f;
    float bannerAreaW = std::max(460.0f, (float)gWinWidth - bannerAreaLeft - 14.0f);

    if (gDockState == STATE_DOCKED) {
        float bw = 440.0f, bh = 54.0f;
        float bx = bannerAreaLeft + (bannerAreaW - bw) * 0.5f;
        float by = (float)gWinHeight - 68.0f;
        drawHudRect(bx, by, bw, bh, 0.04f, 0.28f, 0.12f, 0.88f);
        glColor3f(0.30f, 1.0f, 0.45f);
        glBegin(GL_LINE_LOOP);
        glVertex2f(bx, by); glVertex2f(bx + bw, by);
        glVertex2f(bx + bw, by + bh); glVertex2f(bx, by + bh);
        glEnd();
        drawBitmapText(bx + 66.0f, by + 30.0f, GLUT_BITMAP_HELVETICA_18, "SUCCESSFUL DOCKING COMPLETE");
        glColor3f(0.85f, 1.0f, 0.88f);
        drawBitmapText(bx + 82.0f, by + 10.0f, GLUT_BITMAP_8_BY_13, "Hard capture engaged - Press [R] to Reset");
    } else if (gDockState == STATE_ABORTED) {
        float bw = 468.0f, bh = 56.0f;
        float bx = bannerAreaLeft + (bannerAreaW - bw) * 0.5f;
        float by = (float)gWinHeight - 70.0f;
        drawHudRect(bx, by, bw, bh, 0.35f, 0.04f, 0.04f, 0.90f);
        glColor3f(1.0f, 0.30f, 0.30f);
        glBegin(GL_LINE_LOOP);
        glVertex2f(bx, by); glVertex2f(bx + bw, by);
        glVertex2f(bx + bw, by + bh); glVertex2f(bx, by + bh);
        glEnd();
        drawBitmapText(bx + 80.0f, by + 32.0f, GLUT_BITMAP_HELVETICA_18, "DOCKING ABORTED - SAFETY HALT");
        glColor3f(1.0f, 0.82f, 0.82f);
        drawBitmapText(bx + 26.0f, by + 11.0f, GLUT_BITMAP_8_BY_13, gAbortReason + " | Press [R] to Reset");
    } else if (gDockState == STATE_INITIALIZATION) {
        float bw = 450.0f, bh = 36.0f;
        float bx = bannerAreaLeft + (bannerAreaW - bw) * 0.5f;
        float by = (float)gWinHeight - 50.0f;
        drawHudRect(bx, by, bw, bh, 0.04f, 0.08f, 0.16f, 0.82f);
        glColor3f(0.45f, 0.88f, 1.0f);
        drawBitmapText(bx + 32.0f, by + 12.0f, GLUT_BITMAP_9_BY_15, "PRESS [SPACE] TO LAUNCH AUTONOMOUS DOCKING");
    }

    // 3. Controls Help Panel (Bottom-Left)
    if (gShowHelp) {
        float hw = 324.0f;
        float hh = 194.0f;
        float hx = 14.0f;
        float hy = 14.0f;
        drawHudRect(hx, hy, hw, hh, 0.03f, 0.06f, 0.12f, 0.76f);
        glColor4f(0.25f, 0.65f, 0.95f, 0.55f);
        glBegin(GL_LINE_LOOP);
        glVertex2f(hx, hy); glVertex2f(hx + hw, hy);
        glVertex2f(hx + hw, hy + hh); glVertex2f(hx, hy + hh);
        glEnd();

        float cx = hx + 12.0f;
        float cy = hy + hh - 18.0f;
        float step = 15.0f;
        glColor3f(0.45f, 0.85f, 1.0f);
        drawBitmapText(cx, cy, GLUT_BITMAP_9_BY_15, "CONTROLS ([H] Hide Help)");
        cy -= step + 4.0f;

        glColor3f(0.88f, 0.92f, 0.96f);
        const char* lines[] = {
            "SPACE     : Start / Pause Docking",
            "R         : Reset Simulation",
            "1 / 2 / 3 : Default / Craft / Dock Cam",
            "4         : Free Camera Mode",
            "Arrows    : Rotate Free Camera",
            "W / S     : Free Cam Forward / Back",
            "A / D     : Free Cam Left / Right",
            "+ / -     : Adjust Simulation Speed",
            "F         : Inject Fault (Test Abort)",
            "G         : Toggle Docking Guides",
            "ESC       : Exit Application"
        };
        for (int i = 0; i < 11; ++i) {
            drawBitmapText(cx, cy, GLUT_BITMAP_8_BY_13, lines[i]);
            cy -= step;
        }
    } else {
        drawHudRect(16.0f, 16.0f, 180.0f, 28.0f, 0.03f, 0.06f, 0.12f, 0.72f);
        glColor3f(0.65f, 0.88f, 1.0f);
        drawBitmapText(26.0f, 25.0f, GLUT_BITMAP_8_BY_13, "Press [H] for Controls");
    }

    glDisable(GL_BLEND);

    glPopMatrix();
    glMatrixMode(GL_PROJECTION);
    glPopMatrix();
    glMatrixMode(GL_MODELVIEW);

    glEnable(GL_DEPTH_TEST);
    glEnable(GL_LIGHTING);
}

// ============================================================================
// GLUT Callbacks
// ============================================================================

void display() {
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();

    updateCamera(0.0f);

    // Re-apply world-space light directions after setting the camera view matrix
    GLfloat light0Pos[] = { 85.0f, 55.0f, 70.0f, 0.0f };
    GLfloat light1Pos[] = { -70.0f, -35.0f, -60.0f, 0.0f };
    glLightfv(GL_LIGHT0, GL_POSITION, light0Pos);
    glLightfv(GL_LIGHT1, GL_POSITION, light1Pos);

    drawSpaceEnvironment();
    drawSpaceStation();
    drawSpacecraft();
    drawHUD();

    glutSwapBuffers();
}

void reshape(int w, int h) {
    if (h <= 0) h = 1;
    gWinWidth = w;
    gWinHeight = h;

    glViewport(0, 0, w, h);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    gluPerspective(48.0, (double)w / (double)h, 0.25, 500.0);
    glMatrixMode(GL_MODELVIEW);
}

void idle() {
    int nowMs = glutGet(GLUT_ELAPSED_TIME);
    if (gLastTimeMs == 0) {
        gLastTimeMs = nowMs;
    }

    float rawDt = (float)(nowMs - gLastTimeMs) * 0.001f;
    gLastTimeMs = nowMs;

    // Clamp delta-time to prevent large jumps on window drag or startup
    rawDt = clampFloat(rawDt, 0.0f, 0.05f);
    float simDt = rawDt * gSimSpeed;
    gSimTime += rawDt;

    updateSimulation(simDt);

    // Smooth camera tracking uses raw frame delta-time
    if (gCameraMode == CAM_SPACECRAFT) {
        Vec3 forward = getSpacecraftForward();
        Vec3 desiredEye = gCraftPos - forward * 11.5f + Vec3(0.0f, 3.8f, 0.0f);
        float smooth = clampFloat(5.0f * rawDt, 0.0f, 1.0f);
        gChaseCamPos = gChaseCamPos + (desiredEye - gChaseCamPos) * smooth;
    }

    glutPostRedisplay();
}

void keyboard(unsigned char key, int /*x*/, int /*y*/) {
    const float moveStep = 1.6f;

    // Compute free-camera horizontal & forward vectors
    float yawRad = gFreeCamYaw * DEG2RAD;
    float pitchRad = gFreeCamPitch * DEG2RAD;
    Vec3 camForward(
        std::sin(yawRad) * std::cos(pitchRad),
        std::sin(pitchRad),
        -std::cos(yawRad) * std::cos(pitchRad)
    );
    Vec3 camRight(std::cos(yawRad), 0.0f, std::sin(yawRad));

    switch (key) {
        case 27: // ESC
            if (gQuadric) {
                gluDeleteQuadric(gQuadric);
                gQuadric = nullptr;
            }
            std::exit(0);
            break;

        case ' ': // Start / Pause autonomous docking
            if (gDockState == STATE_INITIALIZATION) {
                gDockState = STATE_APPROACH;
                gIsPaused = false;
            } else if (gDockState != STATE_DOCKED && gDockState != STATE_ABORTED) {
                gIsPaused = !gIsPaused;
            }
            break;

        case 'r':
        case 'R':
            resetSimulation();
            break;

        case '1':
            gCameraMode = CAM_DEFAULT;
            break;
        case '2':
            gCameraMode = CAM_SPACECRAFT;
            break;
        case '3':
            gCameraMode = CAM_DOCKING;
            break;
        case '4':
            gCameraMode = CAM_FREE;
            break;

        case 'w':
        case 'W':
            if (gCameraMode == CAM_FREE) gFreeCamPos = gFreeCamPos + camForward * moveStep;
            break;
        case 's':
        case 'S':
            if (gCameraMode == CAM_FREE) gFreeCamPos = gFreeCamPos - camForward * moveStep;
            break;
        case 'a':
        case 'A':
            if (gCameraMode == CAM_FREE) gFreeCamPos = gFreeCamPos - camRight * moveStep;
            break;
        case 'd':
        case 'D':
            if (gCameraMode == CAM_FREE) gFreeCamPos = gFreeCamPos + camRight * moveStep;
            break;
        case 'q':
        case 'Q':
            if (gCameraMode == CAM_FREE) gFreeCamPos.y -= moveStep;
            break;
        case 'e':
        case 'E':
            if (gCameraMode == CAM_FREE) gFreeCamPos.y += moveStep;
            break;

        case '+':
        case '=':
            gSimSpeed = clampFloat(gSimSpeed + 0.25f, 0.25f, 4.0f);
            break;
        case '-':
        case '_':
            gSimSpeed = clampFloat(gSimSpeed - 0.25f, 0.25f, 4.0f);
            break;

        case 'f':
        case 'F':
            if (gDockState == STATE_APPROACH || gDockState == STATE_ALIGNMENT || gDockState == STATE_FINAL_APPROACH) {
                gFaultInjected = true;
                gCraftYaw = wrapAngleDeg(gCraftYaw + 18.0f);
                gCraftPitch = clampFloat(gCraftPitch + 10.0f, -45.0f, 45.0f);
                gCraftPos.x += 1.2f;
            }
            break;

        case 'g':
        case 'G':
            gShowGuides = !gShowGuides;
            break;

        case 'h':
        case 'H':
            gShowHelp = !gShowHelp;
            break;

        default:
            break;
    }

    glutPostRedisplay();
}

void specialKeyboard(int key, int /*x*/, int /*y*/) {
    const float rotStep = 3.5f;

    if (gCameraMode == CAM_FREE) {
        switch (key) {
            case GLUT_KEY_LEFT:
                gFreeCamYaw = wrapAngleDeg(gFreeCamYaw - rotStep);
                break;
            case GLUT_KEY_RIGHT:
                gFreeCamYaw = wrapAngleDeg(gFreeCamYaw + rotStep);
                break;
            case GLUT_KEY_UP:
                gFreeCamPitch = clampFloat(gFreeCamPitch + rotStep, -80.0f, 80.0f);
                break;
            case GLUT_KEY_DOWN:
                gFreeCamPitch = clampFloat(gFreeCamPitch - rotStep, -80.0f, 80.0f);
                break;
            default:
                break;
        }
        glutPostRedisplay();
    }
}

// ============================================================================
// Entry Point
// ============================================================================

int main(int argc, char** argv) {
    glutInit(&argc, argv);
    glutInitDisplayMode(GLUT_DOUBLE | GLUT_RGB | GLUT_DEPTH);
    glutInitWindowSize(gWinWidth, gWinHeight);
    glutInitWindowPosition(40, 20);
    glutCreateWindow("3D Autonomous Spacecraft Docking Simulator - OpenGL / FreeGLUT");

    initOpenGL();

    glutDisplayFunc(display);
    glutReshapeFunc(reshape);
    glutIdleFunc(idle);
    glutKeyboardFunc(keyboard);
    glutSpecialFunc(specialKeyboard);

    glutMainLoop();
    return 0;
}
