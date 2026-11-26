/**
 * @file home_pose.cpp
 * @brief Implementation of persistent home pose management using ESP32 Preferences.
 */

#include "home_pose.h"
#include <Preferences.h>

static float s_homeAngles[NUM_JOINTS];
static bool s_isCustom = false;
static Preferences s_prefs;

void homePoseInit() {
    // 1. Initialize in-memory values from factory defaults
    for (size_t i = 0; i < NUM_JOINTS; ++i) {
        s_homeAngles[i] = JOINT_CONFIGS[i].homeAngle;
    }
    s_isCustom = false;

    if (s_prefs.begin("robot_arm", true)) {
        s_isCustom = s_prefs.getBool("has_home", false);
        if (s_isCustom) {
            for (size_t i = 0; i < NUM_JOINTS; ++i) {
                char key[16];
                snprintf(key, sizeof(key), "h_%u", (unsigned)i);
                float val = s_prefs.getFloat(key, JOINT_CONFIGS[i].homeAngle);
                s_homeAngles[i] = constrain(val, JOINT_CONFIGS[i].minAngle, JOINT_CONFIGS[i].maxAngle);
            }
        }
        s_prefs.end();
    } else {
        Serial.println("[HOME] WARNING: Failed to open NVS namespace 'robot_arm' (using defaults)");
    }

    Serial.print("[HOME] Active Home Pose: [");
    for (size_t i = 0; i < NUM_JOINTS; ++i) {
        Serial.printf("%.1f%s", s_homeAngles[i], (i + 1 < NUM_JOINTS) ? ", " : "");
    }
    Serial.printf("] (%s)\n", s_isCustom ? "Custom NVS" : "Factory Default");
}

void homePoseGet(float outAngles[NUM_JOINTS]) {
    for (size_t i = 0; i < NUM_JOINTS; ++i) {
        outAngles[i] = s_homeAngles[i];
    }
}

float homePoseGetAngle(size_t jointIndex) {
    if (jointIndex < NUM_JOINTS) {
        return s_homeAngles[jointIndex];
    }
    return 90.0f;
}

bool homePoseSet(const float newAngles[NUM_JOINTS]) {
    for (size_t i = 0; i < NUM_JOINTS; ++i) {
        s_homeAngles[i] = constrain(newAngles[i], JOINT_CONFIGS[i].minAngle, JOINT_CONFIGS[i].maxAngle);
    }
    s_isCustom = true;

    bool success = false;
    if (s_prefs.begin("robot_arm", false)) {
        s_prefs.putBool("has_home", true);
        for (size_t i = 0; i < NUM_JOINTS; ++i) {
            char key[16];
            snprintf(key, sizeof(key), "h_%u", (unsigned)i);
            s_prefs.putFloat(key, s_homeAngles[i]);
        }
        s_prefs.end();
        success = true;
    }

    Serial.print("[HOME] Saved NEW Home Pose: [");
    for (size_t i = 0; i < NUM_JOINTS; ++i) {
        Serial.printf("%.1f%s", s_homeAngles[i], (i + 1 < NUM_JOINTS) ? ", " : "");
    }
    Serial.printf("] (NVS write %s)\n", success ? "SUCCESS" : "FAILED");
    return success;
}

void homePoseReset() {
    for (size_t i = 0; i < NUM_JOINTS; ++i) {
        s_homeAngles[i] = JOINT_CONFIGS[i].homeAngle;
    }
    s_isCustom = false;

    if (s_prefs.begin("robot_arm", false)) {
        s_prefs.remove("has_home");
        for (size_t i = 0; i < NUM_JOINTS; ++i) {
            char key[16];
            snprintf(key, sizeof(key), "h_%u", (unsigned)i);
            s_prefs.remove(key);
        }
        s_prefs.end();
    } else {
        Serial.println("[HOME] WARNING: Failed to open NVS namespace 'robot_arm' to reset");
    }

    Serial.print("[HOME] Reset Home Pose to Factory Default: [");
    for (size_t i = 0; i < NUM_JOINTS; ++i) {
        Serial.printf("%.1f%s", s_homeAngles[i], (i + 1 < NUM_JOINTS) ? ", " : "");
    }
    Serial.println("]");
}

bool homePoseIsCustom() {
    return s_isCustom;
}
