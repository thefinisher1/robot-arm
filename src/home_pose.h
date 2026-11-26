/**
 * @file home_pose.h
 * @brief Persistent Home Pose management using ESP32 NVS (Preferences).
 */

#pragma once

#include <Arduino.h>
#include "config.h"

/**
 * @brief Initialize home pose subsystem. Loads custom home pose from NVS if available,
 *        otherwise initializes to JOINT_CONFIGS defaults.
 */
void homePoseInit();

/**
 * @brief Get all current home pose angles in degrees.
 * 
 * @param outAngles Destination array of size NUM_JOINTS.
 */
void homePoseGet(float outAngles[NUM_JOINTS]);

/**
 * @brief Get the home angle in degrees for a specific joint.
 * 
 * @param jointIndex Index of the joint (0 to NUM_JOINTS - 1).
 * @return float Angle in degrees.
 */
float homePoseGetAngle(size_t jointIndex);

/**
 * @brief Set and persist a new home pose into NVS flash memory.
 * 
 * @param newAngles Array of target home angles in degrees.
 * @return true if successfully saved to NVS.
 */
bool homePoseSet(const float newAngles[NUM_JOINTS]);

/**
 * @brief Reset home pose back to factory defaults (JOINT_CONFIGS) and clear NVS.
 */
void homePoseReset();

/**
 * @brief Check if the current home pose is custom or factory default.
 * 
 * @return true if a custom home pose is active in NVS.
 */
bool homePoseIsCustom();
