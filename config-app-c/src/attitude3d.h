/*
 *****************************************************************************
 * File: attitude3d.h
 * Author: Claude (Anthropic)
 * Date: 20-11-2026
 * Brief: Interface for the 3D drone view.
 *****************************************************************************
 */

/*
 * 3D drone model driven by pitch/roll/yaw, rendered into an offscreen texture
 * so it can sit inside any rectangle of the window.
 */
#ifndef ATTITUDE3D_H
#define ATTITUDE3D_H

#include "raylib.h"

typedef struct {
    RenderTexture2D target;
    int w, h;
    float azimuth, elevation, distance; /* orbit camera, degrees / scene units */
    float pitch, roll, yaw;             /* degrees */
} Attitude3D;

/**
 * @brief Creates the offscreen render target for the 3D view.
 *
 * @param a The 3D view.
 */
void att_init(Attitude3D *a);

/**
 * @brief Frees the render target.
 *
 * @param a The 3D view.
 */
void att_free(Attitude3D *a);

/**
 * @brief Sets the orientation to show.
 *
 * @param a     The 3D view.
 * @param pitch Pitch in degrees.
 * @param roll  Roll in degrees.
 * @param yaw   Yaw in degrees.
 */
void att_set(Attitude3D *a, float pitch, float roll, float yaw);

/**
 * @brief Draws a titled card with the 3D view inside it.
 *
 * @param a     The 3D view.
 * @param card  Bounds of the card.
 * @param title Title of the card.
 */
void att_draw(Attitude3D *a, Rectangle card, const char *title);

#endif
