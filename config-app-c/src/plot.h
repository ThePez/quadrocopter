/*
 *****************************************************************************
 * File: plot.h
 * Author: Claude (Anthropic)
 * Date: 20-11-2026
 * Brief: Interface and data structures for the line plots.
 *****************************************************************************
 */

/*
 * Line plot used for both live telemetry and recorded sessions.
 *
 *  - Live plots own a fixed-size sliding buffer and always show all of it.
 *  - Static plots point at someone else's arrays (a loaded Session) and share a
 *    PlotView, so zooming/panning time on one tab moves all of them.
 *    Scroll = zoom, drag = pan, double-click = reset.
 */
#ifndef PLOT_H
#define PLOT_H

#include <stdbool.h>

#include "raylib.h"
#include "recorder.h"

#define PLOT_MAX_SERIES 8

typedef struct {
    double x0, x1;       /* visible time range */
    double full0, full1; /* range to return to on reset */
} PlotView;

typedef struct {
    const char *title;
    const char *ylabel;
    const char *xlabel;

    int nseries;
    const char *names[PLOT_MAX_SERIES];
    Color colors[PLOT_MAX_SERIES];

    /* Data. For live plots these are owned; for static plots they alias. */
    bool live;
    double *t;
    float *y[PLOT_MAX_SERIES]; /* a NULL series is skipped; NaN values leave a gap */
    int count, cap;

    /* Live-plot controls */
    bool paused;
    double t0; /* time zero for x (set by plot_clear) */

    /* Static-plot view + markers */
    PlotView *view;
    const SessionEvent *events;
    int nevents;

    bool dragging;
    double last_press;
} Plot;

/**
 * @brief Sets up a live plot that owns a sliding buffer of its own.
 *
 * A live plot always shows everything in its buffer.
 *
 * @param p        The plot.
 * @param title    Title shown on the card.
 * @param ylabel   Label for the y axis.
 * @param nseries  Number of series (at most PLOT_MAX_SERIES).
 * @param names    Series names ("Group|Leaf" groups the legend).
 * @param colors   Series colours.
 * @param capacity Number of points kept.
 */
void plot_init_live(Plot *p, const char *title, const char *ylabel, int nseries,
                    const char *const *names, const Color *colors, int capacity);

/**
 * @brief Sets up a static plot that points at someone else's data.
 *
 * The data is bound afterwards with plot_bind(). Static plots share a PlotView, so zooming or
 * panning one moves all of them.
 *
 * @param p       The plot.
 * @param title   Title shown on the card.
 * @param ylabel  Label for the y axis.
 * @param nseries Number of series (at most PLOT_MAX_SERIES).
 * @param names   Series names ("Group|Leaf" groups the legend).
 * @param colors  Series colours.
 * @param view    The shared visible time range.
 */
void plot_init_static(Plot *p, const char *title, const char *ylabel, int nseries,
                      const char *const *names, const Color *colors, PlotView *view);

/**
 * @brief Frees a live plot's buffers and clears the plot.
 *
 * @param p The plot.
 */
void plot_free(Plot *p);

/**
 * @brief Appends one point to a live plot (x = time since the plot was cleared).
 *
 * Does nothing while the plot is paused.
 *
 * @param p      The plot.
 * @param t      Time of the sample, on the now_s() clock.
 * @param values One value per series.
 */
void plot_push(Plot *p, double t, const float *values);

/**
 * @brief Empties a live plot and restarts its time axis at zero.
 *
 * @param p The plot.
 */
void plot_clear(Plot *p);

/**
 * @brief Binds one series of a static plot to external data.
 *
 * All series share one time axis. The data is not copied or freed.
 *
 * @param p      The plot.
 * @param series Series index.
 * @param t      Time of each point, in seconds.
 * @param y      Value of each point (NaN leaves a gap).
 * @param count  Number of points.
 */
void plot_bind(Plot *p, int series, const double *t, const float *y, int count);

/**
 * @brief Draws the whole plot card and, for static plots, handles zoom and pan input.
 *
 * Works out the visible x range, the visible samples and the y range, then draws the grid, the
 * ticks, the series (thinned when there are more points than pixels) and the hover read-out. Scroll
 * zooms, drag pans and double-click resets a static plot.
 *
 * @param p      The plot.
 * @param bounds Bounds of the card.
 */
void plot_draw(Plot *p, Rectangle bounds);

/**
 * @brief Chooses the y-axis range to display for a data range.
 *
 * The limits snap to multiples of a "nice" step, so they only move in whole steps. The axis stays
 * put while a signal wiggles and only jumps when it genuinely leaves the frame, instead of
 * rescaling on every sample.
 *
 * @param data_lo Smallest value in the data.
 * @param data_hi Largest value in the data.
 * @param out_lo  Receives the lower axis limit.
 * @param out_hi  Receives the upper axis limit.
 */
void plot_pick_y_range(double data_lo, double data_hi, double *out_lo, double *out_hi);

#endif
