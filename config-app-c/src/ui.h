/*
 *****************************************************************************
 * File: ui.h
 * Author: Claude (Anthropic)
 * Date: 20-11-2026
 * Brief: Interface for the shared UI toolkit.
 *****************************************************************************
 */

/*
 * Shared UI toolkit on top of raylib + raygui: dark theme, cards, buttons,
 * segmented control, sidebar items, numeric fields and modal dialogs.
 *
 * raygui supplies the dropdowns, the lock mechanism (GuiLock/GuiIsLocked) and
 * the font/style plumbing. Everything it lacks or draws plainly is built here.
 */
#ifndef UI_H
#define UI_H

#include <stdbool.h>

#include "raylib.h"
#include "raygui.h"

/* ---- Palette ---- */

/* clang-format off */
#define UI_BG      (Color){15, 17, 22, 255}   /* page */
#define UI_SIDEBAR (Color){20, 23, 30, 255}
#define UI_CARD    (Color){27, 31, 40, 255}
#define UI_CARD_HI (Color){38, 43, 56, 255}   /* hover / raised */
#define UI_BORDER  (Color){48, 55, 70, 255}
#define UI_FIELD   (Color){18, 21, 28, 255}   /* inputs, plot wells */
#define UI_GRID    (Color){40, 46, 59, 255}
#define UI_TEXT    (Color){228, 232, 240, 255}
#define UI_MUTED   (Color){132, 141, 158, 255}
#define UI_ACCENT  (Color){70, 152, 255, 255}
#define UI_GREEN   (Color){46, 194, 126, 255}
#define UI_RED     (Color){242, 85, 90, 255}
#define UI_ORANGE  (Color){255, 159, 64, 255}

/* Series colours tuned for the dark background. */
#define UI_SERIES_RED    (Color){255, 99, 99, 255}
#define UI_SERIES_GREEN  (Color){84, 214, 140, 255}
#define UI_SERIES_BLUE   (Color){92, 160, 255, 255}
#define UI_SERIES_PURPLE (Color){187, 128, 255, 255}
#define UI_SERIES_ORANGE (Color){255, 171, 76, 255}
#define UI_SERIES_CYAN   (Color){64, 212, 232, 255}
/* clang-format on */

/* ---- Metrics ---- */

#define UI_TEXT_SIZE    16
#define UI_SMALL        13
#define UI_PAD          16 /* card inner padding */
#define UI_GAP          12 /* space between cards */
#define UI_RADIUS       8
#define UI_FIELD_H      32
#define UI_ROW_H        40 /* label + field row */
#define UI_BTN_H        36
#define UI_CARD_HEAD    42   /* height of a card's title strip */
#define UI_TEXT_SPACING 0.0f /* whole-pixel glyph advances keep small text evenly sharp */

/* ---- Setup ---- */

/**
 * @brief Initialises the UI toolkit: loads the font and applies the dark raygui theme.
 *
 * Call once, after InitWindow().
 */
void ui_init(void);

/**
 * @brief Releases what ui_init() loaded (the font).
 */
void ui_shutdown(void);

/**
 * @brief Ends a frame of UI input handling.
 *
 * Call once per frame after drawing. It forgets the press that a click was waiting on once the
 * mouse button is up, so a drag that ends elsewhere never counts as a click.
 */
void ui_end_frame(void);

/* ---- Layout helpers ---- */

/**
 * @brief Shrinks a rectangle by the same margin on every side.
 *
 * @param r Rectangle to shrink.
 * @param p Margin to remove from each side, in pixels.
 * @return The smaller rectangle.
 */
static inline Rectangle ui_inset(Rectangle r, float p)
{
    return (Rectangle){r.x + p, r.y + p, r.width - 2 * p, r.height - 2 * p};
}

/**
 * @brief Returns the i-th of n equal columns of an area, separated by a gap.
 *
 * @param area Area to divide.
 * @param n    Number of columns.
 * @param i    Index of the column to return (0 based).
 * @param gap  Space between columns, in pixels.
 * @return The i-th column.
 */
static inline Rectangle ui_col(Rectangle area, int n, int i, float gap)
{
    float w = (area.width - gap * (float)(n - 1)) / (float)n;
    return (Rectangle){area.x + (float)i * (w + gap), area.y, w, area.height};
}

/**
 * @brief Returns the i-th of n equal rows of an area, separated by a gap.
 *
 * @param area Area to divide.
 * @param n    Number of rows.
 * @param i    Index of the row to return (0 based).
 * @param gap  Space between rows, in pixels.
 * @return The i-th row.
 */
static inline Rectangle ui_row(Rectangle area, int n, int i, float gap)
{
    float h = (area.height - gap * (float)(n - 1)) / (float)n;
    return (Rectangle){area.x, area.y + (float)i * (h + gap), area.width, h};
}

/* ---- Text ---- */

/**
 * @brief Returns the font the toolkit draws with.
 *
 * @return The UI font.
 */
Font ui_font(void);

/**
 * @brief Draws text with its top-left corner at a point.
 *
 * @param text Text to draw.
 * @param x    Left edge.
 * @param y    Top edge.
 * @param size Font size in pixels.
 * @param c    Colour to draw with.
 */
void ui_text(const char *text, float x, float y, float size, Color c);

/**
 * @brief Draws text in a faux bold.
 *
 * The text is drawn twice, a fraction of a pixel apart.
 *
 * @param text Text to draw.
 * @param x    Left edge.
 * @param y    Top edge.
 * @param size Font size in pixels.
 * @param c    Colour to draw with.
 */
void ui_text_bold(const char *text, float x, float y, float size, Color c);

/**
 * @brief Draws text so that it ends at a given x position.
 *
 * @param text  Text to draw.
 * @param right Right edge of the text.
 * @param y     Top edge.
 * @param size  Font size in pixels.
 * @param c     Colour to draw with.
 */
void ui_text_right(const char *text, float right, float y, float size, Color c);

/**
 * @brief Draws text centred in a rectangle.
 *
 * @param text Text to draw.
 * @param r    Bounds of the control.
 * @param size Font size in pixels.
 * @param c    Colour to draw with.
 */
void ui_text_centered(const char *text, Rectangle r, float size, Color c);

/**
 * @brief Measures the width of a piece of text.
 *
 * @param text Text to draw.
 * @param size Font size in pixels.
 * @return Width in pixels.
 */
float ui_text_width(const char *text, float size);

/* ---- Surfaces ---- */

/**
 * @brief Draws a filled rounded rectangle.
 *
 * @param r      Bounds of the control.
 * @param radius Corner radius in pixels.
 * @param fill   Fill colour.
 */
void ui_rrect(Rectangle r, float radius, Color fill);

/**
 * @brief Draws a filled rounded rectangle with a 1 pixel border.
 *
 * @param r      Bounds of the control.
 * @param radius Corner radius in pixels.
 * @param fill   Fill colour.
 * @param border Border colour.
 */
void ui_rrect_bordered(Rectangle r, float radius, Color fill, Color border);

/**
 * @brief Draws a rounded card.
 *
 * `title` (optional) is drawn in a strip at the top. Use ui_card_body() for the area underneath it.
 *
 * @param r     Bounds of the card.
 * @param title Title for the top strip, or NULL for none.
 */
void ui_card(Rectangle r, const char *title);

/**
 * @brief Returns the padded area inside a card, below its title strip if it has one.
 *
 * @param r      Bounds of the card.
 * @param titled Whether the card has a title strip.
 * @return The area to place the card's contents in.
 */
Rectangle ui_card_body(Rectangle r, bool titled);

/**
 * @brief Draws a filled circle.
 *
 * @param cx     Centre x.
 * @param cy     Centre y.
 * @param radius Radius in pixels.
 * @param c      Colour to draw with.
 */
void ui_dot(float cx, float cy, float radius, Color c);

/* ---- Controls ---- */

/**
 * @brief Draws a neutral button.
 *
 * @param r    Bounds of the control.
 * @param text Button label.
 * @return true on the frame the button is clicked.
 */
bool ui_btn(Rectangle r, const char *text);

/**
 * @brief Draws a filled button in an accent colour.
 *
 * @param r    Bounds of the control.
 * @param text Button label.
 * @param base Fill colour (it brightens on hover and darkens when pressed).
 * @return true on the frame the button is clicked.
 */
bool ui_button(Rectangle r, const char *text, Color base);

/**
 * @brief Draws a text-only action that is underlined on hover.
 *
 * @param r    Bounds of the control.
 * @param text Link text.
 * @return true on the frame the link is clicked.
 */
bool ui_link(Rectangle r, const char *text);

/**
 * @brief Draws a sidebar navigation item.
 *
 * @param r      Bounds of the control.
 * @param label  Item text.
 * @param active Whether this is the current page.
 * @return true on the frame the item is clicked.
 */
bool ui_nav_item(Rectangle r, const char *label, bool active);

/**
 * @brief Draws a pill-shaped tab strip with items sized to their text.
 *
 * @param r      Bounds (the strip's x, y and height are used; its width follows the labels).
 * @param labels Semicolon-separated labels, for example "Angles;Rates".
 * @param active Index of the selected item; updated when another is clicked.
 * @return true if the selection changed.
 */
bool ui_segmented(Rectangle r, const char *labels, int *active);

/**
 * @brief Works out how wide a tab strip with these labels is.
 *
 * @param labels Semicolon-separated labels.
 * @return Width in pixels.
 */
float ui_segmented_width(const char *labels);

/**
 * @brief Draws a checkbox with a label.
 *
 * @param r     Bounds of the control.
 * @param label Label text.
 * @param value The checked state; toggled when clicked.
 * @return true on the frame the checkbox is toggled.
 */
bool ui_checkbox(Rectangle r, const char *label, bool *value);

/* Numeric entry: click to type (Enter / click-away commits, Esc cancels); the
 * chevrons or mouse wheel step by `step`. While typing, click or use Left / Right /
 * Home / End to move the caret, and Backspace / Delete to edit at it. */
typedef struct {
    double value;
    double step, min, max;
    int decimals;
    bool editing;
    char buf[32];
    int cursor; /* caret position in buf, 0..strlen(buf) */
} NumField;

/**
 * @brief Sets up a number field.
 *
 * @param f        The number field.
 * @param value    Initial value.
 * @param step     Amount the chevrons and mouse wheel change the value by.
 * @param min      Smallest allowed value.
 * @param max      Largest allowed value.
 * @param decimals Number of decimals to show.
 */
void numfield_init(NumField *f, double value, double step, double min, double max, int decimals);

/**
 * @brief Sets a field's value, clamped to its range, and ends any edit in progress on it.
 *
 * Ignores NaN and infinity.
 *
 * @param f     The number field.
 * @param value New value.
 */
void numfield_set(NumField *f, double value);

/**
 * @brief Handles the input for one number box and draws it.
 *
 * Each frame, in this order: the mouse (a click in the text area starts editing or places the
 * caret, a click on a chevron steps the value, a click anywhere else commits an edit in progress);
 * the wheel, which steps the value when not typing; the keyboard while editing (digits and number
 * characters, Backspace, Delete, the arrow keys, Home, End, Enter to commit and Esc to cancel);
 * then the drawing. While editing, the text shown is the raw string being typed; otherwise it is
 * the value formatted to its decimals. The value is only parsed and clamped when the edit is
 * committed.
 *
 * @param f      The number field.
 * @param bounds Bounds of the whole box, chevrons included.
 */
void numfield_draw(NumField *f, Rectangle bounds);

/**
 * @brief Commits whichever number field is being edited.
 *
 * Call when switching tabs or opening a dialog, so a half-typed value is not lost.
 */
void ui_commit_edit(void);

/**
 * @brief Draws a label on the left and a number field right-aligned in a row.
 *
 * @param row   Bounds of the row.
 * @param label Label text.
 * @param f     The number field.
 */
void ui_field_row(Rectangle row, const char *label, NumField *f);

/* ---- Modal dialogs (drawn last; callers lock raygui while one is open) ---- */

typedef void (*ModalCb)(void *ctx, int button);
typedef void (*FilePickCb)(void *ctx, const char *path); /* path == NULL on cancel */

/**
 * @brief Opens a message dialog.
 *
 * `buttons` is semicolon separated ("Yes;No"); the first is the primary action, which Enter
 * triggers, and Esc triggers the last. `cb` may be NULL and is called with the index of the pressed
 * button after the dialog has closed, so it may open another dialog.
 *
 * @param title   Title text.
 * @param msg     Message text (word-wrapped).
 * @param buttons Semicolon-separated button labels.
 * @param cb      Called with the pressed button's index, or NULL.
 * @param ctx     User pointer passed back to the callback.
 */
void ui_modal_open(const char *title, const char *msg, const char *buttons, ModalCb cb, void *ctx);

/**
 * @brief Opens a file picker listing the files with a given extension in a directory.
 *
 * Names are listed in reverse order, which puts the newest first for timestamped names.
 * Double-clicking a row, or selecting it and pressing Open, chooses it.
 *
 * @param title Title text.
 * @param dir   Directory to list.
 * @param ext   File extension to list, for example ".csv".
 * @param cb    Called with the chosen path, or NULL if the dialog was cancelled.
 * @param ctx   User pointer passed back to the callback.
 */
void ui_file_picker_open(const char *title, const char *dir, const char *ext, FilePickCb cb,
                         void *ctx);

/**
 * @brief Reports whether a dialog is open.
 *
 * While one is open callers lock raygui so the page underneath ignores the mouse.
 *
 * @return true if a dialog is open.
 */
bool ui_modal_active(void);

/**
 * @brief Draws the open dialog, if any.
 *
 * Call last, so it sits over everything.
 */
void ui_modal_draw(void);

#endif
