
#if !defined(HTUI)
#define HTUI

#include "definitions.h"


#if !defined(_HTUI_EXPORT) && defined(HTUI_EXPORT_STATIC)
#define _HTUI_EXPORT static
#define HTUI_EXTERNAL_EXPORT __attribute((unused)) static 
#else

#if !defined(HTUI_EXTERNAL_EXPORT)
#define HTUI_EXTERNAL_EXPORT extern
#endif

#if !defined (_HTUI_EXPORT)
#define _HTUI_EXPORT
#endif

#endif

typedef enum{
        /* don't update the screen yet */
        htui_draw_command_mode_pending,
        /* deep clean the area in the command before writing data to the screen */
        htui_draw_command_mode_deep_clean,
        /* completely wipe the screan before processing any commands. */
        htui_draw_command_mode_full_deep_clean,
        /* submit and screen updates */
        htui_draw_command_mode_finished,
} htui_display_draw_command_mode;

typedef struct{
        u8 x, y, width, height;
        /* row major, assumes bitset*/
        u8 * buffer;
        htui_display_draw_command_mode mode;
} htui_display_draw_command;


/*TODO: these external functions only work in a static linking context, if we are dynamic linking these probably need to be function pointers that are stored in the state. */

/* this is meant to be implementoud by the code using this module. this is called multiple times until the mode is set to finished. 
 * this assumes that any relivent data passed in is not needed after its invocation.*/
HTUI_EXTERNAL_EXPORT bool8 htui_external_draw(htui_display_draw_command * command, void * p_user_state);

/* basic font loading stuff, why because I want japanese on this radio. And i guess other languages are cool too. https://www.gnu.org/software/gettext/manual/html_node/index.html*/
typedef struct {
        u8 * data;
        u8 width, height;
} htui_glyph;

/* TODO these need to have a callback passed into them because they might unload the data
 * and the burden of holding onto the data should be on the ui library*/
HTUI_EXTERNAL_EXPORT bool8 htui_external_list_fonts(fat_str ** out_fonts, u32 * out_fonts_size, void * user_state);
HTUI_EXTERNAL_EXPORT bool8 htui_external_list_code_points(fat_str const font, u8 ** out_code_points, u32 * out_code_points_size, void * user_state);
/* givbe pointer to a bitmap where the width and height are the bits, this will be called every time we need a glyph so this should be fast.
 * the memory used if the glyph needs to be loaded should be managed by the callee and we ecpect the glyph returned from this to be good until
 * neXt invocation of this function. */
HTUI_EXTERNAL_EXPORT bool8 htui_external_get_glyph(fat_str const font, u32 code_point_index, htui_glyph const ** out_glyph, void * user_state);

typedef enum{
        htui_return_error = 0,
        htui_return_success,
        htui_return_outside_of_screen,
        htui_return_outside_of_bounding_box,
} htui_return;

typedef enum{
        htui_text_display_fade = 1 << 0,
        htui_text_display_wrap = 1 << 1,
        htui_text_display_marque = 1 << 2,
        htui_text_display_bold = 1 << 3,
        htui_text_display_underline = 1 << 4,
} htui_text_display_flags;

typedef enum{
        htui_screen_state_unknown = 0,
        htui_screen_state_dirty,
        htui_screen_state_clean,
} htui_screen_state;

/* we assume normal size here is 24x24 12x24 for halfwidth(regular charactes) and each size 1.5 times larger*/
typedef enum {
        htui_size_tiny,
        htui_size_small,
        htui_size_normal,
        htui_size_big,
        htui_size_giant
} htui_size;

#define HTUI_COMPONENT_TYPE\
        X(text)\
        X(button)\
        X(scroller)\
        X(throbber)\
        X(progress_bar)
typedef enum{
#define X(name) htui_component_type_##name,
HTUI_COMPONENT_TYPE
#undef X
} htui_component_type;

typedef struct {
        htui_component_type type;
} htui_component_info;

#define HTUI_AREA_TYPE\
        X(vertical)\
        X(horizontal)\
        X(floating)
typedef enum{
#define X(name) htui_area_type_##name,
HTUI_AREA_TYPE
#undef X
} htui_area_type;

typedef enum PACKED{
        htui_command_type_button,
        htui_command_type_text,
        htui_command_type_image,
        htui_command_type_begin_area_vertical,
        htui_command_type_begin_area_horizontal,
        htui_command_type_begin_area_floating,
        htui_command_type_end_area,
} htui_command_type;

typedef struct { u8 x, y; } vec2u8;
typedef struct { u8 x, y, z, w; } vec4u8;

/*TODO: this can become a generic that we figure out the structure based on the first enum bytes. */
typedef struct {
        htui_command_type type;
        c_str text;
        u32 text_size;
        u16 component_id;
        htui_size size;
        u8 handle_size;
        union {
                bool8 is_pressable;
                u8 distance_from_left;
                u8 distance_from_top;
                u8 speed;
                bool8 flex;
                vec2u8 xy;
        };
        bool8 horizontal_lines;
        bool8 bold;
} htui_command;

typedef enum{
        htui_element_box,
        htui_element_character,
        htui_element_line,
        htui_element_dither,
        htui_element_dither_gradient,

        htui_element_box_n,
        htui_element_box_s,
        htui_element_box_e,
        htui_element_box_w,
        htui_element_box_ne,
        htui_element_box_nw,
        htui_element_box_se,
        htui_element_box_sw,
} htui_element_type;

typedef struct{
        htui_element_type type;
        u8 x, y, x2, y2;
} htui_element;

#define MAX_DRAW_COMMANDS 69
typedef struct{
        htui_screen_state screen_state;
        u16 width,height;
        void * internal_buffer;
        u32 buffer_usage;
        void * user_state;
        /*TODO as of Mar 11 2025: hold onto previous state for each component to tell if it needs to be re-rendered for its section of the screen. @Zea Lynn*/

        fat_str current_font;

        u16 component_id;
        u16 active_thing_id_stack[MAX_DRAW_COMMANDS];
        u16 active_thing_id_size;

        u16 selected_component_id;
        bool8 is_pressed;

        htui_command previous_commands[MAX_DRAW_COMMANDS];
        u32 previous_commands_size;

        htui_command commands[MAX_DRAW_COMMANDS];
        u32 commands_size;

} htui_state;

_HTUI_EXPORT bool8 htui_initalize(u8 width, u8 height, htui_state * state, void * user_state);

/*TODO as of March 11 2025: figure out how to only tell the paper display controller what parts of the buffer to re_render. @Zea Lynn*/
_HTUI_EXPORT bool8 htui_end_and_render(htui_state * state);


_HTUI_EXPORT htui_return htui_text(htui_state * state, u32 * id, u8 x, u8 y, u8 size, c_str format, ...);
_HTUI_EXPORT htui_return htui_bit_image(htui_state * state, u32 * id, u8 x, u8 y, vec2u8 size, u8 * bits);

_HTUI_EXPORT htui_return htui_add_margin(htui_state * state, u32 id, vec4u8 margin);
_HTUI_EXPORT htui_return htui_add_border(htui_state * state, u32 id, vec4u8 border);
_HTUI_EXPORT htui_return htui_add_padding(htui_state * state, u32 id, vec4u8 padding);
_HTUI_EXPORT htui_return htui_is_selectable(htui_state * state, u32 id);
/* returns what the current size and position of the element would be on the ui. 
 * this should be supper fast to grab as the ui should be keeping track of this to know if it has to send pixels or clean the screen*/
_HTUI_EXPORT htui_return htui_get_extent(htui_state * state, u32 id, rect * out_extent);

_HTUI_EXPORT htui_return htui_begin_area(htui_state * state, u32 * id);
/*Wraps a border arround the element including its margin, is used it insert borders*/
_HTUI_EXPORT htui_return htui_area_element_border(htui_state * state, u32 id);
_HTUI_EXPORT htui_return htui_limit_extent(htui_state * state, u32 id, rect extent);

/** ends operation for component or area*/
_HTUI_EXPORT htui_return htui_end(htui_state * state, u32 id);

#if defined(HTUI_IMPLEMENTATION)

#include <stdbool.h>
#include <string.h>
#include <stdio.h>
#include <stdarg.h>
#include <inttypes.h>
#include <stdlib.h>
#include "util.h"

/*TODO: have this sized based on some external macros also have it be a bitset*/
u8 buffer[(200*200)/8] = {0};
u32 const buffer_size = sizeof(buffer);

_HTUI_EXPORT bool8 htui_initalize(u8 width, u8 height, htui_state * state, void * user_state){
        memset(state, 0, sizeof(htui_state));
        state->width = width;
        state->height = height;
        state->user_state = user_state;
        return true;
}

_HTUI_EXPORT bool8 htui_begin(htui_state * state){
        state->commands_size = 0;
        return true;
}

static inline u32 _htui_scale_value(u32 value, htui_size size){
        if(size == htui_size_tiny){
                value = value * 2 / 3;
                value = value * 2 / 3;
        } else if(size == htui_size_small){
                value = value * 2 / 3;
        } else if(size == htui_size_big){
                value = value * 3 / 2;
        } else if(size == htui_size_giant){
                value = value * 3 / 2;
                value = value * 3 / 2;
        }
        return value;
}

static void _htui_draw_glyph(htui_state * state, fat_str const * fonts, u32 fonts_size, u8 x, u8 y, htui_size size, u32 code_point, vec2u8 * out_glyph_extent){
        /*TODO: check code point exists in current font map. htui_external_list_code_points*/
        htui_display_draw_command command;
        htui_glyph const * glyph;
        bool8 found_font_for_glyph = 0;
        u32 glyph_width = 0;
        u32 glyph_height = 0;
        u8 * workspace_buffer = NULL;

        ifor(f, fonts_size){
                found_font_for_glyph = htui_external_get_glyph(fonts[f], code_point, &glyph, state->user_state);
                if(found_font_for_glyph) break;
        }
        /*TODO: log error and crash and core dump*/
        if(!found_font_for_glyph || !glyph){
                printf("no font found for glyph \'%c\'%"PRIu32".\n", (u8)code_point, code_point);
                /*TODO: render a box when not test ui and we cant find a code_points glyph*/
                return;
        } 

        glyph_width = glyph->width;
        glyph_height = glyph->height;
        
        command.mode = htui_draw_command_mode_finished;
        command.x = x;
        command.y = y;
        command.buffer = glyph->data;
        command.width = glyph_width;
        command.height = glyph_height;

        /* TODO: when we have a lookup map, cache glyphs that are scaled so we don't need to keep calculating it.*/
        if(size == htui_size_normal) /*no op*/;
        else{
                if(size == htui_size_tiny){
                        glyph_width = glyph_width * 2 / 3;
                        glyph_width = glyph_width * 2 / 3;

                        glyph_height = glyph_height * 2 / 3;  
                        glyph_height = glyph_height * 2 / 3;  
                } else if(size == htui_size_small){
                        glyph_width = glyph_width * 2 / 3;

                        glyph_height = glyph_height * 2 / 3;  
                } else if(size == htui_size_big){
                        glyph_width = glyph_width * 3 / 2;

                        glyph_height = glyph_height * 3 / 2;  
                } else if(size == htui_size_giant){
                        glyph_width = glyph_width * 3 / 2;
                        glyph_width = glyph_width * 3 / 2;

                        glyph_height = glyph_height * 3 / 2;  
                        glyph_height = glyph_height * 3 / 2;  
                }

                /* scale */

                /*TODO: custom allocators. */
                workspace_buffer = malloc((glyph_width * glyph_height+7)/8);
                ifor(gx, glyph->width){
                        ifor(gy, glyph->height){
                                u32 sx = _htui_scale_value(gx, size), xy = _htui_scale_value(gy, size);
                                set_bit_at_index(workspace_buffer, glyph_width * xy + sx, test_bit_at_index(glyph->data, glyph->width * gy + gx));
                        }
                }
                command.buffer = workspace_buffer;
                command.width = glyph_width;
                command.height = glyph_height;
        }

        htui_external_draw(&command, state->user_state);
        if(workspace_buffer) free(workspace_buffer);

        /*TODO: make this use actuall kerning for nicer text*/
        out_glyph_extent->x = glyph_width;
        out_glyph_extent->y = glyph_height;
}

_HTUI_EXPORT bool8 htui_end_and_render(htui_state * state){

        htui_display_draw_command command = { .x = 50, .y = 50, .width = 100, .height = 100, .buffer = buffer, .mode = htui_draw_command_mode_full_deep_clean};

        fat_str * fonts;
        u32 fonts_size;
        htui_external_list_fonts(&fonts, &fonts_size, state->user_state);
        // printf("found %d fonts.\n", fonts_size);
        if(fonts_size == 0) return 0;

        if(state->screen_state == htui_screen_state_unknown){
                if(!htui_external_draw(&command, state->user_state)){ return 0; }
                state->screen_state=htui_screen_state_dirty;
        }
        /* 
        render things in order based on their area
        check component matches previous component.
        look for anything blocking the view of the component.
        if an areas offset was updated because a header disapeared, it means everything in that area neads to rerender on the display.

        things like lines on boxes should not need to display.
        if listing out boxes we should be able to combine the top and bottom parts of each box and avoid rerendering
         */
        ifor(i, state->commands_size){
                /* TODO: render a border and show when button is hovered.*/
                if(state->commands[i].type == htui_command_type_button){
                } else if(state->commands[i].type == htui_command_type_text) {
                        c_str text = state->commands[i].text;
                        vec2u8 offset = {0};
                        ifor(t, state->commands[i].text_size){
                                vec2u8 glyph_extent = {0};
                                _htui_draw_glyph(state, fonts, fonts_size, state->commands[i].xy.x + offset.x, state->commands[i].xy.y, state->commands[i].size, (u32)text[t], &glyph_extent);
                                offset.x += glyph_extent.x;
                        }
                }
        }

        /* TODO pointer to double buffer swap.*/
        state->previous_commands_size = state->commands_size;
        state->commands_size = 0;
        state->buffer_usage = 0;

        command.mode = htui_draw_command_mode_finished;
        if(!htui_external_draw(&command, state->user_state)){ return 0; }

        return 1;
}

static bool8 _htui_push_back_command(htui_state * state, htui_command * command){
        if(state->commands_size+1 > MAX_DRAW_COMMANDS) return false;
        state->commands[state->commands_size] = *command;
        state->commands_size += 1;
        return true;
}

#define _HTUI_MAX_COMPONENT_ID 42069

/* if the id passed in is outside of the currently allocated ids return false*/
static bool8 _htui_try_get_next_component_id(htui_state * state, u32 * component_id){
        if(state->component_id > _HTUI_MAX_COMPONENT_ID) return false;
        if(*component_id != U32_MAX){
                if(*component_id > state->component_id) return false;
                else return true;
        }
        *component_id = (state->component_id++);
        return true;
}

_HTUI_EXPORT htui_return htui_bit_image(htui_state * state, u32 * id, u8 x, u8 y, vec2u8 size, u8 * bits){

        return htui_return_success;
}

_HTUI_EXPORT htui_return htui_add_margin(htui_state * state, u32 id, vec4u8 margin){

        return htui_return_success;
}

_HTUI_EXPORT htui_return htui_add_border(htui_state * state, u32 id, vec4u8 border){

        return htui_return_success;
}

_HTUI_EXPORT htui_return htui_add_padding(htui_state * state, u32 id, vec4u8 padding){

        return htui_return_success;
}

_HTUI_EXPORT htui_return htui_is_selectable(htui_state * state, u32 id){

        return htui_return_success;
}

_HTUI_EXPORT htui_return htui_get_extent(htui_state * state, u32 id, rect * out_extent){

        return htui_return_success;
}

_HTUI_EXPORT htui_return htui_begin_area(htui_state * state, u32 * componet_id){
        htui_command command = {
                .type = htui_command_type_begin_area_vertical,
        };
        if(!_htui_push_back_command(state, &command)) return false;

        return true;
}

_HTUI_EXPORT htui_return htui_text(htui_state * state, u32 * id, u8 x, u8 y, u8 size, c_str format, ...){
        bool8 ret = _htui_try_get_next_component_id(state, id);
        if(!ret) return htui_return_error;
        va_list args;
        va_start(args, format);
        int printed_size = vsnprintf(buffer + state->buffer_usage, buffer_size - state->buffer_usage, format, args);
        va_end(args);

        htui_command text_command = {
                .type = htui_command_type_text,
                .text = buffer + state->buffer_usage,
                .text_size = printed_size,
                .component_id = *id,
                .size = size,
                .handle_size = 0,
                .xy = (vec2u8){.x = x, .y = y},
        };

        if(!_htui_push_back_command(state, &text_command)) return htui_return_error;

        /* TODO: custom allocators.*/
        state->buffer_usage += printed_size + 1;

        return htui_return_success;
}

/* TODO: check that we are in an area here.*/
_HTUI_EXPORT htui_return htui_end(htui_state * state, u32 component_id){
        htui_command command = {
                .type = htui_command_type_end_area,
        };
        _htui_push_back_command(state, &command);

        return htui_return_success;
}

#endif /* HTUI_IMPLEMENTATION */
#endif /* HTUI */
