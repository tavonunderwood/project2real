#ifndef GCODE_H_
#define GCODE_H_

#include <stdint.h>

/* One parsed G-code command. Positions and feed use mm and mm/min. */
typedef struct
{
    uint16_t number;       /* 0, 1, 2, 94 ... 99 */
    double x, y, z;        /* Coordinate words */
    double i, j;           /* Arc-center offsets from current XY position */
    double f;              /* Feed rate in mm/min */
    uint8_t has_x, has_y, has_z;
    uint8_t has_i, has_j, has_f;
} GCodeCommand;

typedef enum
{
    GCODE_OK = 0,
    GCODE_EMPTY,
    GCODE_BAD_SYNTAX,
    GCODE_BAD_PARAMETERS,
    GCODE_UNSUPPORTED
} GCodeStatus;

/* Parses ONE null-terminated line. Never moves any hardware. */
GCodeStatus GCode_Parse(const char *line, GCodeCommand *command);
const char *GCode_StatusText(GCodeStatus status);

#endif /* GCODE_H_ */
