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

// Parses a NULL terminated line but does not move
GCodeStatus GCode_Parse(const char *line, GCodeCommand *command);

//returns a text converted version of the provided GCode Status for serial debugging
const char *GCode_StatusText(GCodeStatus status);

//struct for x, y and z target position
typedef struct
{
    double x;
    double y;
    double z;
} GCodePosition;

//Another struct with relative targets, distances, feed rates and associated time for linear planning
typedef struct
{
	//nested struct
    GCodePosition target;

    double dx;
    double dy;
    double dz;

    double distance;
    double feedRate;
    double estimatedTime;

} GCodeLinearPlan;

// Linear plan prototype
GCodeStatus GCode_PlanLinear(
		//parsed gCode
		//command and current should not be modified
    const GCodeCommand *command,
	//current coordinates
    const GCodePosition *current,
	//calculated results are stored and updated here
    GCodeLinearPlan *plan);

//struct for arc planning
typedef struct
{
    GCodePosition start;
    GCodePosition target;

    double centerX;
    double centerY;

    double radius;
    double startAngle;
    double sweepAngle;

    double arcLength;
    double feedRate;
    double estimatedTime;

    uint32_t segments;

} GCodeArcPlan;

GCodeStatus GCode_PlanArc(

	const GCodeCommand *command,
	const GCodePosition *current,
	GCodeArcPlan *plan
);

GCodeStatus GCode_ArcPoint(
    const GCodeArcPlan *plan,
    uint32_t index,
    GCodePosition *point);


#endif /* GCODE_H_ */
