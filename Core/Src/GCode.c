#include "GCode.h"

#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#define GCODE_PI 3.14159265358979323846
#define GCODE_ARC_SEGMENT_MM 0.25

/* Only the commands needed by this project are accepted. */
static bool supported_command(unsigned int number)
{
    switch (number)
    {
    //if supported return true else false
        case 0: case 1: case 2:
        case 94: case 95: case 96: case 97: case 98: case 99:
            return true;
        default:
            return false;
    }
}

//Parses GCode
//Takes a line of gcode and command struct
//const char *line points to the first character of the string and cannot be changed (hence const)
//GCodeCommand *command points to the structure the original structure that receives parsed data
GCodeStatus GCode_Parse(const char *line, GCodeCommand *command)
{
	//If line or command are not correct
    if (line == NULL || command == NULL)
        return GCODE_BAD_SYNTAX;

    //Clears entire struct because omitted parameters should remain absent
    memset(command, 0, sizeof(*command));

    //create new pointer to line (does not create a new string)
    const char *p = line;
    //boolean to represent if GCode command was found
    bool found_g = false;
    //Boolean to represent if a GCode word was parsed
    bool saw_word = false;
    //Boolean to represent if a line number was found
    bool found_n = false;

    //While a null terminator has not been encountered (end)
    while (*p != '\0')
    {
    	//Advance through spaces
    	//Need unsigned char for isspace
        while (isspace((unsigned char)*p))
            ++p;
        //Handle comments in GCode
        if (*p == '\0' || *p == ';')
            break; /* semicolon starts a comment */

        if (*p == '(')
        {
            ++p;
            while (*p != '\0' && *p != ')')
                ++p;
            if (*p != ')')
                return GCODE_BAD_SYNTAX;
            ++p;
            continue; /* skip parenthesized comment */
        }
        //If not a letter
        if (!isalpha((unsigned char)*p))
            return GCODE_BAD_SYNTAX;

        //Converts to upper case char if necessary and stores in letter then increments to next character (*p++)
        char letter = (char)toupper((unsigned char)*p++);

        //Pointer used to determine where number parsing has stopped
        char *end = NULL;
        //Set equal to zero to see if it changes after strtol and strtod because of range error
        errno = 0;


        if (letter == 'G' || letter == 'N')
        {
        	//converts string p to a long integer type and sets end ptr set to null and &end updated to the char after
            long value = strtol(p, &end, 10);
            //If conversion failed (no valid number)
            //or errno changed(indicating that an overflow/underflow occurred) or value is outside of uint16_t
            if (end == p || errno == ERANGE || value < 0 || value > 65535)
                return GCODE_BAD_SYNTAX;
            //Sets P to point to first char that wasnt a part of number
            p = end;

            //GCode word successfully parsed
            saw_word = true;
            if (letter == 'N')
            {
            	//n was already found so error is present
                if (found_n) return GCODE_BAD_SYNTAX;
                found_n = true; /* optional line number; not needed for execution */
            }
            else
            {
            	//g was already found so error present (only one g command per line)
                if (found_g) return GCODE_BAD_SYNTAX;
                found_g = true;
                command->number = (uint16_t)value;
            }
            //skips remaining code in current iteration of while loop
            continue;
        }
        //If this part executes G and N have already been handled or dont exist

        //Converts a p string to a double (coordinates and feed rates can include decimals)
        double value = strtod(p, &end);
        // end didnt change so the conversion was unsuccessful or outside of required range
        if (end == p || errno == ERANGE || !isfinite(value))
            return GCODE_BAD_SYNTAX;
        //Sets P back to first char that wasnt a part of number
        p = end;
        saw_word = true;

        //Initializes field and present pointers
        double *field = NULL;
        uint8_t *present = NULL;
        switch (letter)
        {
            case 'X': field = &command->x; present = &command->has_x; break;
            case 'Y': field = &command->y; present = &command->has_y; break;
            case 'Z': field = &command->z; present = &command->has_z; break;
            case 'I': field = &command->i; present = &command->has_i; break;
            case 'J': field = &command->j; present = &command->has_j; break;
            case 'F': field = &command->f; present = &command->has_f; break;
            default: return GCODE_UNSUPPORTED;
          }
		  //Checks whether present parameter has already been provided
          if (*present) return GCODE_BAD_SYNTAX;

          //double that field is pointing to which is now &command parameter is assigned value
          *field = value;

          //Indicates that current address present is pointing to is true
          *present = 1;
      }

    //No G Code was parsed
      if (!saw_word) return GCODE_EMPTY;
      //No G command was present
      if (!found_g) return GCODE_BAD_SYNTAX;

      //Unsupported command was used
      if (!supported_command(command->number)) return GCODE_UNSUPPORTED;

      //negative feed rate is no possible
      if (command->has_f && command->f <= 0.0) return GCODE_BAD_PARAMETERS;

      //require x, y, I, and j parameters for arc/circle
      if (command->number == 2)
      {
          /* First version supports endpoint + I/J center-offset arcs only. */
          if (!command->has_x || !command->has_y ||
              !command->has_i || !command->has_j)
              return GCODE_BAD_PARAMETERS;
      }

      // Requires at least one movement coordinate for linear movement and i and j are only for circular
      else if (command->number == 0 || command->number == 1)
      {
          if (!(command->has_x || command->has_y || command->has_z))
              return GCODE_BAD_PARAMETERS;
          if (command->has_i || command->has_j)
              return GCODE_BAD_PARAMETERS;
      }
      //For custom g code commands because they cannot include movement
      else
      {
          /* The project's custom G94..G99 take no coordinate parameters. */
          if (command->has_x || command->has_y || command->has_z ||
              command->has_i || command->has_j || command->has_f)
              return GCODE_BAD_PARAMETERS;
      }
      //Parsing was successful
      return GCODE_OK;
  }

//Intereprets G Code status for serial display
  const char *GCode_StatusText(GCodeStatus status)
  {
      switch (status)
      {
          case GCODE_OK:             return "OK";
          case GCODE_EMPTY:          return "Empty/comment";
          case GCODE_BAD_SYNTAX:     return "Invalid syntax";
          case GCODE_BAD_PARAMETERS: return "Missing/invalid parameters";
          case GCODE_UNSUPPORTED:    return "Unsupported command/word";
          default:                   return "Unknown error";
      }
  }

  // Calculated linear GCode Plan
  //Returns GCodeStatus indicating result
  GCodeStatus GCode_PlanLinear(
      const GCodeCommand *command,
      const GCodePosition *current,
      GCodeLinearPlan *plan)
  {
      // Check for invalid pointers
      if (command == NULL || current == NULL || plan == NULL)
          return GCODE_BAD_SYNTAX;

      // This function only handles G01 straight line movement
      if (command->number != 1)
          return GCODE_UNSUPPORTED;

      // Require a positive feed rate for now
      if (!command->has_f || command->f <= 0.0)
          return GCODE_BAD_PARAMETERS;

      // Start with the current position
      plan->target = *current;

      // Update coordinates provided by the G-code
      if (command->has_x)
          plan->target.x = command->x;

      if (command->has_y)
          plan->target.y = command->y;

      if (command->has_z)
          plan->target.z = command->z;

      // Calculate displacement along each axis
      plan->dx = plan->target.x - current->x;
      plan->dy = plan->target.y - current->y;
      plan->dz = plan->target.z - current->z;

      // Calculate total travel distance
      plan->distance = sqrt(
          plan->dx * plan->dx +
          plan->dy * plan->dy +
          plan->dz * plan->dz
      );

      // Store feed rate
      plan->feedRate = command->f;

      // Calculate ideal movement time in seconds
      plan->estimatedTime =
          60.0 * plan->distance / plan->feedRate;

      return GCODE_OK;
  }

  //Calculates the arc plan and returns the status
 GCodeStatus GCode_PlanArc(
		 const GCodeCommand *command,
		 const GCodePosition *current,
		 GCodeArcPlan *plan)
 {

     // Check for invalid pointers
     if (command == NULL || current == NULL || plan == NULL)
         return GCODE_BAD_SYNTAX;

     // This function only handles G02 circular movement
     if (command->number != 2)
         return GCODE_UNSUPPORTED;

     // Require endpoint, center offsets, and positive feed rate
        if (!command->has_x || !command->has_y ||
            !command->has_i || !command->has_j ||
            !command->has_f || command->f <= 0.0 ||
            command->has_z)
        {
            return GCODE_BAD_PARAMETERS;
        }

        //Sets the start and target to te dereferenced pointer current
        plan->start = *current;
        plan->target = *current;

        plan->target.x = command->x;
        plan->target.y = command->y;

        // I and J are offsets from the starting point
        plan->centerX = current->x + command->i;
        plan->centerY = current->y + command->j;

        // Calculate radius at starting and ending points
        double startRadius = hypot(
            current->x - plan->centerX,
            current->y - plan->centerY);

        double endRadius = hypot(
            plan->target.x - plan->centerX,
            plan->target.y - plan->centerY);

        if (!isfinite(startRadius) || !isfinite(endRadius) ||
            startRadius <= 0.0)
            return GCODE_BAD_PARAMETERS;

        // Both points must lie on approximately the same circle
        double tolerance = fmax(0.05, startRadius * 0.001);

        if (fabs(startRadius - endRadius) > tolerance)
            return GCODE_BAD_PARAMETERS;

        plan->radius = startRadius;

        // Determine the two angles using atan2()
        //Correctly handles four quadrants
        plan->startAngle = atan2(
            current->y - plan->centerY,
            current->x - plan->centerX);

        double endAngle = atan2(
            plan->target.y - plan->centerY,
            plan->target.x - plan->centerX);

        // Positive clockwise angular travel
        plan->sweepAngle = plan->startAngle - endAngle;

        if (plan->sweepAngle <= 0.0)
            plan->sweepAngle += 2.0 * GCODE_PI;

        // Arc length and ideal travel time
        plan->arcLength = plan->radius * plan->sweepAngle;
        plan->feedRate = command->f;
        plan->estimatedTime =
            60.0 * plan->arcLength / plan->feedRate;

        if (!isfinite(plan->arcLength) ||
            !isfinite(plan->estimatedTime))
            return GCODE_BAD_PARAMETERS;

        // Divide the arc into short linear segments
        double count = ceil(
            plan->arcLength / GCODE_ARC_SEGMENT_MM);

        if (!isfinite(count) || count > 10000.0)
            return GCODE_BAD_PARAMETERS;

        plan->segments = (uint32_t)fmax(1.0, count);

        return GCODE_OK;
 }

 //Calculates each interpolation point
 //Returns the status
 //Takes arguments for the Arc plan struct which is now immutable, the index(iteration) and the target position
 GCodeStatus GCode_ArcPoint(
     const GCodeArcPlan *plan,
     uint32_t index,
     GCodePosition *point)
 {
	 //Arguments arent valid
     if (plan == NULL || point == NULL ||
         plan->segments == 0 ||
         index > plan->segments)
         return GCODE_BAD_PARAMETERS;

     double fraction =
         (double)index / (double)plan->segments;

     // Clockwise movement decreases the angle
     double angle =
         plan->startAngle - fraction * plan->sweepAngle;

     point->x =
         plan->centerX + plan->radius * cos(angle);

     point->y =
         plan->centerY + plan->radius * sin(angle);

     point->z = plan->start.z;

     // Ensure the final point exactly matches the G-code
     if (index == plan->segments)
         *point = plan->target;

     return GCODE_OK;
 }

