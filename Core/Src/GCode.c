#include "GCode.h"

#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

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
GCodeStatus GCode_Parse(const char *line, GCodeCommand *command)
{
    if (line == NULL || command == NULL)
        return GCODE_BAD_SYNTAX;

    memset(command, 0, sizeof(*command));
    const char *p = line;
    bool found_g = false;
    bool saw_word = false;
    bool found_n = false;

    while (*p != '\0')
    {
        while (isspace((unsigned char)*p))
            ++p;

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

        if (!isalpha((unsigned char)*p))
            return GCODE_BAD_SYNTAX;

        char letter = (char)toupper((unsigned char)*p++);
        char *end = NULL;
        errno = 0;

        if (letter == 'G' || letter == 'N')
        {
            long value = strtol(p, &end, 10);
            if (end == p || errno == ERANGE || value < 0 || value > 65535)
                return GCODE_BAD_SYNTAX;
            p = end;
            saw_word = true;
            if (letter == 'N')
            {
                if (found_n) return GCODE_BAD_SYNTAX;
                found_n = true; /* optional line number; not needed for execution */
            }
            else
            {
                if (found_g) return GCODE_BAD_SYNTAX;
                found_g = true;
                command->number = (uint16_t)value;
            }
            continue;
        }

        double value = strtod(p, &end);
        if (end == p || errno == ERANGE || !isfinite(value))
            return GCODE_BAD_SYNTAX;
        p = end;
        saw_word = true;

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
          if (*present) return GCODE_BAD_SYNTAX;
          *field = value;
          *present = 1;
      }

      if (!saw_word) return GCODE_EMPTY;
      if (!found_g) return GCODE_BAD_SYNTAX;
      if (!supported_command(command->number)) return GCODE_UNSUPPORTED;
      if (command->has_f && command->f <= 0.0) return GCODE_BAD_PARAMETERS;

      if (command->number == 2)
      {
          /* First version supports endpoint + I/J center-offset arcs only. */
          if (!command->has_x || !command->has_y ||
              !command->has_i || !command->has_j)
              return GCODE_BAD_PARAMETERS;
      }
      else if (command->number == 0 || command->number == 1)
      {
          if (!(command->has_x || command->has_y || command->has_z))
              return GCODE_BAD_PARAMETERS;
          if (command->has_i || command->has_j)
              return GCODE_BAD_PARAMETERS;
      }
      else
      {
          /* The project's custom G94..G99 take no coordinate parameters. */
          if (command->has_x || command->has_y || command->has_z ||
              command->has_i || command->has_j || command->has_f)
              return GCODE_BAD_PARAMETERS;
      }

      return GCODE_OK;
  }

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




