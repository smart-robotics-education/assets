#ifndef POSITION_H
#define POSITION_H

#include <Arduino.h>

class Position {
  public:
    static const int MAX_SERVO_ANGLES = 24;
    int delayTime;
    int angles[MAX_SERVO_ANGLES];

    Position() : delayTime(0) {}

    Position(int delayTime, int* angles, int numServos) {
      this->delayTime = delayTime;
      memcpy(this->angles, angles, numServos * sizeof(int));
    }
};

#endif // POSITION_H
