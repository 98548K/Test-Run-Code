#include "vex.h"
#include "Main-Tasks/user-control.h"
#include "Main-Tasks/robot-config.h"
#include "Helpers/odometry.h"
#include "Main-Tasks/pre-auton.h"
#include "Auton/autonomous.h"

using namespace vex;
competition Competition;


bool valid;

bool enabledComp() {
  if (Competition.isEnabled()){
    valid = true;
    Controller1.ButtonY.pressed(setWing);
    Controller1.ButtonRight.pressed(setDescore);
    Controller1.ButtonDown.pressed(setIntakePiston);
    Controller1.ButtonX.pressed(setSpeed);
  }
  else if (!Competition.isEnabled()) valid = false;

  return valid;
}

int main() {
  Competition.autonomous(autonomous);
  Competition.drivercontrol(usercontrol);
  task odomTask = task(positionTracking);
  pre_auton();
  while (true) {
    wait(100, msec);
  }
}
