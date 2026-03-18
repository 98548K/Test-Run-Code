#include "vex.h"
#include "Auton/auton-selector.h"
#include "Main-Tasks/robot-config.h"

void pre_auton(void) {
  vexcodeInit();
  Drivetrain.setDriveVelocity(100, pct);
  selectable();
}
