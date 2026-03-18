#include "vex.h"
#include "Auton/auton-selector.h"
#include "Auton/autons.h"
#include "PIDs/PID-tuning.h"

void autonomous(void) {
    if (auton == "Skills") {
        Skills();
    }
    else if (auton == "Left") {
        Left();
    }
    else if (auton == "Right") {
        Right();
    }
    else if (auton == "Right") {
        Right();
    }
    else if (auton == "Left") {
        Left();
    }
    else if (auton == "Right 7") {
        Right_7_Block();
    }
    else if (auton == "Right Odom") {
        Odom_Right();
    }
    else if (auton == "Blue win pt") {
        
    }
    else if (auton == "Blue goal") {
        
    }
    else if (auton == "Red 4 ring") {
        
    }
    else if (auton == "Red 5 ring") {
        
    }
    else if (auton == "Rsig win pt") {
        
    }
    else if (auton == "Red 6 ring") {
        
    }
    else if (auton == "Red 2 ring") {
        
    }
    else if (auton == "Red 3 ring") {
        
    }
    else if (auton == "Red win pt") {
        
    }
    else if (auton == "Red goal") {
        
    }
    else if (auton == "Other red") {
        
    }
    else if (auton == "Other blue") {
        
    }
    else {
        Chassis.turnToHeading(90, 20);
    }
}