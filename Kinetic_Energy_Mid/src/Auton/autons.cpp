#include "vex.h"
#include "Main-Tasks/robot-config.h"
#include "Motion-Profiles/curvature.h"
#include "Helpers/return-functions.h"
#include "Helpers/odometry.h"

bool hasEntered = false;


int counter = 0;

int parkJerk() {
    while (true) {
        if (Inertial1.roll(deg) <= -4) {
            hasEntered = true;
        }
        else if (hasEntered == true && Inertial1.roll(deg) > 0) {
            LeftDriveSmart.stop(coast);
            RightDriveSmart.stop(coast);
            DescorePiston.set(false);
            std::cout << Brain.timer(sec) << std::endl;
            return 0;
        }
        wait (25, msec);
    }
    return 0;
}


int runManualTimer() {
    while (true) {
        counter += 1;
        wait (1, sec);
        //std::cout << counter << std::endl;
    }
    return 0;
}


vex::directionType returnDir;


vex::directionType wrapDir(double closestX, double closestY) {
   
    if (validateHeading(((atan2(closestX - X, closestY - Y) * (180 / M_PI)) - Inertial1.heading(deg))) > 90 && validateHeading(((atan2(closestX - X, closestY - Y) * (180 / M_PI)) - Inertial1.heading(deg))) < 270) {
        returnDir = reverse;
    }
    else {
        returnDir = fwd;
    }
    return returnDir;
}

void oscillate(int oscillator) {
    
}

void Left() {
    
}

void Right() {
    
}

void Odom_Right() {

}

void Right_7_Block() {
    
}

void Skills() {
    
}

void Bad_Skills() {
    
}