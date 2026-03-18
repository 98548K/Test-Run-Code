#pragma once

void tracePath(std::vector<double> pltX, std::vector<double> pltY);
void tracePath(std::vector<double> pltX, std::vector<double> pltY, double newTime);

extern double chainedX;
extern double chainedY;

extern int continueCurve();